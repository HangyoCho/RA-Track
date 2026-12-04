# RA-Track

<p align="center">
  <img src="docs/unicorn_logo.png" width="55%" alt="Unicorn Racing"/>
</p>

<p align="center">
  <img src="docs/unicorn_racing.jpeg" width="85%" alt="Unicorn Racing — RoboRacer ICRA 2026"/>
</p>

<p align="center">
  🏆&nbsp;&nbsp;<b>1st Place — <a href="https://icra2026-race.roboracer.ai/">ICRA&nbsp;2026 · 27th Roboracer Autonomous Racing Competition</a></b><br/>
  <sub>Team <a href="https://hmcl-unist.github.io/unicorn-racing/aboutus/">Unicorn Racing</a></sub>
</p>

**RA-Track** (**R**aceline-**A**ware **Track**ing) is a LiDAR opponent-tracking
system for autonomous racing. A 2.5D prior-map detector finds on-track objects,
and a single linear Kalman filter tracks the opponent **in the racing line's
Frenet frame**. The racing line enters as the filter's **motion prior** — the
opponent holds a constant fraction of the line's speed profile and is pulled
back toward the line laterally — rather than as a pseudo-measurement, so it
shapes the prediction without being counted as evidence. Detections are fused
at their **scan timestamps**, which compensates the detection-pipeline latency.

---

## Pipeline

```mermaid
%%{init: {"theme":"base","themeVariables":{"fontFamily":"Helvetica, Arial, sans-serif","fontSize":"13px","lineColor":"#94a3b8","clusterBkg":"#f8fafc","clusterBorder":"#cbd5e1"}}}%%
flowchart TB
  LIDAR(["LiDAR scan"]):::sensor
  PCD[("3D prior map<br/>ground + wall")]:::data
  RL[("Racing line<br/>global waypoints")]:::data

  PCD --> MAP["map_node<br/>2.5D ground / wall grid"]:::node
  LIDAR --> DET["detection_node<br/>height filter · clustering"]:::node
  MAP --> DET
  DET -->|object detections + scan stamp| ASSOC

  subgraph TRK ["ra_track_node — RA-Track tracker · 100 Hz predict · scan-stamp update · 30 Hz publish"]
    direction TB
    ASSOC["Data association<br/>Hungarian · status-counter lifecycle"]:::stage
    KF["Raceline KF in Frenet (s, d)<br/>update at the scan stamp"]:::stage
    NOW["Predict to publish time"]:::stage
    PRED["Trajectory prediction<br/>along the racing line"]:::stage
    ASSOC --> KF --> NOW --> PRED
  end

  RL -. Frenet frame + speed profile .-> KF
  RL -. line geometry .-> PRED
  PRED --> OUT(["Opponent obstacle + predicted trajectory<br/>/tracking/obstacles · /tracking/prediction"]):::out

  classDef sensor fill:#e2e8f0,stroke:#475569,color:#0f172a;
  classDef data fill:#f1f5f9,stroke:#94a3b8,color:#334155;
  classDef node fill:#ffffff,stroke:#64748b,color:#0f172a;
  classDef stage fill:#ffffff,stroke:#cbd5e1,color:#0f172a;
  classDef out fill:#e2e8f0,stroke:#334155,stroke-width:1.5px,color:#0f172a;
```

---

## Method

### Frenet state
The opponent is tracked as `x = (s, d, ṡ, ḋ)` — arc length along the racing line,
signed lateral offset (+ left), and their rates. Each detection is projected onto
the line **near the predicted `s`**, so the projection cannot jump to an adjacent
branch where the line passes close to itself. Curvature is absorbed by the
coordinates, so no CV / CTRV / CTRA split is needed.

### Motion model — the racing line as a prior
- **Longitudinal:** `s̈ = ṡ² · v′(s) / v(s)` + white acceleration noise, where
  `v(s)` is the line's speed profile. This is the acceleration of a car that keeps
  a *constant ratio* to the profile: an opponent at 60 % of the profile speed brakes
  and accelerates where the profile does, scaled to its own pace — the ratio itself
  never has to be estimated. Clamped to `|a| ≤ a_max`, `ṡ ≥ 0`.
- **Lateral:** `d̈ = −ω² d − 2ω ḋ` + white acceleration noise — a critically
  damped return to the line. The noise term lets the track follow genuine off-line
  moves (overtaking, defending) while the line stays the default.

The model is integrated in 10 ms sub-steps. Because the line lives in the
dynamics, it is never fused as repeated pseudo-measurements, so it is not counted
as evidence.

### Measurement update
- `z = (s, d)` with **anisotropic** noise `R = diag(σ_s², σ_d²)`: a LiDAR cluster's
  centroid slides along the car body as the viewpoint changes, so the along-track
  noise is larger than the cross-track noise.
- **Robust update:** when the innovation's NIS exceeds the χ²(2) 99 % gate, `R` is
  inflated by `NIS / gate` (Huber-type), so a bad cluster is down-weighted instead
  of being trusted at face value.
- Joseph-form covariance update.

### Timing
Each detection is fused at its **scan stamp** (predict to the stamp → update →
predict to now). The filter is propagated by an independent 100 Hz predict loop,
and every published state (30 Hz) is predicted to the **publish stamp**.
TF lookups inside the timers are non-blocking, so an unreachable frame cannot stall
the predict / publish loop.

### Track lifecycle
Hungarian data association and a status-counter lifecycle. A new track is held
tentative until its **speed is resolved** (`σ_ṡ < confirm_sigma_sdot`, or after
`confirm_max_updates` updates), so the initial speed convergence never reaches the
planner as jumps. Tracks are removed by the status counter, the track-corridor
check, the visible-but-unmatched timeout, and the occupancy-based phantom check.

### Prediction
Predicted trajectories march along the racing line from the filter state `(s, d, ṡ)`
— carrying the measured lateral offset and following the speed profile. Two
horizons are published: fixed-**time** (`/tracking/prediction`) and
fixed-**distance** (`/tracking/prediction_dist`).

---

## System Requirements

| Item | Version |
|------|---------|
| OS | Ubuntu 20.04 (Focal) |
| ROS | Noetic |
| Deps | PCL, Eigen3, pcl_ros, tf2_ros, `f110_msgs`, dynamic_reconfigure |

---

## Build & Run

```bash
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

**Deployment** (`detection.launch`) — map clouds from the `stack_master` package:

```bash
roslaunch ra_track detection.launch map:=<map> rviz:=false
```

**Local bag test** (`detection_bag.launch`) — map clouds from
`$(find ra_track)/pcd/<map>/`, plus the raceline/bounds publishers and the live
plots (the bag loops with `-l`; set `cloud_topic` to the topic in the bag):

```bash
OMP_NUM_THREADS=1 roslaunch ra_track detection_bag.launch \
  bag:=/path/to/x.bag map:=<map> \
  cloud_topic:=/solid_ros/raw_aligned_points_corrected \
  run_rviz:=true plot_rel_vel:=true plot_traj:=true
```

> **`OMP_NUM_THREADS=1`** — the detection OpenMP region is sub-ms, but idle
> libgomp workers busy-wait between scans (~50 % CPU); single-threaded → ~3 %.

---

## Nodes & topics

| Executable | Node | Role | Key outputs |
|---|---|---|---|
| `map_node` | `/map` | 2.5D map from ground + wall PCD (latched) | `heightMap`, `wallGrid`, `detection_zone` |
| `detection_node` | `/detection` | per-scan height filter + clustering | `detection/objects`, `detection/markers` |
| `ra_track_node` | `/tracking` | **RA-Track tracker** (needs `/global_waypoints`) | `tracking/obstacles`, `tracking/prediction(_dist)` |

Live plots auto-start from `detection_bag.launch`: `relative_velocity_plot.py`
(ego vs opponent vs relative speed) and `tracking_traj_plot.py` (top-down tracked
trajectory over the racing line). Full tunable list: **[`docs/PARAMETERS.md`](docs/PARAMETERS.md)**.

Key tunables (`config/ra_track_node_params.yaml`):

| Parameter | Meaning |
|---|---|
| `kf_r_sigma_s` / `kf_r_sigma_d` | along- / cross-track detection noise [m] |
| `kf_q_lon` / `kf_q_lat` | longitudinal / lateral acceleration noise PSD |
| `kf_omega` | lateral return frequency toward the line [rad/s] |
| `kf_gate_chi2` | NIS gate of the robust update (0 = off) |
| `confirm_sigma_sdot` / `confirm_max_updates` | speed-resolved confirmation |
| `single_target_mode` | publish only the best opponent (id 0) |

---

## Demo

<p align="center">
  <img src="docs/ra_track_demo.gif" width="90%" alt="RA-Track — top-down follow view and lateral offset"/>
</p>

---

## Acknowledgements

Built for **Team Unicorn Racing** (HMCL, UNIST). RA-Track supersedes our earlier
RA-IMM tracker.

The tracking design builds on prior autonomous-racing perception work, to which
we are grateful:

- **Karle et al.**, *"Multi-Modal Sensor Fusion and Object Tracking for
  Autonomous Racing"*, IEEE Transactions on Intelligent Vehicles (arXiv:2310.08114)
  — the status-counter track lifecycle, the 100 Hz independent predict, and the
  Hungarian data association follow this work.
- **TUM Autonomous Motorsport** — *"Head-to-Head autonomous racing at the limits
  of handling in the A2RL challenge"* (arXiv:2602.08571); the raceline-based
  opponent prediction draws on their approach.

---

## License

MIT
