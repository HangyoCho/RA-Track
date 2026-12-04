# Parameters reference

Every cfg slider listed here is live in `rqt_reconfigure` under the GLOBAL
node names `/map`, `/detection`, `/tracking` (the old
`/detection_module/` namespace group was removed) and persisted in
`config/<node>_node_params.yaml`. Flipping `save_to_yaml` on any of the
three nodes dumps the current values to its yaml so the next launch
picks them up.

Type column legend: **b** = bool, **i** = int, **d** = double, **s** = string.
Range column shows `[min, max]` for numeric types; default is the value
that ships in cfg.

---

## map_node (`/map`)

Every dynamic_reconfigure update re-runs `loadAndBuild()` because the
prior 2.5D map is published latched. Sliders take ~300–500 ms to reflect
on `/heightMap` / `/ground_pcd`.

### Detection-zone height (shared with detection node)

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `min_obj_height` | d | 0.06 | [-1.0, 1.0] | Bottom of the detection band, signed above-ground height [m]. Negative permits points slightly below the local floor estimate. |
| `obj_height_thickness` | d | 0.36 | [0.0, 3.0] | Detection band thickness [m]. Top = `min_obj_height + this`. |

### Ground SOR

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `outlier_filter` | b | true | — | Master switch for SOR on the loaded ground PCD. |
| `sor_mean_k` | i | 50 | [1, 200] | SOR neighbour count. Higher = stricter. |
| `sor_stddev` | d | 1.0 | [0.1, 5.0] | SOR stddev multiplier. Larger = keeps more points. |
| `use_ground_normal` | b | true | — | Fit a ground plane and split layers along its normal. `false` = axis-aligned world-Z grid. |

### Padding / dilation (cells)

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `ground_padding` | i | 1 | [0, 10] | Ground-point projection radius [cells]. |
| `wall_padding` | i | 3 | [0, 20] | Wall-point projection radius [cells]. |
| `wall_extra_padding` | d | 0.0 | [0.0, 1.0] | Extra BFS dilation after wall_padding [m]. 0 = off. |
| `wall_gap_close_dist` | i | 5 | [0, 30] | Close non-wall cells sandwiched between two walls within this many cells. 0 = off. |

### Hole-fill / layering

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `fill_iterations` | i | 30 | [0, 200] | BFS iterations to close ground-mask holes. |
| `floor_layer_gap` | d | 0.10 | [0.0, 1.0] | Minimum vertical gap [m] between two distinct floor layers. |

### Region / wall-proximity prune

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `ground_flood_inside_only` | b | false | — | Limit ground padding/fill to the flood-filled inside-track region. |
| `wall_proximity_prune` | b | false | — | Drop floating ground patches far from any wall. |
| `wall_proximity_dist` | d | 1.5 | [0.1, 10.0] | Max u-v distance from ground to nearest height-compatible wall [m]. |
| `wall_proximity_height_tol` | d | 0.2 | [0.0, 1.0] | Tolerance on the wall's vertical n-range when matching [m]. |

### Persistence

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `save_to_yaml` | b | false | — | Momentary trigger: dump current cfg to yaml. |

---

## detection_node (`/detection`)

### Cloud preprocessing

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `accum_frames` | i | 1 | [1, 20] | Past scans accumulated before clustering. 1 = single scan (no motion blur). |
| `voxel_leaf` | d | 0.03 | [0.0, 0.50] | VoxelGrid leaf size [m]. 0 = raw filtered cloud. |

### Height-pass (Z gating)

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `min_obj_height` | d | 0.06 | [-1.0, 1.0] | Bottom of the detection band [m]. Shared with map_conversion. |
| `obj_height_thickness` | d | 0.36 | [0.0, 3.0] | Detection band thickness [m]. |

### Euclidean clustering

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `cluster_tolerance` | d | 0.20 | [0.02, 1.0] | Constant EC ε [m]. Ignored when `adaptive_tolerance_enable=true`. |
| `cluster_min_points` | i | 3 | [1, 100] | Minimum points per valid cluster. |
| `max_cluster_xy` | d | 0.40 | [0.10, 5.0] | Drop clusters whose X or Y footprint exceeds this [m]. |
| `min_cluster_xy` | d | 0.0 | [0.0, 1.0] | Drop clusters whose X or Y footprint is below this [m]. 0 = off. |
| `min_cluster_z` | d | 0.02 | [0.0, 0.5] | Drop clusters with Z extent below this [m]. Disabled past `range_z_disable_dist`. |
| `range_z_disable_dist` | d | 8.0 | [0.0, 30.0] | Skip `min_cluster_z` for clusters farther than this from ego [m]. |

### Adaptive cluster ε (single-scan rescue for far 1-ring hits)

`ε(d) = clamp(base + slope · dist_to_ego, 0, max)`. Slope default `0.015` is
`2·tan(0.4° hor res)` so 1-line cluster's azimuth-adjacent points merge.

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `adaptive_tolerance_enable` | b | false | — | Use ConditionalEuclideanClustering with range-scaled ε. |
| `adaptive_tolerance_base` | d | 0.10 | [0.02, 1.0] | Base ε at d≈0 [m]. |
| `adaptive_tolerance_slope` | d | 0.015 | [0.0, 0.20] | Growth of ε [m per metre]. |
| `adaptive_tolerance_max` | d | 0.50 | [0.05, 2.0] | Hard ceiling on ε [m] / KdTree search radius. |

### Two-stage clustering

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `two_stage_enable` | b | true | — | Stage1 with smaller min_pts + post-merge. |
| `two_stage_stage1_min_pts` | i | 3 | [1, 50] | Stage1 EC min cluster size. |

### Per-cluster SOR

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `cluster_sor_enable` | b | true | — | Per-cluster SOR on/off. `cluster_sor_mean_k` / `cluster_sor_stddev` in yaml. |

### Range-adaptive `cluster_min_points`

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `range_adaptive_enable` | b | true | — | `min_pts(d) = max(min_pts_far, cluster_min_points · (ref_dist/d)²)`. |
| `range_adaptive_ref_dist` | d | 8.0 | [1.0, 30.0] | Range where `cluster_min_points` is the cutoff [m]. |
| `range_adaptive_min_pts_far` | i | 2 | [1, 20] | Floor for very-far clusters. |

### Measurement-point

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `measurement_point_mode` | i (enum) | 1 (`closest_point`) | 0–2 | Dropdown: 0 = bbox_center, 1 = closest_point, 2 = box_fit. |
| `closest_point_band` | d | 0.10 | [0.01, 0.50] | Band added to closest distance for `closest_point` [m]. |

### Range-image clustering (Bogoslavskyi α-test, single-scan)

Sensor-frame spherical projection → H×W organized cloud → BFS that
groups neighbours whose angle to the previous ring is below α.
Recovers far 1-ring targets without raising `accum_frames`. Requires
input cloud in sensor frame (i.e. NOT the map-frame `raw_aligned`).

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `range_image_enable` | b | false | — | Master switch; off = legacy KdTree EC path. |
| `range_image_vert_res_deg` | d | 0.947 | [0.1, 2.0] | Vertical angular resolution per ring [deg]. |
| `range_image_horiz_res_deg` | d | 0.40 | [0.1, 2.0] | Horizontal angular resolution [deg]. |
| `range_image_vert_fov_deg` | d | 90.0 | [10, 180] | Total vertical FOV [deg]; sets H = vert_fov / vert_res. |
| `range_image_angle_thresh_deg` | d | 10.0 | [2, 45] | Bogoslavskyi α [deg]. Larger = more lenient merging. |
| `publish_range_image` | b | false | — | Debug publish `/detection/range_image/{depth,labels}`. |

### Persistence

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `save_to_yaml` | b | false | — | Momentary trigger: dump current cfg to yaml. |

---

## ra_track_node (`/tracking`)

Filter: `RacelineKF` (`src/raceline_kf.hpp`), a single-model Kalman filter in
the racing line's Frenet frame, state `(s, d, ṡ, ḋ)`:

- longitudinal: `s̈ = ṡ² · v_rl'(s) / v_rl(s) + w_s` — the opponent keeps a
  constant ratio to the racing line's speed profile `v_rl(s)` (it brakes and
  accelerates where the profile does); `w_s` white with PSD `kf_q_lon`.
- lateral: `d̈ = −ω² d − 2ω ḋ + w_d` — critically damped spring toward the line
  (`ω = kf_omega`); `w_d` white with PSD `kf_q_lat` lets it leave the line.
- measurement `z = (s, d)` of the detection, `R = diag(kf_r_sigma_s², kf_r_sigma_d²)`;
  NIS above `kf_gate_chi2` inflates R by NIS / gate (robust update).
- the update runs at the scan stamp; everything published is predicted to the
  publish stamp.

`/global_waypoints` is required: no track is born before it arrives.
Defaults below are the values shipped in `config/ra_track_node_params.yaml`
(the cfg and the node use the same defaults).

### Filter

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `kf_r_sigma_s` | d | 0.20 | [0.01, 2.0] | Detection noise std along the racing line [m]. |
| `kf_r_sigma_d` | d | 0.05 | [0.01, 1.0] | Detection noise std across the racing line [m]. |
| `kf_q_lon` | d | 0.3 | [0.0, 10.0] | Longitudinal white-acceleration PSD [m²/s³]. |
| `kf_q_lat` | d | 0.15 | [0.0, 10.0] | Lateral white-acceleration PSD [m²/s³]. |
| `kf_omega` | d | 1.2 | [0.0, 10.0] | Lateral spring natural frequency [rad/s]. 0 = no pull toward the line. |
| `kf_gate_chi2` | d | 9.21 | [0.0, 100.0] | Robust-update gate on the NIS (χ²(2) 99 %). 0 = off. |
| `confirm_sigma_sdot` | d | 0.7 | [0.0, 5.0] | Confirm a new track only once its speed std is below this [m/s]. 0 = off. |
| `confirm_max_updates` | i | 10 | [1, 100] | … or after this many updates regardless. |

### Association / lifecycle

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `gate_distance` | d | 2.205 | [0.1, 5.0] | Euclidean gate for Hungarian matching (predicted track vs detection) [m]. |
| `min_confirm_count` | i | 3 | [1, 20] | Status-counter threshold to confirm a track. |
| `status_counter_max` | i | 10 | [5, 100] | Status-counter ceiling (+2 per match, −1 per miss). |
| `assoc_lateral_gate` | d | 0.75 | [0.0, 3.0] | Corridor gate as a FRACTION of the wall distance (`wp.d_left / wp.d_right`): detections outside are dropped, tracks whose `d` leaves it are killed. 0 = off. |
| `assoc_lateral_jump_gate` | d | 0.0 | [0.0, 1.5] | Reject a (track, detection) pair whose lateral offsets differ by more than this [m]. 0 = off. |

### Track kill

A track is removed when its status counter reaches 0, when it leaves the
corridor (`assoc_lateral_gate`), when it coasts past the visible timeout, or
when it is close to the ego with no scan support (phantom kill).

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `visible_timeout_use_distance` | b | true | — | Per-track timeout = `visible_timeout_distance / speed` (static tracks kept). Off = fixed `visible_no_match_timeout_sec`. |
| `visible_timeout_distance` | d | 5.0 | [0.1, 30.0] | Coast-distance budget [m]. |
| `visible_timeout_min` / `visible_timeout_max` | d | 0.5 / 2.0 | [0, 5] / [0, 10] | Clamp on `distance / speed` [s]. |
| `visible_no_match_timeout_sec` | d | 1.5 | [0.0, 5.0] | Fixed fallback timeout [s]. |
| `occupancy_kill_enable` | b | true | — | Master toggle for the occupancy-based (phantom) kill. |
| `occupancy_pose_margin_m` | d | 0.20 | [0.0, 1.5] | Inflation around the track footprint when sampling `/detection/scan_occupancy` [m]. |
| `phantom_kill_dist_min` / `phantom_kill_dist_max` | d | 1.0 / 2.5 | [0, 10] / [0, 15] | Phantom-kill radius around the ego at speed 0 / at `phantom_kill_dist_ref_speed` [m]. |
| `phantom_kill_dist_ref_speed` | d | 4.0 | [0.5, 20.0] | Ego speed at which the radius reaches its max [m/s]. |
| `phantom_kill_distance` | d | 2.5 | [0.0, 10.0] | Fixed radius, used when `phantom_kill_dist_max <= phantom_kill_dist_min` [m]. 0 = off. |

### Prediction

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `maneuver_lat_vel_thresh` | d | 0.4 | [0.0, 3.0] | `|ḋ|` above which the opponent is treated as leaving the line: the prediction diverges (`d += ḋ·t`) and `d_var` is inflated. 0 = always hold the line. |
| `prediction_accel_max` | d | 4.0 | [0.0, 15.0] | Clamp on the filter's speed-profile acceleration used for the predicted speed [m/s²]. 0 = constant speed. |
| `prediction_overtake_mode` | b | false | — | While the ego closes on the opponent, hold the prediction at a constant distance from its nearer wall. |
| `overtake_engage_distance` | d | 5.0 | [0.5, 30.0] | Ego→opponent arc gap that engages overtake mode [m]. |
| `overtake_lateral_threshold` | d | 0.30 | [0.0, 1.5] | Ego→opponent lateral offset that engages overtake mode [m]. |

### Race mode

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `single_target_mode` | b | false | — | Keep only the most opponent-like confirmed track (id pinned to 0). `detection_bag.launch` sets it to true. |

### Persistence

| Name | Type | Default | Range | Description |
|---|---|---|---|---|
| `save_to_yaml` | b | false | — | Momentary trigger: dump current cfg to `config/ra_track_node_params.yaml`. |

### Debug topic

`/tracking/debug` (`std_msgs/Float64MultiArray`), one row per measurement
update, 24 floats: `[t_stamp, t_recv, id, 3, z_x, z_y, prior_x, prior_y,
P_xx, P_xy, P_yy, kf_r_sigma_s, NIS, x, y, ψ, v, ψ̇, a, 1, 0, 0, t_stamp,
confirmed]` (the `3` and `1, 0, 0` slots keep the layout of the older
multi-model debug row).

---

## Launch-only / hidden params

These are loaded by the nodes via `pnh.param(...)` at startup only —
change them in yaml or via `<param>` in the launch file, then relaunch.
They're either structural (TF frame names, predict rate), one-off safety
guards, or rarely-changed plumbing.

### ra_track_node

| Name | Type | Default | Description |
|---|---|---|---|
| `odom_topic` | s | `/car_state/odom` | Ego odometry (pose + speed for the phantom kill and overtake mode). |
| `map_frame` | s | `map` | World TF frame. |
| `base_frame` | s | `base_link` | Ego TF frame (fallback after `imu_rot`). |
| `tf_timeout` | d | 0.0 | TF lookup wait inside the timers [s]. 0 = non-blocking (use the latest transform). |
| `predict_rate` | d | 100.0 | Predict / kill tick rate [Hz]. Publishing runs at 30 Hz. |
| `detection_delay` | d | 0.05 | Latency assumed for a detection whose header stamp is zero or off the clock by more than 1 s [s]. |
| `kf_a_max` | d | 8.0 | Clamp on the speed-profile acceleration inside the filter [m/s²]. |
| `kf_init_sigma_sdot` | d | 3.0 | Speed std at track birth [m/s] (the speed prior is the racing line's profile speed). |
| `prediction_horizon_steps` | i | 30 | Steps of `/tracking/prediction` and `/tracking/prediction_dist`. |
| `prediction_dt` | d | 0.1 | Time step of the time-horizon prediction [s]. |
| `prediction_lateral_clamp` | d | 0.75 | Symmetric cap on `|pred_d|` [m]. |
| `prediction_wall_clamp_enable` | b | true | Keep `pred_d` inside the walls at every step. |
| `prediction_wall_safety_margin` | d | 0.10 | Margin to the walls for the clamp above [m]. |
| `prediction_speed_profile` | b | false | Scale the predicted speed by `v_rl(s_future) / v_rl(s_now)`. |
| `prediction_lateral_profile` | b | false | Scale the predicted `d` with the track width at `s_future`. |
| `opp_pred_lookahead_steps` | i | 1 | Lookahead of `/opponent_prediction/obstacles` [steps of `prediction_dt`]. |
| `merge_distance` | d | 0.15 | Merge detection centroids closer than this [m]. |
| `obstacle_z_offset` | d | 0.15 | Cluster-centroid height above the ground; published `z` = raceline z + this [m]. |
| `vehicle_size_min` / `vehicle_size_max` | d | 0.15 / 1.20 | Opponent-likeness vehicle-footprint window [m]. |
| `vehicle_speed_ref` | d | 1.5 | Opponent-likeness motion-score saturation speed [m/s]. |
| `opp_w_quality / opp_w_cov / opp_w_size / opp_w_move` | d | 0.30 / 0.25 / 0.15 / 0.30 | Opponent-likeness score weights. |
| `phantom_kill_empty_sec` | d | 0.25 | Occupancy must stay empty this long inside the phantom-kill radius before the track is killed [s]. |
| `cov_ellipse_sigma` | d | 1.0 | Covariance-ellipse σ multiplier on `/tracking/markers`. |
| `cov_ellipse_alpha` | d | 0.10 | Covariance-ellipse marker alpha. |

### detection_node

| Name | Type | Default | Description |
|---|---|---|---|
| `map_frame` | s | `map` | World TF frame; input cloud is transformed here. |
| `base_frame` | s | `base_link` | Ego TF frame. |
| `cluster_max_points` | i | 5000 | Drop clusters with more points than this (likely wall slabs). |
| `max_filtered_pts` | i | 200000 | Optional hard cap on filtered point count. Voxel-independent. |
| `ceiling_margin` | d | 0.30 | Clearance kept below per-cell ceiling [m]. |
| `cluster_merge_dist` | d | 0.30 | Merge cluster centroids within this distance [m]. |
| `two_stage_max_fragment_xy` | d | 0.40 | Drop stage1 fragments wider than this [m]. |
| `cluster_sor_mean_k` | i | 6 | SOR neighbour count per cluster. |
| `cluster_sor_stddev` | d | 1.5 | SOR stddev multiplier (lower = more aggressive removal). |
| `ransac_enable` | b | false | Per-frame plane-removal RANSAC on the height-pass cloud. Off by default — the prior height map already filters floor. |
| `ransac_dist_thresh` | d | 0.03 | RANSAC inlier distance threshold [m]. |
| `filled_height_margin` | d | 0.05 | When a cell is hole-filled, inset the detection band by this [m]. |
| `intensity_filter_enable` / `intensity_max_mean` / `intensity_min_std` | — | — | Drop clusters whose intensity stats look like a uniform reflective wall. |
| `box_fit_length` / `box_fit_width` | d | 0.568 / 0.296 | Vehicle box dims for `measurement_point_mode=box_fit` [m]. |
| `adaptive_tolerance_*` | — | — | See cfg section above; identical names. |

### map_node

| Name | Type | Default | Description |
|---|---|---|---|
| `resolution` | d | 0.05 | 2.5D grid cell size [m]. |
| `map_frame` | s | `map` | TF frame stamped on published maps / PCDs. |
| `map_position_z` | d | 0.0 | Map z offset for visualization. |
| `z_min` | d | -100.0 | PCD Z lower bound. |
| `z_max` | d | 1.0 | PCD Z upper bound. |
| `max_floor_layers` | i | 4 | Max floor layers a single cell may resolve to. |
| `ground_plane_inlier_thresh` | d | 0.05 | RANSAC inlier threshold for the ground-plane fit [m]. |
| `ground_plane_max_iter` | i | 2000 | RANSAC iteration cap. |
| `prior_map_path` / `wall_pcd_path` | s | `""` | PCD paths (resolved in launch via `$(find …)`). |
| `save_dir` | s | `""` | Optional dump directory for offline inspection. |

---

## save_to_yaml workflow

1. Adjust slider in rqt → node's dyn cb fires.
2. Map_conversion rebuilds + re-publishes the 2.5D map. Detection /
   tracking apply the value in place.
3. Check `save_to_yaml`. The cb writes every current cfg key to
   `config/<node>_node_params.yaml` (flat key:value), then flips
   `save_to_yaml` back to false.
4. Next launch loads the yaml via `<rosparam command="load">` and the
   dyn server boots with those values as defaults.
