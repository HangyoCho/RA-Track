# 2.5D Map Messages & Topics Reference

## Overview

이 패키지는 LiDAR 포인트클라우드로부터 2.5D 맵을 생성하고, 이를 기반으로 객체 탐지 및 트래킹을 수행합니다.

```
[ground.pcd + wall.pcd]
         |
  map_node
         |
         +---> /heightMap    (HeightMap)
         +---> /slopeMap     (SlopeMap)
         +---> /mapUGV       (OccupancyGrid)
         +---> /wallGrid     (OccupancyGrid)
         +---> /visualization_floor_map   (OccupancyGrid)
         +---> /visualization_slope_map   (OccupancyGrid)
         |
  detection_node   <--- /cloud_in (LiDAR scan)
         |
         +---> /detection/filtered  (PointCloud2)
         +---> /detection/objects   (PointCloud2)
         +---> /detection/markers   (MarkerArray)
         +---> /detection/ground_mask (OccupancyGrid)
         |
  ra_track_node
         |
         +---> /tracking/markers  (MarkerArray)
         +---> /tracking/poses    (PoseArray)
```

---

## Custom Messages

### HeightMap (`ra_track/HeightMap`)

```
std_msgs/Header header
nav_msgs/MapMetaData info
float32[] bottom
float32[] top
```

| 필드 | 타입 | 설명 |
|------|------|------|
| `header` | Header | timestamp, frame_id (기본 "map") |
| `info` | MapMetaData | 그리드 메타데이터 (아래 참조) |
| `bottom` | float32[] | **바닥 높이 [m]**. 1D 배열, 크기 = width * height. ground 셀은 지면 높이 (10th percentile), wall 셀은 벽 꼭대기 높이 (max z). 데이터 없는 셀은 `NaN`. |
| `top` | float32[] | 천장 높이 [m]. 현재 사용하지 않음 (전부 NaN). |

**인덱싱**: `index = x + y * width` (x: 열, y: 행, 0-based)

**좌표 변환** (월드 → 셀):
```cpp
int cx = (int)floor((world_x - info.origin.position.x) / info.resolution);
int cy = (int)floor((world_y - info.origin.position.y) / info.resolution);
float height = bottom[cx + cy * info.width];
```

**좌표 변환** (셀 → 월드):
```cpp
double world_x = cx * info.resolution + info.origin.position.x;
double world_y = cy * info.resolution + info.origin.position.y;
```

### SlopeMap (`ra_track/SlopeMap`)

```
std_msgs/Header header
nav_msgs/MapMetaData info
float32[] slope
```

| 필드 | 타입 | 설명 |
|------|------|------|
| `header` | Header | timestamp, frame_id |
| `info` | MapMetaData | HeightMap과 동일한 그리드 정보 |
| `slope` | float32[] | **경사도 (무차원, tan 값)**. ground 셀만 유효. wall 셀은 `NaN` (또는 `wall_to_slope=true`일 때 `999.0`). |

**slope 값 해석**:
- `slope = tan(angle)` — angle은 수평면과 법선벡터 사이의 각도 [rad]
- 도(degree)로 변환: `deg = atan(slope) * 180 / pi`
- 예시: slope=0.0 → 0도 (평지), slope=0.268 → 15도, slope=0.577 → 30도

**slope 계산 방법** (`slope_method` 파라미터):
- `"pca"`: 주변 셀의 3D 포인트로 공분산 행렬 → 최소 고유벡터 = 법선 → `tan(acos(|normal.z|))`
- `"lstsq"`: 최소자승 평면 피팅 `z = ax + by + c` → `slope = sqrt(a^2 + b^2)`

---

## Standard Messages (OccupancyGrid)

### /mapUGV — UGV 주행 가능 영역

| 셀 값 | 의미 |
|--------|------|
| `0` | **Free** — 주행 가능 (낮은 slope, wall 아님) |
| `100` | **Occupied** — 장애물 (wall 셀 또는 slope > `max_slope_ugv_deg`) |
| `-1` | **Unknown** — 데이터 없음 |

### /wallGrid — Wall 셀 전용

| 셀 값 | 의미 |
|--------|------|
| `0` | wall 아님 |
| `100` | **wall** (wall.pcd에서 유래) |

### /detection/ground_mask — Detection 기준 ground 영역

| 셀 값 | 의미 |
|--------|------|
| `0` | **Ground** — 탐지 영역 (wall + padding 제외) |
| `100` | **Excluded** — wall 또는 padding 영역 (여기 위의 포인트는 탐지 대상 아님) |

### /visualization_floor_map — 높이 시각화용

- 값 범위: 0~98 (정규화된 높이)
- `-1`: 데이터 없음
- RViz OccupancyGrid로 바로 표시 가능

### /visualization_slope_map — 경사도 시각화용

- 값 범위: 0~98 (정규화된 slope, max = `max_slope_ugv_deg * 2`)
- `-1`: 데이터 없음

---

## nav_msgs/MapMetaData (공통)

```
time map_load_time
float32 resolution        # [m] 셀 크기 (기본 0.05m = 5cm)
uint32 width              # 열 수 (x 방향)
uint32 height             # 행 수 (y 방향)
geometry_msgs/Pose origin # 좌하단 셀의 월드 좌표
```

- 전체 셀 수: `width * height`
- 배열 인덱싱: `data[x + y * width]` (row-major, x가 열)
- origin: 그리드 (0,0) 셀의 월드 좌표 (포인트클라우드의 min x, min y)

---

## 파이프라인 동작 요약

### 1. 맵 생성 (map_node)

```
ground.pcd ──→ height grid (10th percentile)
wall.pcd   ──→ wall cell marking (max z) + fill 차단
                    ↓
              hole fill (8-neighbor, wall 셀 skip, cnt >= 4)
                    ↓
              slope 계산 (ground 셀만, PCA 또는 lstsq)
                    ↓
              토픽 발행 (latched) + 파일 저장 (optional)
```

### 2. 객체 탐지 (detection_node)

```
heightMap + wallGrid ──→ ground mask (wall + padding 제외)
                              ↓
cloud_in (LiDAR) ──→ TF 변환 → map frame
                              ↓
              포인트별 ground_z 조회 → dz = pt.z - ground_z
                              ↓
              min_obj_height < dz < max_obj_height 인 포인트만 통과
                              ↓
              Euclidean clustering → bounding box → MarkerArray
```

### 3. 트래킹 (ra_track_node)

```
detection/markers ──→ centroid 추출 (scan stamp) → merge → lateral corridor gate
                           ↓
                    RacelineKF predict (racing line Frenet: s, d, ṡ, ḋ)
                           ↓
                    data association (Hungarian, gate_distance)
                           ↓
                    RacelineKF update @ scan stamp (z = s, d; robust NIS gate)
                           ↓
                    track 관리 (status counter, ṡ 수렴 후 confirm, kill rules)
                           ↓
                    publish @ publish stamp: tracking/obstacles, tracking/prediction(_dist),
                    tracking/markers (bbox + heading + ID + 공분산 타원)
```

---

## 저장 파일 포맷 (save_dir 지정 시)

| 파일 | 포맷 | 내용 |
|------|------|------|
| `occupancy_grid.pgm` + `.yaml` | PGM + YAML | map_server 호환 occupancy grid |
| `wall_grid.pgm` + `.yaml` | PGM + YAML | wall 셀 |
| `height_map.bin` + `.yaml` | float32 binary | 높이 배열 (width*height*4 bytes) |
| `height_map_vis.ppm` | PPM (RGB) | JET colormap 시각화 |
| `slope_map.bin` + `.yaml` | float32 binary | slope 배열 |
| `slope_map_vis.ppm` | PPM (RGB) | JET colormap 시각화 |

**Python에서 로드**:
```python
import numpy as np
import yaml

with open("height_map.yaml") as f:
    meta = yaml.safe_load(f)
w, h = meta["width"], meta["height"]

height = np.fromfile("height_map.bin", dtype=np.float32).reshape((h, w))
slope = np.fromfile("slope_map.bin", dtype=np.float32).reshape((h, w))

# 셀 (cx, cy)의 월드 좌표
ox, oy = meta["origin"][0], meta["origin"][1]
res = meta["resolution"]
world_x = cx * res + ox
world_y = cy * res + oy
```

**C++에서 로드**:
```cpp
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <cmath>

struct MapGrid {
    int width = 0, height = 0;
    double resolution = 0;
    double origin_x = 0, origin_y = 0;
    std::vector<float> data;

    bool load(const std::string& yaml_path, const std::string& bin_path) {
        // YAML 메타데이터 파싱
        std::ifstream yf(yaml_path);
        if (!yf.is_open()) return false;
        std::string line;
        while (std::getline(yf, line)) {
            std::istringstream ss(line);
            std::string key; ss >> key;
            if      (key == "width:")      ss >> width;
            else if (key == "height:")     ss >> height;
            else if (key == "resolution:") ss >> resolution;
            else if (key == "origin:") {
                char c; double z;
                ss >> c >> origin_x >> c >> origin_y >> c >> z;
            }
        }
        // float32 binary 로드
        std::ifstream bf(bin_path, std::ios::binary);
        if (!bf.is_open()) return false;
        data.resize(width * height);
        bf.read(reinterpret_cast<char*>(data.data()),
                data.size() * sizeof(float));
        return true;
    }

    /// 월드 좌표 → 셀 값 조회 (범위 밖이면 NAN)
    float at(double wx, double wy) const {
        int cx = (int)std::floor((wx - origin_x) / resolution);
        int cy = (int)std::floor((wy - origin_y) / resolution);
        if (cx < 0 || cx >= width || cy < 0 || cy >= height) return NAN;
        return data[cx + cy * width];
    }

    /// 셀 인덱스 → 월드 좌표
    void cellToWorld(int cx, int cy, double& wx, double& wy) const {
        wx = cx * resolution + origin_x;
        wy = cy * resolution + origin_y;
    }
};

// --- 사용 예시 ---
MapGrid heightMap, slopeMap;
heightMap.load("saved_maps/height_map.yaml", "saved_maps/height_map.bin");
slopeMap.load("saved_maps/slope_map.yaml",  "saved_maps/slope_map.bin");

// 특정 위치의 지면 높이
float h = heightMap.at(robot_x, robot_y);

// 경사도 (degree 변환)
float s = slopeMap.at(robot_x, robot_y);
float slope_deg = std::atan(s) * 180.0 / M_PI;

// wall 여부: height 값이 있고 slope가 NaN이면 wall 셀
bool is_wall = !std::isnan(h) && std::isnan(s);

// 데이터 없는 영역: height가 NaN
bool no_data = std::isnan(h);
```

```bash
# Occupancy grid는 map_server로 로드 가능
rosrun map_server map_server saved_maps/occupancy_grid.yaml
```

---

## Launch 파일

| Launch | 용도 | 실행 |
|--------|------|------|
| `detection.launch` | 맵 + 탐지 + 트래킹 (배포) | `roslaunch ra_track detection.launch map:=<map>` |
| `detection_bag.launch` | 로컬 bag 리플레이 테스트 + 플롯 | `roslaunch ra_track detection_bag.launch bag:=<bag> map:=<map>` |

---

## 파라미터 전체 목록

### map_node

| 파라미터 | 타입 | 기본값 | 단위 | 설명 |
|----------|------|--------|------|------|
| `prior_map_path` | string | "" | — | ground.pcd 경로 |
| `wall_pcd_path` | string | "" | — | wall.pcd 경로 |
| `resolution` | double | 0.05 | m | 그리드 셀 크기 |
| `z_min` | double | -100.0 | m | 포인트 z 최소 필터 |
| `z_max` | double | 1.0 | m | 포인트 z 최대 필터 |
| `max_slope_ugv_deg` | double | 15.0 | deg | UGV occupancy 경사 임계값 |
| `slope_estimation_size` | int | 2 | cells | slope 계산 윈도우 반경 |
| `slope_method` | string | "pca" | — | "pca" 또는 "lstsq" |
| `map_frame` | string | "map" | — | TF frame |
| `map_position_z` | double | 0.0 | m | occupancy grid z offset |
| `fill_iterations` | int | 3 | count | 구멍 메우기 반복 횟수 |
| `wall_height_thresh` | double | 0.05 | m | lstsq 모드 이웃 높이차 필터 |
| `wall_to_slope` | bool | false | — | wall 셀을 slope=999로 인코딩 |
| `outlier_filter` | bool | true | — | SOR 필터 on/off |
| `sor_mean_k` | int | 50 | count | SOR 이웃 수 |
| `sor_stddev` | double | 1.0 | — | SOR 표준편차 배수 |
| `save_dir` | string | "" | — | 파일 저장 경로 (빈 문자열이면 저장 안함) |

### detection_node

| 파라미터 | 타입 | 기본값 | 단위 | 설명 |
|----------|------|--------|------|------|
| `min_obj_height` | double | 0.1 | m | ground 위 최소 높이 (이하 무시) |
| `max_obj_height` | double | 1.5 | m | ground 위 최대 높이 (이상 무시) |
| `wall_padding` | double | 0.05 | m | wall 셀 주변 제외 패딩 |
| `cluster_tolerance` | double | 0.15 | m | Euclidean clustering 거리 |
| `cluster_min_points` | int | 10 | count | 클러스터 최소 포인트 |
| `cluster_max_points` | int | 5000 | count | 클러스터 최대 포인트 |
| `map_frame` | string | "map" | — | TF frame |

### ra_track_node

전체 목록은 [PARAMETERS.md](PARAMETERS.md#ra_track_node-tracking) 참고. 주요 값:

| 파라미터 | 타입 | 기본값 | 단위 | 설명 |
|----------|------|--------|------|------|
| `gate_distance` | double | 2.205 | m | 데이터 연관 최대 거리 |
| `min_confirm_count` | int | 3 | count | 트랙 확정까지 필요한 status counter |
| `status_counter_max` | int | 10 | count | status counter 상한 (= 연속 미매칭 허용 횟수) |
| `kf_r_sigma_s` / `kf_r_sigma_d` | double | 0.20 / 0.05 | m | 측정 노이즈 (racing line 방향 / 횡방향) |
| `kf_q_lon` / `kf_q_lat` | double | 0.3 / 0.15 | m²/s³ | 종 / 횡 가속도 PSD |
| `kf_omega` | double | 1.2 | rad/s | racing line 쪽 횡방향 복원 주파수 |
| `map_frame` | string | "map" | — | TF frame |

---

## 활용 예시

### Planning에 사용할 때

```python
import numpy as np

# 맵 로드
height = np.fromfile("height_map.bin", dtype=np.float32).reshape((H, W))
slope  = np.fromfile("slope_map.bin",  dtype=np.float32).reshape((H, W))

# Costmap 생성
costmap = np.zeros((H, W))
costmap[np.isnan(height)] = np.inf          # 데이터 없음 → 통과 불가
costmap[wall_mask] = np.inf                  # wall → 통과 불가
costmap += np.nan_to_num(slope, nan=0) * 10  # slope → 비용 증가

# Velocity scaling
slope_at_robot = slope[robot_cy, robot_cx]
slope_deg = np.degrees(np.arctan(slope_at_robot))
v_max = v_base * max(0.3, 1.0 - slope_deg / 30.0)
```

### ROS 토픽으로 사용할 때

```cpp
// heightMap에서 특정 위치의 지면 높이 조회
float getHeight(double wx, double wy) {
    int cx = (int)floor((wx - origin_x) / resolution);
    int cy = (int)floor((wy - origin_y) / resolution);
    if (cx < 0 || cx >= width || cy < 0 || cy >= height) return NAN;
    return height_data[cx + cy * width];
}

// slopeMap에서 경사도 조회 (deg)
float getSlopeDeg(double wx, double wy) {
    float s = slope_data[cx + cy * width];
    if (std::isnan(s)) return NAN;
    return atan(s) * 180.0 / M_PI;
}
```
