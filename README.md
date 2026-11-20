# CUTE_planner (ROS 2 Jazzy, gbplanner3 기반)

[CUTE-Planner: Confidence-aware Uneven Terrain Exploration Planner](https://sparolab.github.io/research/cute_planner/).

이 브랜치(`ros2_gbplanner3`)는 CUTE-Planner를 **ROS 2 Jazzy**에서 **gbplanner3** 위에 올린 버전이다.
ROS 1 Noetic / gbplanner2 버전은 `main` 브랜치에 있다.

- 기반: ntnu-arl/gbplanner_ros `gbplanner3`의 ROS 2 포트 (ntnu-arl/gbplanner_ros#73, voxblox#1, pci_general#2, adaptive_obb_ros#2와 같은 코드).
- 그 위에 CUTE의 변경(main 14a31ee, gbplanner2 7301b53 대비)을 다시 적용했다. 모두 `PlanningParams/cute_enable`로 켜고 끈다.
  `cute_enable: false`이면 upstream gbplanner3와 동일하게 동작한다.
- `height_mapping`, `terrain_travel`은 ROS 2로 포팅했다 (핵심 로직은 그대로, ROS API만 변경).

---

## 0. 구조

```text
CUTE_planner/
├── docker/                         # Jazzy Docker / docker-compose
└── ros2_ws/src/
    ├── exploration/
    │   ├── gbplanner_ros/          # gbplanner, planner_common, map_manager, planner_control_interface,
    │   │                           # planner_msgs, planner_semantic_msgs, kdtree, ros1_compat (+ CUTE 변경)
    │   ├── pci_general/
    │   └── adaptive_obb_ros/
    ├── mapping/voxblox/            # voxblox, voxblox_ros, voxblox_msgs, voxblox_proto, minkindr
    ├── misc/mav_msgs/              # ethz-asl/mav_comm (ros2 branch)
    └── terrain/
        ├── height_mapping_core/    # 높이 지도 (ROS 무관 코어)
        ├── height_mapping/         # height_mapping_node, global_mapping_node, sensor_processor_node,
        │                           # confidence_accumulation_node
        └── terrain_travel/         # heuristic_travel: /height_mapping/local/map -> /travel_map
```

---

## 1. Repository Clone

```bash
git clone -b ros2_gbplanner3 https://github.com/sparolab/CUTE_planner.git
cd CUTE_planner
```

---

## 2. Docker 환경 (Jazzy)

`docker/docker-compose.yaml`의 `volumes` 경로를 본인 PC의 clone 경로로 바꾼다.

```yaml
volumes:
  - /home/$USER/CUTE_planner/ros2_ws:/root/ros2_ws
```

```bash
cd docker
docker compose up --build -d
xhost +local:
docker exec -it cuteplanner bash
```

Docker 없이 쓰려면 Ubuntu 24.04 + ROS 2 Jazzy에서 아래 패키지를 설치한다.

```bash
sudo apt install python3-colcon-common-extensions libgoogle-glog-dev libgflags-dev \
  libprotobuf-dev protobuf-compiler libzmq3-dev libopencv-dev \
  ros-jazzy-pcl-ros ros-jazzy-grid-map ros-jazzy-behaviortree-cpp ros-jazzy-interactive-markers \
  ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-eigen ros-jazzy-rosbag2-cpp ros-jazzy-message-filters
```

---

## 3. Workspace 빌드

```bash
cd /root/ros2_ws          # Docker 밖에서는 CUTE_planner/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

---

## 4. 실행 방법

### 4.1 전체 (GBPlanner + PCI + Height Mapping + Traversability)

```bash
ros2 launch height_mapping cute_planner.launch.py config_folder:=ugv/cute_smb \
    odometry_topic:=/odometry pointcloud_topic:=/velodyne_points
# 탐사 시작
ros2 service call /planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger
```

### 4.2 따로 실행

```bash
# Height mapping + traversability (/height_mapping/local/map, /travel_map)
ros2 launch height_mapping height_mapping.launch.py            # global_mapping:=true 이면 전역 지도
# GBPlanner + PCI (ROS 1 형식 YAML을 실행 시 ROS 2 파라미터로 변환)
ros2 launch gbplanner gbplanner_ros2.launch.py config_folder:=ugv/cute_smb \
    odometry_topic:=/odometry pointcloud_topic:=/velodyne_points
```

`config/ugv/cute_smb/`는 gbplanner3의 지상 로봇 설정(`ugv/gzc/urban_exploration`)에 원래 CUTE SMB 설정
(`main`의 `gbplanner2_ws/.../config/smb/`) 값을 덮어쓰고 `cute_*` 파라미터를 더한 것이다.
height mapping 설정은 `height_mapping/config/*.yaml` (frame: `base_link` / `odom`, 입력: `/velodyne_points`).

---

## 5. CUTE 파라미터 (`PlanningParams`)

| 파라미터 | 기본값 | 의미 |
|---|---|---|
| `cute_enable` | false | CUTE 동작 전체 on/off (false = upstream gbplanner3) |
| `cute_travel_map_topic` | /travel_map | `traversability`(비용, 낮을수록 좋음)와 `confidence` 레이어가 있는 grid map |
| `cute_sample_max_cost` / `_adaptive` | 0.4 / 0.3 | 샘플 위치의 발자국(원) 안 모든 셀 비용 상한 (일반 / adaptive sampler) |
| `cute_visit_alpha` / `_adaptive` | 0.2 / 0.4 | 가까운 전역 그래프 정점의 방문 횟수 n에 대해 확률 exp(-alpha n)로 샘플 유지 |
| `cute_edge_max_cost` | 0.3 | 간선 중심과 좌우(±상자 폭/2) 셀 비용 상한 |
| `cute_footprint_length` / `_width` | 0.605 / 0.410 | 발자국 원 = 대각선의 절반 (SMB) |
| `cute_conf_threshold` / `cute_conf_beta` | 0.8 / 20 | 경로상 confidence가 낮은 정점이 있으면 gain × exp(beta (thr − conf)) |
| `cute_visit_period` | 30 s | 오도메트리로 방문 횟수 갱신 주기 |
| `cute_visit_radius_local` / `_global` | 3 / 10 m | 방문 횟수를 올리는 반경 (local / global graph) |

`cute_enable: true`일 때 그 밖의 원래 CUTE 동작도 함께 켜진다: 샘플링 공간 경계 검사 생략, adaptive sampler의
상자 검사에서 unknown 허용, `num_loops_cutoff` 조기 종료 생략, 시간 예산 초과 시 즉시 homing (`auto_homing_enable`일 때),
그리고 confidence 값이 없는 위치에 새 정점이 생기면 그 정점에서 추가 간선을 만들지 않는 것(원래 코드의 early return).

---

## 6. 실험 환경

* **OS**: Ubuntu 24.04
* **ROS**: ROS 2 Jazzy
* **GPU**: NVIDIA GPU (CUDA 지원)

## License

CUTE_planner는 GPL-3.0 (`LICENSE`). 포함된 패키지는 각자의 라이선스를 따른다:
gbplanner_ros, pci_general (BSD-3-Clause, Autonomous Robots Lab), voxblox, minkindr (BSD, ETH Zurich ASL),
adaptive_obb (Autonomous Robots Lab), mav_msgs (ASL 2.0, ETH Zurich ASL), height_mapping (Ikhyeon Cho, Korea Univ.).
각 디렉터리의 `LICENSE` / `package.xml`을 참고.
