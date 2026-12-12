<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/logo_dark.svg">
    <img src="assets/logo_light.svg" alt="CUTE-Planner" width="560">
  </picture>
</p>

<p align="center">
  <b>Confidence-aware Uneven Terrain Exploration</b><br>
  <a href="https://sparolab.github.io/research/cute_planner/">Project page</a> ·
  ROS 1 Noetic · ROS 2 Jazzy · built on GBPlanner 3
</p>

CUTE-Planner explores uneven terrain with a ground robot. It builds a local height map with a per-cell
**confidence**, turns it into a traversability cost, and makes the graph-based exploration planner
(GBPlanner 3) sample, connect and score paths with that cost and confidence: low-confidence paths get more
gain, risky cells are never sampled or crossed. With `cute_enable: false` the planner is upstream GBPlanner 3.

## Layout

```
common/height_mapping_core   ROS-free height map (Kalman / moving-average / statistical estimators)
ros1/                        ROS 1 Noetic (catkin)
  src/height_mapping           height mapping nodes (local, global, sensor processor, confidence)
  src/terrain_travel           heuristic_travel: height map -> /travel_map (slope, roughness, step, cost)
  patches/gbplanner_ros.patch  CUTE on GBPlanner 3 (ntnu-arl gbplanner3)
  thirdparty/                  GBPlanner 3, PCI, adaptive OBB, voxblox, BehaviorTree.CPP, catkin helpers
  docker/
ros2/                        ROS 2 Jazzy (colcon), same packages and parameters
  src/height_mapping  src/terrain_travel
  patches/                     CUTE on the GBPlanner 3 ROS 2 port; mav_msgs include path
  thirdparty/                  GBPlanner 3 ROS 2 port (gbplanner_ros, pci_general, adaptive_obb_ros, voxblox), mav_comm
  docker/
tools/confidence_eval/       confidence statistics of saved global maps
```

The CUTE change to GBPlanner is the same on both sides (one patch per ROS version, identical hunks).
Each `setup.sh` fetches the upstream sources, applies the patches and builds.

## ROS 2 Jazzy

```bash
git clone https://github.com/sparolab/CUTE-Planner.git && cd CUTE-Planner
docker compose -f ros2/docker/docker-compose.yaml up -d --build      # optional; xhost +local: for RViz
docker exec -it cute-jazzy bash                                      # the repository is at /root/CUTE-Planner
ros2/setup.sh && source ros2/install/setup.bash
```

```bash
ros2 launch height_mapping cute_planner.launch.py config_folder:=ugv/cute_smb \
    odometry_topic:=/odometry pointcloud_topic:=/velodyne_points
ros2 service call /planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger
```

## ROS 1 Noetic

```bash
docker compose -f ros1/docker/docker-compose.yaml up -d --build
docker exec -it cute-noetic bash
ros1/setup.sh && source ros1/devel/setup.bash        # SIM=0: without GBPlanner's Gazebo simulators
```

```bash
roslaunch height_mapping run.launch                  # /height_mapping/local/map
rosrun terrain_travel heuristic_travel               # /travel_map
roslaunch gbplanner ugv_gzc_urban_exploration.launch config_folder:=ugv/cute_smb   # GBPlanner + PCI in its Gazebo urban world
rosservice call /planner_control_interface/std_srvs/automatic_planning
```

NVIDIA GPU in Docker: add `-f ros{1,2}/docker/docker-compose.nvidia.yaml`.

## Parameters

GBPlanner (`PlanningParams`, in `config/ugv/cute_smb/gbplanner_config.yaml`):

| Parameter | Default | Meaning |
|---|---|---|
| `cute_enable` | false | all of CUTE on/off (false = upstream GBPlanner 3) |
| `cute_travel_map_topic` | /travel_map | grid map with `traversability` (cost, lower is better) and `confidence` |
| `cute_sample_max_cost` / `_adaptive` | 0.4 / 0.3 | cost limit of every cell under the footprint of a sample |
| `cute_edge_max_cost` | 0.3 | cost limit along an edge (centre and both sides) |
| `cute_footprint_length` / `_width` | 0.605 / 0.410 | robot footprint (SMB) |
| `cute_conf_threshold` / `cute_conf_beta` | 0.8 / 20 | gain × exp(beta (thr − conf)) for paths through low-confidence vertices |
| `cute_visit_alpha` / `_adaptive` | 0.2 / 0.4 | keep a sample with probability exp(−alpha n), n = visits of the nearest vertex |
| `cute_visit_period`, `cute_visit_radius_local` / `_global` | 30 s, 3 / 10 m | visit counting |

Traversability (`heuristic_travel`): `slope_crit_deg` 20, `roughness_crit` 0.15, `step_crit` 0.2, weights
`slope_weight` 0.5, `roughness_weight` 0.7, `step_weight` 0.25 (cost = Σ weight · min(1, value / crit));
`detrend` (roughness and step from the local ground plane) and `slope_window` (plane size) are off / 3 by default.

## Branches

`main` holds both ROS versions. The earlier versions are kept as `archive/ros1-gbplanner2`
(ROS 1, GBPlanner 2: the original CUTE code) and `archive/ros2-gbplanner3` (ROS 2 only).

## License

GPL-3.0 (`LICENSE`). The fetched packages keep their own licenses: gbplanner_ros, pci_general, adaptive_obb
(BSD-3-Clause, Autonomous Robots Lab), voxblox, minkindr, mav_comm (BSD / Apache-2.0, ETH Zurich ASL);
height_mapping by Ikhyeon Cho (Korea University).
