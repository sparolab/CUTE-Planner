<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/logo_dark.png" />
    <img src="assets/logo_light.png" alt="CUTE-Planner: Confidence-aware Uneven Terrain Exploration Planner" width="560" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/CUTE-Planner"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="#ros-1-noetic"><img src="https://img.shields.io/badge/ROS-Noetic-blue" /></a>
  <a href="#ros-2-jazzy"><img src="https://img.shields.io/badge/ROS2-Jazzy-blue" /></a>
  <a href="#docker"><img src="https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white" /></a>
  <br />
  <a href="https://sparolab.github.io/research/cute_planner/"><img src="https://img.shields.io/badge/Project-Page-blue" /></a>
  <a href="https://arxiv.org/abs/2511.12984"><img src="https://img.shields.io/badge/arXiv-b33737?logo=arXiv" /></a>
  <a href="https://ieeexplore.ieee.org/abstract/document/11436759"><img src="https://img.shields.io/badge/IEEE-iSpaRo-00629B?logo=ieee&logoColor=white" /></a>
  <a href="https://youtu.be/El7rOJfYT8E"><img src="https://img.shields.io/badge/YouTube-FF0000?logo=youtube&logoColor=white" /></a>
  <img src="assets/demo_main_crater.gif" alt="CUTE-Planner exploring Main Crater in MarsLab: third-person view with the traversability map (left), top view (right)" width="100%" />
  <p>
    <strong>[iSpaRo 2025] CUTE-Planner: Confidence-aware Uneven Terrain Exploration Planner</strong>
  </p>
</div>

______________________________________________________________________

A ground robot explores uneven terrain with a planner that knows how much to trust its own map:

- :mountain: **Height mapping**: a local height map with a per-cell **confidence** (Kalman, moving-average or statistical estimators).
- :traffic_light: **Traversability**: slope, roughness and step turn the height map into a cost map (`/travel_map`, cost and confidence).
- :compass: **Exploration**: [GBPlanner 3](https://github.com/ntnu-arl/gbplanner_ros) samples, connects and scores paths with that cost and confidence: risky cells are never sampled or crossed, and paths through low-confidence cells earn more gain, so the robot looks again where its map is unsure.

> [!NOTE]
> With `cute_enable: false` the planner is upstream GBPlanner 3.

______________________________________________________________________

## :package: Installation

```bash
git clone https://github.com/sparolab/CUTE-Planner.git
cd CUTE-Planner
```

> [!NOTE]
> Each side's `setup.sh` fetches the upstream sources (submodules), applies our patches and builds.

### Docker

```bash
xhost +local:docker

# ROS 1
docker compose -f ros1/docker/docker-compose.yaml up -d --build
docker exec -it cute-noetic bash          # the repository is at /root/CUTE-Planner

# ROS 2
docker compose -f ros2/docker/docker-compose.yaml up -d --build
docker exec -it cute-jazzy bash
```

> [!TIP]
> NVIDIA GPU: add `-f ros{1,2}/docker/docker-compose.nvidia.yaml`.

### From source

<details open>
  <summary><strong>ROS 1 (Noetic)</strong></summary>

```bash
ros1/setup.sh && source ros1/devel/setup.bash        # SIM=0: without GBPlanner's Gazebo simulators
```

</details>

<details open>
  <summary><strong>ROS 2 (Jazzy)</strong></summary>

```bash
ros2/setup.sh && source ros2/install/setup.bash
```

</details>

______________________________________________________________________

## :rocket: Run

### ROS 1 (Noetic)

```bash
roslaunch height_mapping run.launch                  # /height_mapping/local/map
rosrun terrain_travel heuristic_travel               # /travel_map
roslaunch gbplanner ugv_gzc_urban_exploration.launch config_folder:=ugv/cute_smb   # GBPlanner + PCI in its Gazebo urban world
rosservice call /planner_control_interface/std_srvs/automatic_planning
```

### ROS 2 (Jazzy)

This example requires odometry on `/odometry` and point-cloud data on `/velodyne_points`. The launch file enables
simulated time by default (`use_sim_time:=true`), so timestamps on `/clock` must advance.

```bash
ros2 launch height_mapping cute_planner.launch.py config_folder:=ugv/cute_smb \
    odometry_topic:=/odometry pointcloud_topic:=/velodyne_points
ros2 service call /planner_control_interface/std_srvs/automatic_planning std_srvs/srv/Trigger
```

______________________________________________________________________

## :gear: Configuration

The planner (`cute_*` in GBPlanner's `gbplanner_config.yaml`), the traversability rule and the height mapping nodes
are set by parameters, the same on both ROS versions. See the [parameter guide](docs/PARAMETERS.md).

______________________________________________________________________

## :file_folder: Layout

```
common/height_mapping_core   ROS-free height map (Kalman / moving-average / statistical estimators)
ros1/                        ROS 1 Noetic (catkin)
  src/height_mapping           height mapping nodes (local, global, sensor processor, confidence)
  src/terrain_travel           heuristic_travel: height map -> /travel_map (slope, roughness, step, cost)
  patches/gbplanner_ros.patch  CUTE on GBPlanner 3 (ntnu-arl gbplanner3)
  thirdparty/                  gbplanner_ros (GBPlanner 3, PCI, adaptive OBB, voxblox; its ros1/), BehaviorTree.CPP, catkin helpers
  docker/
ros2/                        ROS 2 Jazzy (colcon), same packages and parameters
  src/height_mapping  src/terrain_travel
  patches/                     CUTE on the GBPlanner 3 ROS 2 port; mav_msgs include path
  thirdparty/                  gbplanner_ros (the same set ported to ROS 2; its ros2/), mav_comm
  docker/
tools/confidence_eval/       confidence statistics of saved global maps
docs/                        parameter guide
```

GBPlanner 3 comes from [sparolab/gbplanner_ros](https://github.com/sparolab/gbplanner_ros), a fork of
[ntnu-arl/gbplanner_ros](https://github.com/ntnu-arl/gbplanner_ros) with the upstream set in `ros1/` and its ROS 2 Jazzy
port in `ros2/`. The CUTE change to GBPlanner is the same on both sides (one patch per ROS version, identical hunks).

**Branches.** `main` holds both ROS versions. [`isparo-2025`](https://github.com/sparolab/CUTE-Planner/tree/isparo-2025)
keeps the code of the iSpaRo 2025 paper (ROS 1, GBPlanner 2).

______________________________________________________________________

## Citation

If you use CUTE-Planner in your research, please cite our paper: [IEEE iSpaRo 2025](https://ieeexplore.ieee.org/abstract/document/11436759).

```bibtex
@inproceedings{park2025cute,
  title={CUTE-Planner: Confidence-aware Uneven Terrain Exploration Planner},
  author={Park, Miryeong and Cho, Dongjin and Kim, Sanghyun and Cho, Younggun},
  booktitle={2025 International Conference on Space Robotics (iSpaRo)},
  pages={72--78},
  year={2025},
  organization={IEEE}
}
```

## Contributing

We envision CUTE-Planner as a community-driven project and love to see it grow through contributions from the community. We would love to see your face in the list below, just open a Pull Request!

<a href="https://github.com/sparolab/CUTE-Planner/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=sparolab/CUTE-Planner" />
</a>

## Acknowledgements

CUTE-Planner builds on [GBPlanner](https://github.com/ntnu-arl/gbplanner_ros) (Autonomous Robots Lab, NTNU) and
[voxblox](https://github.com/ethz-asl/voxblox) (ETH Zurich ASL). We thank the authors for open-sourcing their work.

## Special Thanks

- [Team APRL](https://aprl.dgist.ac.kr/) for [MarsLab](https://kimhoyun-robotair.github.io/MarsLab/), the Mars simulation used for our demos.
- [RCI Lab](https://rcilab.khu.ac.kr/) for the Gazebo simulator.
- [Ikhyeon Cho](https://ikhyeoncho.com/) for height_mapping, on which CUTE-Planner's height mapping is built.
