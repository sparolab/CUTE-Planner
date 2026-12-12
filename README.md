<div align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="assets/logo_dark.svg" />
    <img src="assets/logo_light.svg" alt="CUTE-Planner: Confidence-aware Uneven Terrain Exploration Planner" width="560" />
  </picture>
  <br />
  <a href="https://github.com/sparolab/CUTE-Planner/tree/isparo-2025"><img src="https://img.shields.io/badge/-C++-blue?logo=cplusplus" /></a>
  <a href="#package-installation"><img src="https://img.shields.io/badge/ROS-Noetic-blue" /></a>
  <a href="#docker"><img src="https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white" /></a>
  <br />
  <a href="https://sparolab.github.io/research/cute_planner/"><img src="https://img.shields.io/badge/Project-Page-blue" /></a>
  <a href="https://arxiv.org/abs/2511.12984"><img src="https://img.shields.io/badge/arXiv-b33737?logo=arXiv" /></a>
  <a href="https://ieeexplore.ieee.org/abstract/document/11436759"><img src="https://img.shields.io/badge/IEEE-iSpaRo-00629B?logo=ieee&logoColor=white" /></a>
  <a href="https://youtu.be/El7rOJfYT8E"><img src="https://img.shields.io/badge/YouTube-FF0000?logo=youtube&logoColor=white" /></a>
  <p>
    <strong>[iSpaRo 2025] CUTE-Planner: Confidence-aware Uneven Terrain Exploration Planner</strong>
  </p>
</div>

______________________________________________________________________

> **This branch keeps the code of the iSpaRo 2025 paper** (ROS 1 Noetic, GBPlanner 2). For current development,
> ROS 1 and ROS 2, and GBPlanner 3, use [`main`](https://github.com/sparolab/CUTE-Planner).

A ground robot explores uneven terrain with a planner that knows how much to trust its own map:

- :mountain: **Height mapping**: a local height map with a per-cell **confidence**.
- :traffic_light: **Traversability**: slope, roughness and step turn the height map into a cost map.
- :compass: **Exploration**: [GBPlanner 2](https://github.com/ntnu-arl/gbplanner_ros) samples, connects and scores paths with that cost and confidence.

______________________________________________________________________

## :package: Installation

```bash
git clone -b isparo-2025 https://github.com/sparolab/CUTE-Planner.git
cd CUTE-Planner
```

### Docker

```bash
xhost +local:docker
docker compose -f docker/docker-compose.yaml up -d --build      # GUI on NVIDIA: docker/docker-compose-gui-nvidia.yaml
docker exec -it cuteplanner bash
```

The compose file mounts (paths relative to it) `gbplanner2_ws/` and `height_mapping/` at `/root/gbplanner2_ws` and `/root/height_mapping`.

### Build

The planner and the height mapping are two catkin workspaces:

```bash
cd /root/gbplanner2_ws && catkin build       # GBPlanner 2 with CUTE, SMB simulator
cd /root/height_mapping && catkin_make       # height mapping + traversability (terrain_travel)
```

______________________________________________________________________

## :rocket: Run

```bash
# terminal 1: height mapping and traversability
cd /root/height_mapping && source devel/setup.bash
roslaunch height_mapping height_mapping.launch

# terminal 2: GBPlanner and the SMB simulation
cd /root/gbplanner2_ws && source devel/setup.bash
roslaunch gbplanner smb_sim.launch
```

Tested on Ubuntu 20.04, ROS Noetic, Gazebo, with an NVIDIA GPU (CUDA).

______________________________________________________________________

## :file_folder: Layout

```
docker/            Dockerfile and compose files (plain, GUI, GUI + NVIDIA)
gbplanner2_ws/     GBPlanner 2 with CUTE (src/exploration), the SMB simulator (src/sim) and their dependencies
height_mapping/    height mapping (src/height_mapping) and traversability (src/terrain_travel)
```

______________________________________________________________________

## Citation

If you use CUTE-Planner in your research, please cite our paper: [IEEE iSpaRo 2025](https://ieeexplore.ieee.org/abstract/document/11436759).

```bibtex
@inproceedings{park2025cute,
  author    = {Park, Miryeong and Cho, Dongjin and Kim, Sanghyun and Cho, Younggun},
  title     = {{CUTE-Planner}: Confidence-aware Uneven Terrain Exploration Planner},
  booktitle = {2025 International Conference on Space Robotics (iSpaRo)},
  pages     = {72--78},
  year      = {2025},
  doi       = {10.1109/iSpaRo66239.2025.11436759},
  eprint    = {2511.12984},
  archivePrefix = {arXiv},
}
```

## Acknowledgements

CUTE-Planner builds on [GBPlanner](https://github.com/ntnu-arl/gbplanner_ros) (Autonomous Robots Lab, NTNU),
[voxblox](https://github.com/ethz-asl/voxblox) (ETH Zurich ASL) and height_mapping by Ikhyeon Cho (Korea University).
We thank the authors for open-sourcing their work.

## License

GPL-3.0 ([`LICENSE`](LICENSE)). The included packages keep their own licenses.
