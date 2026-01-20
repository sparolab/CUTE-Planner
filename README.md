# CUTE_planner

[CUTE-Planner: Confidence-aware Uneven Terrain Exploration Planner](https://sparolab.github.io/research/cute_planner/).

---

## 0. 시작하기 전 (중요)

`docker-compose up --build` 실행 전에, `docker/docker-compose.yaml` 파일의 `volumes` 경로를 **본인 PC의 실제 저장 경로에 맞게 수정**해야 함.

아래 두 줄에서:

```yaml
volumes:
  - /home/$USER/CUTE_planner/gbplanner2_ws:/root/gbplanner2_ws
  - /home/$USER/CUTE_planner/height_mapping:/root/height_mapping
```

* `/home/$USER/CUTE_planner/...` 부분을 **본인 로컬에 clone된 CUTE_planner의 절대경로**로 바꿔서 저장한 뒤 진행한다.

---

## 1. Repository Clone

```bash
git clone https://github.com/sparolab/CUTE_planner.git
cd CUTE_planner
```

---

## 2. Docker 환경 설정 및 실행

### 2.1 Docker Compose 빌드

```bash
cd docker
docker-compose up --build
```

### 2.2 컨테이너 실행

```bash
docker run -itd --privileged --gpus all --network host \
    -e DISPLAY=$DISPLAY \
    -v /home/$USER/CUTE_planner:/root \
    --name cuteplanner \
    /bin/bash
```
* 여기서도 절대경로를 맞춰 주어야 함.
### 2.3 로컬 터미널에서 X11 허용

```bash
xhost +local:
```

---

## 3. Workspace 빌드

컨테이너 내부(`/root`) 기준

### 3.1 GBPlanner Workspace 빌드

```bash
cd /CUTE_planner/gbplanner2_ws
catkin build
```

### 3.2 Height Mapping 빌드

```bash
cd /CUTE_planner/height_mapping
catkin_make
```

---

## 4. 실행 방법

### 4.1 Height Mapping 및 Traversability analysis 실행

```bash
cd /root/height_mapping
source devel/setup.bash
roslaunch height_mapping height_mapping.launch
```

### 4.2 GBPlanner 및 시뮬레이션 실행 (새 터미널)

```bash
cd /root/gbplanner2_ws
source devel/setup.bash
roslaunch gbplanner smb_sim.launch
```

---

## 5. 코드 구조

```text
CUTE_planner/
├── docker/                 # Docker / docker-compose 설정
├── gbplanner2_ws/          # GBPlanner (Global / Local Planner)
│   ├── src/
│   └── ...
├── height_mapping/         # Height Map + Traversability
│   ├── src/
│   └── ...
└── README.md
```

---

## 6. 실험 환경

* **OS**: Ubuntu 20.04
* **ROS**: Noetic
* **GPU**: NVIDIA GPU (CUDA 지원)
* **Simulator**: Gazebo
* **Robot**: SMB 기반 시뮬레이션 로봇

---

## 7. 참고 사항

* Height mapping과 GBPlanner는 **서로 다른 catkin workspace**로 구성되어 있음

* 실행 순서:

  1. `height_mapping.launch`
  2. `gbplanner smb_sim`

