#!/usr/bin/env bash
# CUTE-Planner, ROS 2 Jazzy: fetch the sources (GBPlanner 3 ROS 2 port: sparolab/gbplanner_ros, ros2/), apply the CUTE patch, build.
#   ros2/setup.sh            submodules + patches + colcon build (Release)
#   BUILD=0 ros2/setup.sh    sources only
set -euo pipefail
cd "$(dirname "$0")"; ROOT=$(cd .. && pwd)
git -C "$ROOT" submodule update --init --recursive ros2/thirdparty
apply() {   # apply REPO PATCH [DIR]: once (skip if already applied); DIR = the patch's root inside REPO
  local d=${3:+--directory=$3}
  if git -C "$1" apply $d --reverse --check "$2" 2>/dev/null; then echo "patch already applied: $1${3:+/$3}"
  else git -C "$1" apply $d "$2" && echo "patched: $1${3:+/$3}"; fi
}
apply thirdparty/gbplanner_ros "$PWD/patches/gbplanner_ros.patch" ros2   # sparolab/gbplanner_ros: ROS 2 port in ros2/
apply thirdparty/mav_comm "$PWD/patches/mav_comm.patch"
# only what CUTE needs from the upstream repositories; not the fork's ROS 1 tree
for p in thirdparty/gbplanner_ros/ros1 thirdparty/gbplanner_ros/ros2/{ugv_simulator,planner_gazebo_sim,gbplanner_ui,vcstool} \
         thirdparty/mav_comm/{mav_comm,mav_planning_msgs,mav_state_machine_msgs,mav_system_msgs}; do
  [ -d "$p" ] && touch "$p/COLCON_IGNORE"
done
[ "${BUILD:-1}" = 1 ] || exit 0
set +u; source /opt/ros/jazzy/setup.bash; set -u   # ROS setup files read unset variables
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "done: source $PWD/install/setup.bash"
