#!/usr/bin/env bash
# CUTE-Planner, ROS 1 Noetic: fetch the sources (GBPlanner 3: sparolab/gbplanner_ros, ros1/), apply the CUTE patch, build.
#   ros1/setup.sh            submodules + patch + catkin build (Release)
#   SIM=0 ros1/setup.sh      without GBPlanner's Gazebo simulator packages
#   BUILD=0 ros1/setup.sh    sources only
set -euo pipefail
cd "$(dirname "$0")"; ROOT=$(cd .. && pwd)
git -C "$ROOT" submodule update --init --recursive ros1/thirdparty
apply() {   # apply REPO PATCH [DIR]: once (skip if already applied); DIR = the patch's root inside REPO
  local d=${3:+--directory=$3}
  if git -C "$1" apply $d --reverse --check "$2" 2>/dev/null; then echo "patch already applied: $1${3:+/$3}"
  else git -C "$1" apply $d "$2" && echo "patched: $1${3:+/$3}"; fi
}
apply thirdparty/gbplanner_ros "$PWD/patches/gbplanner_ros.patch" ros1   # sparolab/gbplanner_ros: ROS 1 tree in ros1/
# not needed by CUTE (kindr also asks for CMake >= 3.28)
for p in thirdparty/misc/catkin_boost_python_buildtool/catkin_boost_python_buildtool_test thirdparty/misc/kindr; do touch "$p/CATKIN_IGNORE"; done
touch thirdparty/gbplanner_ros/ros2/CATKIN_IGNORE   # skip the ROS 2 tree (local: colcon honours CATKIN_IGNORE too)
for p in thirdparty/gbplanner_ros/ros1/{ugv_simulator,planner_gazebo_sim,gbplanner_ui}; do
  if [ "${SIM:-1}" = 0 ]; then touch "$p/CATKIN_IGNORE"; else rm -f "$p/CATKIN_IGNORE"; fi
done
[ "${BUILD:-1}" = 1 ] || exit 0
set +u; source /opt/ros/noetic/setup.bash; set -u   # ROS setup files read unset variables
catkin config --init --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release >/dev/null
catkin build
echo "done: source $PWD/devel/setup.bash"
