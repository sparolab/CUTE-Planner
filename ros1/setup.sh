#!/usr/bin/env bash
# CUTE-Planner, ROS 1 Noetic: fetch the upstream sources, apply the CUTE patch, build.
#   ros1/setup.sh            submodules + patch + catkin build (Release)
#   SIM=0 ros1/setup.sh      without GBPlanner's Gazebo simulator packages
#   BUILD=0 ros1/setup.sh    sources only
set -euo pipefail
cd "$(dirname "$0")"; ROOT=$(cd .. && pwd)
git -C "$ROOT" submodule update --init --recursive ros1/thirdparty
apply() {   # repo patch: apply once (skip if already applied)
  if git -C "$1" apply --reverse --check "$2" 2>/dev/null; then echo "patch already applied: $1"
  else git -C "$1" apply "$2" && echo "patched: $1"; fi
}
apply thirdparty/gbplanner_ros "$PWD/patches/gbplanner_ros.patch"
# not needed by CUTE (kindr also asks for CMake >= 3.28)
for p in thirdparty/misc/catkin_boost_python_buildtool/catkin_boost_python_buildtool_test thirdparty/misc/kindr; do touch "$p/CATKIN_IGNORE"; done
for p in thirdparty/gbplanner_ros/{ugv_simulator,planner_gazebo_sim,gbplanner_ui}; do
  if [ "${SIM:-1}" = 0 ]; then touch "$p/CATKIN_IGNORE"; else rm -f "$p/CATKIN_IGNORE"; fi
done
[ "${BUILD:-1}" = 1 ] || exit 0
source /opt/ros/noetic/setup.bash
catkin config --init --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release >/dev/null
catkin build
echo "done: source $PWD/devel/setup.bash"
