# CUTE-Planner, ROS 1 Noetic (gbplanner3 + CUTE patch, height mapping, Gazebo simulation).
FROM osrf/ros:noetic-desktop-full
ENV DEBIAN_FRONTEND=noninteractive ROS_DISTRO=noetic
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git python3-catkin-tools python3-rosdep python3-vcstools \
      libgoogle-glog-dev libgflags-dev libprotobuf-dev protobuf-compiler autoconf libtool \
      ros-noetic-joy ros-noetic-twist-mux ros-noetic-interactive-marker-twist-server \
      ros-noetic-octomap-msgs ros-noetic-octomap-ros \
      ros-noetic-grid-map-core ros-noetic-grid-map-filters ros-noetic-grid-map-msgs ros-noetic-grid-map-ros \
      ros-noetic-grid-map-cv ros-noetic-grid-map-rviz-plugin \
      curl less nano tmux vim wget \
    && rm -rf /var/lib/apt/lists/*
RUN echo "source /opt/ros/noetic/setup.bash" >> /root/.bashrc && \
    echo "[ -f /root/CUTE_planner/ros1/devel/setup.bash ] && source /root/CUTE_planner/ros1/devel/setup.bash" >> /root/.bashrc
WORKDIR /root/CUTE_planner/ros1
