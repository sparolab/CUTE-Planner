# CUTE-Planner, ROS 2 Jazzy (gbplanner3 ROS 2 port + CUTE patch, height mapping).
FROM osrf/ros:jazzy-desktop-full
ENV DEBIAN_FRONTEND=noninteractive ROS_DISTRO=jazzy
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git python3-colcon-common-extensions python3-rosdep python3-vcstool \
      libgoogle-glog-dev libgflags-dev libprotobuf-dev protobuf-compiler libzmq3-dev libopencv-dev \
      ros-jazzy-pcl-ros ros-jazzy-pcl-conversions ros-jazzy-grid-map ros-jazzy-behaviortree-cpp \
      ros-jazzy-interactive-markers ros-jazzy-tf2-geometry-msgs ros-jazzy-tf2-eigen \
      ros-jazzy-rosbag2-cpp ros-jazzy-message-filters \
      curl less nano tmux vim wget \
    && rm -rf /var/lib/apt/lists/*
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "[ -f /root/CUTE-Planner/ros2/install/setup.bash ] && source /root/CUTE-Planner/ros2/install/setup.bash" >> /root/.bashrc
WORKDIR /root/CUTE-Planner/ros2
