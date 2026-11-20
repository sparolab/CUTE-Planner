FROM osrf/ros:jazzy-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy
ENV COLCON_WS=/root/ros2_ws

# Build tools and the system dependencies of the ROS 2 workspace (gbplanner3 port + height mapping).
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
    libgoogle-glog-dev \
    libgflags-dev \
    libprotobuf-dev \
    protobuf-compiler \
    libzmq3-dev \
    libopencv-dev \
    ros-jazzy-pcl-ros \
    ros-jazzy-pcl-conversions \
    ros-jazzy-grid-map \
    ros-jazzy-behaviortree-cpp \
    ros-jazzy-interactive-markers \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-tf2-eigen \
    ros-jazzy-rosbag2-cpp \
    ros-jazzy-message-filters \
    && rm -rf /var/lib/apt/lists/*

# rosdep (skip init if the base image already did it)
RUN [ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init; \
    rosdep update --rosdistro $ROS_DISTRO

# Commonly-used command-line and development tools.
RUN apt-get update && apt-get install --yes \
    curl \
    gdb \
    iproute2 \
    iputils-ping \
    less \
    mesa-utils \
    nano \
    net-tools \
    rsync \
    sudo \
    tmux \
    tree \
    unzip \
    vim \
    wget \
    zip \
    && rm -rf /var/lib/apt/lists/*

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "[ -f /root/ros2_ws/install/setup.bash ] && source /root/ros2_ws/install/setup.bash" >> /root/.bashrc
WORKDIR /root/ros2_ws
