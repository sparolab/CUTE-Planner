FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=noetic
ENV CATKIN_WS=/root/gbplanner2_ws

# Install dependencies and ROS tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    python3-rosdep \
    python3-rosinstall \
    python3-vcstools \
    python3-catkin-tools \
    libgoogle-glog-dev \
    ros-noetic-joy \
    ros-noetic-twist-mux \
    ros-noetic-interactive-marker-twist-server \
    ros-noetic-octomap-ros \
    && rm -rf /var/lib/apt/lists/*

# Bootstrap rosdep (skip if already initialized)
RUN if [ -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then \
      rm /etc/ros/rosdep/sources.list.d/20-default.list; \
    fi && \
    rosdep init && \
    rosdep update --rosdistro $ROS_DISTRO
    
# Install commonly-used command-line tools.
RUN apt-get update && apt-get install --yes \
    curl \
    iproute2 \
    iputils-ping \
    less \
    mesa-utils \
    net-tools \
    rsync \
    software-properties-common \
    sudo \
    tmux \
    tree \
    unzip \
    usbutils \
    wget \
    zip \
    zsh
    
# Install commonly-used development tools.
RUN apt-get update && apt-get install --yes \
    build-essential \
    clang-12 \
    clang-format-12 \
    cmake \
    g++ \
    gdb \
    git \
    nano \
    valgrind \
    vim

