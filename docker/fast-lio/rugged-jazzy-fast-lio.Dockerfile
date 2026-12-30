FROM ros:jazzy-ros-base

LABEL maintainer="Duarte Cruz <duarte.cruz@adai.pt>"

SHELL ["/bin/bash","-c"]

ENV DEBIAN_FRONTEND=noninteractive

# Install packages
RUN apt update \
    && apt install -y \
    build-essential \
    apt-utils \
    curl \
    git \
    git-lfs \
    wget \
    vim \
    nano \
    software-properties-common \
    cmake \
    lsb-release

# Install some python packages
RUN apt -y install \
    python3 \
    python3-scipy \
    python3-pip

# Install PCL and Eigen (required by FAST_LIO)
RUN apt -y install \
    libpcl-dev \
    libeigen3-dev \
    pcl-tools

RUN apt -y install \
    ros-$ROS_DISTRO-ament-cmake \
    ros-$ROS_DISTRO-rosidl-default-generators \
    ros-$ROS_DISTRO-rosidl-default-runtime \
    ros-$ROS_DISTRO-std-msgs \
    ros-$ROS_DISTRO-sensor-msgs \
    ros-$ROS_DISTRO-geometry-msgs \
    ros-$ROS_DISTRO-nav-msgs \
    ros-$ROS_DISTRO-rosgraph-msgs \
    ros-$ROS_DISTRO-rclcpp \
    ros-$ROS_DISTRO-rclpy \
    ros-$ROS_DISTRO-tf2-ros \
    ros-$ROS_DISTRO-tf2-geometry-msgs \
    ros-$ROS_DISTRO-ament-index-cpp \
    ros-$ROS_DISTRO-gz-sim-vendor \
    ros-$ROS_DISTRO-gz-math-vendor \
    ros-$ROS_DISTRO-gz-msgs-vendor \
    ros-$ROS_DISTRO-gz-transport-vendor \
    ros-$ROS_DISTRO-gz-plugin-vendor \
    ros-$ROS_DISTRO-ros-gz-sim \
    ros-$ROS_DISTRO-ros-gz-bridge \
    ros-$ROS_DISTRO-xacro \
    ros-$ROS_DISTRO-robot-state-publisher \
    ros-$ROS_DISTRO-joint-state-publisher \
    ros-$ROS_DISTRO-joint-state-publisher-gui \
    ros-$ROS_DISTRO-rviz2 \
    ros-$ROS_DISTRO-rmw-cyclonedds-cpp \
    ros-$ROS_DISTRO-pcl-conversions \
    ros-$ROS_DISTRO-pcl-ros \
    ros-$ROS_DISTRO-teleop-twist-keyboard \
    ros-$ROS_DISTRO-rosbag2 \
    ros-$ROS_DISTRO-rosbag2-cpp \
    python3-colcon-common-extensions

# Configure catkin workspace
ENV ROS2_WS=/root/ros2_ws
RUN mkdir -p $ROS2_WS/src

WORKDIR $ROS2_WS/src

# Clone FAST_LIO_ROS2
RUN git clone -b no-livox https://github.com/Gostimari/FAST_LIO_ROS2.git --recursive

# Install rosdep and initialize
RUN apt update && apt install -y python3-rosdep \
    && rosdep init || true \
    && rosdep update

# Install dependencies via rosdep
WORKDIR $ROS2_WS
RUN rosdep install --from-paths src --ignore-src -r -y

# Compile workspace
RUN . /opt/ros/$ROS_DISTRO/setup.sh && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
RUN echo "source /root/ros2_ws/install/setup.bash" >> ~/.bashrc
RUN echo "cd ros2_ws/" >> ~/.bashrc
RUN echo "export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia" >> ~/.bashrc
RUN echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> ~/.bashrc

# Clean-up
WORKDIR /root
RUN apt update && apt upgrade -y

CMD ["bash"]
