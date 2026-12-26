# syntax=docker/dockerfile:1.7
# Multi-arch image (linux/amd64, linux/arm64) for AntDroid ROS 2 Jazzy
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

# Install ROS 2 Jazzy packages and Python/serial dependencies
RUN apt-get update && apt-get install --no-install-recommends -y \
    python3-colcon-common-extensions \
    python3-pip \
    python3-serial \
    python3-rosdep \
    ros-${ROS_DISTRO}-rosbridge-server \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-joint-state-publisher \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-joy \
    ros-${ROS_DISTRO}-v4l2-camera \
    ros-${ROS_DISTRO}-web-video-server \
    udev \
    usbutils \
    && (apt-get install --no-install-recommends -y python3-smbus2 \
        || pip3 install --no-cache-dir --break-system-packages smbus2) \
    && rm -rf /var/lib/apt/lists/*

# Create workspace and copy ROS 2 packages
WORKDIR /ros2_ws
COPY ros2_ws/src /ros2_ws/src

# Build workspace (note: use --symlink-install in dev compose profile)
RUN /bin/bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release"

# Configure shell environment
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /etc/bash.bashrc && \
    echo "if [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi" >> /etc/bash.bashrc

ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/${ROS_DISTRO}/setup.bash && source /ros2_ws/install/setup.bash && exec \"$@\"", "--"]
CMD ["ros2", "launch", "antdroid_bringup", "sim.launch.py"]
