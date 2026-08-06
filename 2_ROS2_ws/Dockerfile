FROM osrf/ros:humble-desktop-full

RUN apt-get update -qq \
    && apt-get install -y -qq \
        ros-humble-ros2-control \
        ros-humble-ros2-controllers \
        ros-humble-ros2controlcli \
        ros-humble-joint-state-broadcaster \
        ros-humble-joint-trajectory-controller \
        ros-humble-ign-ros2-control \
        ros-humble-gazebo-ros2-control \
        ros-humble-rviz2 \
        python3-pip \
        python3-scipy \
        python3-serial \
        libignition-gazebo6-dev \
        libignition-plugin-dev \
        git \
        patch \
    && pip3 install smbus2 \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m -s /bin/bash ros2 && echo "ros2:ros2" | chpasswd && usermod -aG sudo ros2
RUN echo "source /opt/ros/humble/setup.bash" >> /home/ros2/.bashrc \
    && echo "source /ws/install/setup.bash 2>/dev/null" >> /home/ros2/.bashrc

ENV IGN_GAZEBO_RESOURCE_PATH=/usr/share/ignition/ignition-gazebo6
ENV IGNITION_VERSION=fortress
ENV RCUTILS_LOGGING_USE_STDOUT=1
ENV RCUTILS_COLORIZED_OUTPUT=1

RUN mkdir -p /ws && chown ros2:ros2 /ws

COPY patches/gz_ros2_control_position_gain.patch /tmp/gz_ros2_control_position_gain.patch

# Patched gz_ros2_control (source build overlay in /gz_overlay, outside the /ws volume mount).
# Upstream GazeboSimSystem::initSim() reads position_proportional_gain from a ROS parameter on
# the hardware node handle, which our launch never populates — the weak 0.1 default is used.
# The patch reads it from the URDF <hardware> <param> instead (see
# jethexa.ros2_control.xacro) and raises the built-in default to 100.0. The entrypoint sources
# /gz_overlay/install/setup.bash ahead of /opt/ros so pluginlib loads this lib first.
RUN git clone --branch humble --depth 1 \
        https://github.com/ros-controls/gz_ros2_control.git /gz_overlay/src/gz_ros2_control \
    && patch -p1 -d /gz_overlay/src/gz_ros2_control < /tmp/gz_ros2_control_position_gain.patch \
    && rm -f /tmp/gz_ros2_control_position_gain.patch \
    && bash -c 'source /opt/ros/humble/setup.bash && cd /gz_overlay && colcon build --packages-select gz_ros2_control' \
    && rm -rf /gz_overlay/src /gz_overlay/build /gz_overlay/log

COPY scripts/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# ROS bridge for external tooling (ros-mcp MCP server, opencode plugins):
# rosbridge_websocket (ws://localhost:9090) + rosapi. Separate layer so the
# expensive gz_ros2_control overlay layers above stay cached on rebuilds.
RUN apt-get update -qq \
    && apt-get install -y -qq \
        ros-humble-rosbridge-suite \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
