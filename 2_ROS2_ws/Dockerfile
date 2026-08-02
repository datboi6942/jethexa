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

COPY scripts/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR /ws

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
