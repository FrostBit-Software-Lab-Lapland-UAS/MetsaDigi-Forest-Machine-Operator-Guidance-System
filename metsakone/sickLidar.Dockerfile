FROM ros:humble

# install ros package
RUN apt-get update
RUN apt-get install -y ros-$ROS_DISTRO-rmw-cyclonedds-cpp
RUN apt-get install -y ros-$ROS_DISTRO-diagnostic-updater
RUN apt-get install -y ros-$ROS_DISTRO-diagnostic-msgs
RUN apt-get install -y ros-$ROS_DISTRO-sick-scan-xd

RUN rm -rf /var/lib/apt/lists/*
RUN echo 'source "/opt/ros/$ROS_DISTRO/setup.bash"' >> ~/.bashrc

SHELL ["/bin/bash", "-c"]

WORKDIR /app

CMD ["ros2", "launch", "sick_scan_xd", "sick_multiscan.launch.py", "hostname:=192.168.0.1", "udp_receiver_ip:=192.168.0.100", "tf_publish_rate:=0", "frame_id:=sick_lidar"]
