FROM ros:humble

# install ros package
RUN apt-get update
RUN apt-get install -y python3-opencv
RUN apt-get install -y ros-$ROS_DISTRO-cv-bridge
RUN apt-get install -y ros-$ROS_DISTRO-tf-transformations
RUN apt-get install -y ros-$ROS_DISTRO-xacro
RUN apt-get install -y ros-$ROS_DISTRO-robot-localization
RUN apt-get install -y ros-$ROS_DISTRO-navigation2
RUN apt-get install -y ros-$ROS_DISTRO-nav2-bringup
RUN apt-get install -y ros-$ROS_DISTRO-rmw-cyclonedds-cpp
RUN apt-get install -y ros-$ROS_DISTRO-slam-toolbox
RUN apt-get install -y ros-$ROS_DISTRO-pointcloud-to-laserscan
RUN apt-get install -y ros-$ROS_DISTRO-laser-filters
RUN apt-get install -y ros-$ROS_DISTRO-ntrip-client
RUN apt-get install -y python3-pip
# DejaVu Bold is the font the G1 HUD renders with
RUN apt-get install -y fonts-dejavu-core
RUN pip install --no-cache-dir "numpy<2" "opencv-python<4.12" scipy scikit-learn
RUN pip install pcl
RUN pip install ultralytics
RUN pip install open3d
RUN pip install "setuptools<70.0.0"
RUN rm -rf /var/lib/apt/lists/*

# G1 HUD (data_analyzer/g1_hud_node): Bluetooth LE and image rendering.
# Ubuntu 22.04's own Pillow (9.0) is too old; pip picks the newest release
# that still supports this image's Python 3.10.
RUN pip3 install --no-cache-dir "bleak>=0.22" "pillow>=10.1"
RUN echo 'source "/opt/ros/$ROS_DISTRO/setup.bash"' >> ~/.bashrc

SHELL ["/bin/bash", "-c"]

WORKDIR /app

COPY ros2_ws ros2_ws/

RUN cd ros2_ws && \
    rm -rf build install log && \
    source /opt/ros/${ROS_DISTRO}/setup.bash && \
    colcon build

ADD ros_entrypoint.sh /

ENTRYPOINT ["/ros_entrypoint.sh"]

CMD ["ros2", "launch", "robot", "run.launch.py", "use_sim_time:=true"]
