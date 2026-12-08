# ros-pyorbslam3 image: ORB-SLAM3 node, RealSense driver, RViz and rosbag2 (MCAP).
# Normally used through compose.yaml in the repository root (see the README, "Docker"):
#   docker compose build shell
# or by hand:
#   docker build -f docker/Dockerfile -t ros-pyorbslam3:jazzy .
# ORB-SLAM3 comes prebuilt in the pyorbslam3 wheel, so nothing heavy is compiled here.
ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base
ARG ROS_DISTRO

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PYTHONUNBUFFERED=1 \
    PYORBSLAM3_CACHE=/opt/pyorbslam3 \
    RCUTILS_COLORIZED_OUTPUT=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip libgl1 libegl1 libopengl0 libsm6 libice6 libxext6 libx11-6 \
        libgl1-mesa-dri usbutils \
        ros-${ROS_DISTRO}-realsense2-camera \
        ros-${ROS_DISTRO}-rviz2 \
        ros-${ROS_DISTRO}-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
# dependencies first, so editing the source does not redo them
COPY rosdep/ src/ros-pyorbslam3/rosdep/
COPY pyorbslam3_ros/package.xml src/ros-pyorbslam3/pyorbslam3_ros/
COPY pyorbslam3_ros_msgs/package.xml src/ros-pyorbslam3/pyorbslam3_ros_msgs/
RUN echo "yaml file:///ws/src/ros-pyorbslam3/rosdep/pyorbslam3.yaml" \
        > /etc/ros/rosdep/sources.list.d/50-pyorbslam3.list \
    && apt-get update && rosdep update --rosdistro ${ROS_DISTRO} \
    && rosdep install --from-paths src --ignore-src -y --rosdistro ${ROS_DISTRO} \
    && python3 -m pip install --no-cache-dir 'pyorbslam3>=0.1.4' \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -c "import pyorbslam3; print(pyorbslam3.vocabulary_path())" \
    && chmod -R a+rX /opt/pyorbslam3
# (the last two lines fetch ORBvoc.txt now, so containers start offline and as any user)

COPY . src/ros-pyorbslam3
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && colcon build && rm -rf log build

COPY docker/entrypoint.sh /entrypoint.sh
COPY docker/save_trajectory /usr/local/bin/save_trajectory
RUN chmod 0755 /entrypoint.sh /usr/local/bin/save_trajectory \
    && printf 'source /opt/ros/%s/setup.bash\nsource /ws/install/setup.bash\n' "${ROS_DISTRO}" \
        >> /etc/bash.bashrc

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
