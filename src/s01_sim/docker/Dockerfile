FROM ros:humble-ros-base-jammy
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-yaml python3-numpy python3-scipy python3-pip python3-pil \
    liburdfdom-tools libglvnd0 libegl1 libgl1 \
    ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rviz2 \
    ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-ign-ros2-control \
    ros-humble-ros-gz ros-humble-depth-image-proc ros-humble-rmw-cyclonedds-cpp ros-humble-navigation2 \
    ros-humble-nav2-bringup ros-humble-moveit ros-humble-foxglove-bridge \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
# Build context must be Haier_robot_ws; copy packages cleanly without external absolute symlinks.
COPY src/rohand_lites_urdf_ros2 /ws/src/rohand_lites_urdf_ros2
COPY src/haier_robot_urdf /ws/src/haier_robot_urdf
COPY src/aid_robot_msgs /ws/src/aid_robot_msgs
COPY src/s01_sim /ws/src/s01_sim
RUN source /opt/ros/humble/setup.bash && colcon build --packages-select rohand_lites_urdf_ros2 aid_robot_msgs haier_robot_urdf s01_sim --cmake-args -DBUILD_TESTING=OFF
ENV ROS_DOMAIN_ID=15 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1
ENV CYCLONEDDS_URI=file:///ws/src/s01_sim/config/cyclonedds.xml
ENV IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
ENV NVIDIA_VISIBLE_DEVICES=all NVIDIA_DRIVER_CAPABILITIES=all

ENTRYPOINT ["/ws/src/s01_sim/scripts/entrypoint.sh"]
CMD ["ros2", "launch", "s01_sim", "dashboard.launch.py", "backend:=mock"]

