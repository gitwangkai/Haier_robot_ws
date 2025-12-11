# 第一阶段:
#FROM ros:humble-perception
#FROM arm64v8/ros:humble-perception
#FROM amd64/ros:humble-perception
FROM osrf/ros:humble-desktop-full
#COPY sources.list /etc/apt

RUN apt-get update &&\
  apt-get install -y --no-install-recommends --fix-missing \
  build-essential\
  ninja-build\
  unzip\
  ros-humble-rmw-cyclonedds-cpp\
  bash-completion\
  python3-argcomplete\
  wget&&\
  apt-get clean

RUN mkdir -p /root/ros2_ws/src
ADD ./src /root/ros2_ws/src

WORKDIR /root/ros2_ws

RUN /bin/bash -c ". /opt/ros/humble/setup.bash && \
                  rosdep install --from-paths src --ignore-src --rosdistro=${ROS_DISTRO} -y && \
                  # colcon build && \
                  rm -rf src"
RUN sed -i '5c export ROS_DOMAIN_ID=15 ' /ros_entrypoint.sh && \
    sed -i '3c export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ' /ros_entrypoint.sh

CMD ros2 launch  robot_bringup  robot.launch.py

#sudo docker build --platform linux/arm64/v8 -t aidlux/ros_arm64:haier_robot_driver .