ROS_DISTRO=humble
export ROS_DOMAIN_ID=100
sleep 12
ifconfig eth0 192.168.1.120


# export ROS_LOCALHOST_ONLY=1
export CYCLONEDDS_URI=file:///home/aidlux/Haier_robot_ws/install/robot_bringup/share/robot_bringup/param/cyclonedds.xml # cyclonedds 的配置文件，没有可以不写
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp # 可选rmw_cyclonedds_cpp / rmw_fastrtps_cpp

ENVFILE=/home/aidlux/Haier_robot_ws/install/setup.bash # ros2的环境

if [ -f ${ENVFILE} ] ; then
  echo "Loading robot env..."
  source /opt/ros/${ROS_DISTRO}/setup.bash
  source ${ENVFILE}
  #nohup ros2 run aid_robot_py launch_manager_node &
  ros2 launch robot_bringup robot_timer.launch.py
else
  echo "ros robot ws not found"
fi
