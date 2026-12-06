#!/usr/bin/env bash
set -euo pipefail

: "${ROS_DISTRO:?Source /opt/ros/humble/setup.bash first}"
[[ "$ROS_DISTRO" == humble ]]
for cli in ros2 colcon xacro check_urdf gazebo Xvfb openbox xdotool xterm import pdftoppm; do
    command -v "$cli"
done
dpkg-query -W gazebo ros-humble-gazebo-ros2-control ros-humble-controller-manager \
    ros-humble-diff-drive-controller ros-humble-joint-state-broadcaster \
    ros-humble-nav2-bringup ros-humble-rmw-cyclonedds-cpp ros-humble-teleop-twist-keyboard
ros2 control list_controllers --help
ros2 run controller_manager spawner --help
ros2 run tf2_tools view_frames --help
