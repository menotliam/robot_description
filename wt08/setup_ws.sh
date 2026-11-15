#!/usr/bin/env bash
# WT08 - Buoc 0: cai ros2_control va build ros2_control_demos (Example 1 RRBot, Example 2 DiffBot)
# Chay MOT LAN tren WSL2 (Ubuntu 22.04, ROS 2 Humble cai tu apt).
#
#   bash wt08/setup_ws.sh
#
# Luu y: ros2_control_demos KHONG co goi apt cho Humble, nen phai build tu source (nhanh humble).
set -e
source /opt/ros/humble/setup.bash

WS=${WS:-$HOME/ws_wt08}

echo "=== [1/4] Cai / cap nhat goi apt (ros2_control >= 2.54 de khop nhanh humble cua demos)"
sudo apt update
sudo apt install -y \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-ros2controlcli \
  ros-humble-xacro ros-humble-joint-state-publisher-gui ros-humble-rviz2 \
  ros-humble-ros2-controllers-test-nodes ros-humble-rqt-joint-trajectory-controller \
  ros-humble-backward-ros python3-colcon-common-extensions python3-rosdep git
# Nap ban moi nhat cho toan bo goi ROS da cai (tranh lech phien ban giua hardware_interface,
# controller_manager va code demos).
sudo apt upgrade -y

echo "=== [2/4] Lay ros2_control_demos (nhanh humble) vao $WS/src"
mkdir -p "$WS/src"
cd "$WS/src"
if [ ! -d ros2_control_demos ]; then
  git clone -b humble https://github.com/ros-controls/ros2_control_demos.git
else
  git -C ros2_control_demos pull --ff-only || true
fi

echo "=== [3/4] rosdep cho Example 1, Example 2"
cd "$WS"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update --rosdistro=humble
rosdep install -r -y --ignore-src --rosdistro humble --from-paths \
  src/ros2_control_demos/example_1 \
  src/ros2_control_demos/example_2 \
  src/ros2_control_demos/ros2_control_demo_description \
  src/ros2_control_demos/ros2_control_demo_test_utils

echo "=== [4/4] colcon build (Example 1, 2 va cac package chung ma chung can)"
# --packages-up-to: build ca cac package trong repo demos ma example_1/2 phu thuoc
# (ros2_control_demo_description, ros2_control_demo_test_utils). Dung --packages-select
# se loi: example_1 khai bao ros2_control_demo_test_utils nhung package do khong duoc build.
colcon build --symlink-install \
  --packages-up-to ros2_control_demo_example_1 ros2_control_demo_example_2 \
  --cmake-args -DBUILD_TESTING=OFF

echo
echo "Xong. Moi terminal moi can:"
echo "  source /opt/ros/humble/setup.bash && source $WS/install/setup.bash"
echo "Phien ban ros2_control dang dung:"
dpkg -l | awk '/ros-humble-(controller-manager|hardware-interface|ros2controlcli) /{print "  "$2, $3}'
