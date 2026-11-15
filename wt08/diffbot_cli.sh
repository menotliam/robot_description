#!/usr/bin/env bash
# WT08 - Example 2: DiffBot. Chay trong TERMINAL 2, sau khi TERMINAL 1 da chay:
#
#   ros2 launch ros2_control_demo_example_2 diffbot.launch.py 2>&1 | tee ~/wt08_logs/diffbot_launch.log
#
# Terminal 2:
#   source /opt/ros/humble/setup.bash && source ~/ws_wt08/install/setup.bash
#   bash wt08/diffbot_cli.sh
source "$(dirname "$0")/common.sh"

step D1 "Kiem tra he thong DiffBot"
run diffbot_d1 ros2 control list_hardware_components -v
run diffbot_d1 ros2 control list_hardware_interfaces
run diffbot_d1 ros2 control list_controllers
shot wt08_d1_diffbot_cli.png "Terminal 2: command interface la velocity; state interface la position + velocity; 2 controller active"

step D2 "Lai DiffBot: v = 0.7 m/s, w = 1.0 rad/s trong 10 s (sau do tu dung)"
run diffbot_d2 ros2 topic info /cmd_vel
( timeout 14 ros2 topic echo /joint_states --csv > "$LOG/diffbot_d2_joint_states.csv" 2>/dev/null & )
sleep 1
timeout 10 ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: auto, twist: {linear: {x: 0.7}, angular: {z: 1.0}}}" > /dev/null 2>&1 || true
echo " ... da ngung gui /cmd_vel, doi 3 s ..."
sleep 3
run diffbot_d2 ros2 topic echo --once /diffbot_base_controller/odom
shot wt08_d2_rviz_circle.png "RViz: hop cam chay vong tron (chup TRONG luc dang lai neu kip)"
shot wt08_d2_wheel_cmds.png "Terminal 1: 'Writing commands: 43.33 left / 50.00 right' roi ve 0.00 sau khi ngung gui"

step D3 "Doi phan cung, giu nguyen controller: mock_components/GenericSystem"
echo " 1) Sang Terminal 1, nhan Ctrl+C."
echo " 2) Chay lai:"
echo "    ros2 launch ros2_control_demo_example_2 diffbot.launch.py use_mock_hardware:=True 2>&1 | tee ~/wt08_logs/diffbot_mock_launch.log"
echo " 3) Doi RViz hien len roi quay lai day."
if [ -z "$AUTO" ]; then read -rp " >> Xong thi nhan Enter... " _; fi
run diffbot_d3 ros2 control list_hardware_components
run diffbot_d3 ros2 control list_controllers
timeout 4 ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: auto, twist: {linear: {x: 0.7}, angular: {z: 1.0}}}" > /dev/null 2>&1 || true
run diffbot_d3 ros2 topic echo --once /joint_states
shot wt08_d3_mock.png "Terminal 2: plugin name: mock_components/GenericSystem, cung controller; position banh xe da tang"

echo
echo "Xong DiffBot. Nen log de gui: tar czf ~/wt08_logs.tgz -C ~ wt08_logs"
