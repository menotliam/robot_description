#!/usr/bin/env bash
# WT08 - Example 1: RRBot. Chay trong TERMINAL 2, sau khi TERMINAL 1 da chay:
#
#   mkdir -p ~/wt08_logs
#   ros2 launch ros2_control_demo_example_1 rrbot.launch.py 2>&1 | tee ~/wt08_logs/rrbot_launch.log
#
# Terminal 2:
#   source /opt/ros/humble/setup.bash && source ~/ws_wt08/install/setup.bash
#   bash wt08/rrbot_cli.sh
#
# Moi buoc dung lai cho Enter de ban kip chup man hinh. Log (khong mau) nam trong ~/wt08_logs/.
source "$(dirname "$0")/common.sh"

step R1 "Hardware component nao dang duoc nap? (list_hardware_components -v)"
run rrbot_r1 ros2 control list_hardware_components -v
shot wt08_r1_hw_components.png "Terminal 2: RRBot, type system, plugin, state active, 2 command + 2 state interface"

step R2 "Interface nao co, ai dang giu? Controller nao dang chay?"
run rrbot_r2 ros2 control list_hardware_interfaces
run rrbot_r2 ros2 control list_controllers
shot wt08_r2_interfaces_controllers.png "Terminal 2: command interface [available] [claimed]; 2 controller active"

step R3 "Controller la node nao, chay trong tien trinh nao? (so sanh voi Nav2)"
run rrbot_r3 ros2 node list
run rrbot_r3 ros2 lifecycle nodes
run rrbot_r3 bash -c "ps -eo pid,comm | grep -E 'ros2_control|robot_state|forward|joint_state' || true"
shot wt08_r3_nodes_lifecycle.png "Terminal 2: controller co ten node nhung 'ros2 lifecycle nodes' rong; chi 1 tien trinh ros2_control_node"

step R4 "Gui lenh vi tri cho forward_position_controller: [0.5, 0.5] rad, ghi /joint_states 20 s"
( timeout 22 ros2 topic echo /joint_states --csv > "$LOG/rrbot_r4_joint_states.csv" 2>/dev/null & )
sleep 2
run rrbot_r4 ros2 topic pub --once /forward_position_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.5, 0.5]}"
echo " ... doi 20 s cho tay may di chuyen (xem RViz va log Terminal 1) ..."
sleep 20
run rrbot_r4 ros2 topic echo --once /joint_states
shot wt08_r4_rviz_forward.png "RViz: tay may da nghieng; kem Terminal 1 dong 'Writing commands: 0.50 ...' va 'Reading states' dang tang dan"

step R5 "Nap them joint_trajectory_position_controller va dua ve inactive"
run rrbot_r5 ros2 control load_controller joint_trajectory_position_controller
run rrbot_r5 ros2 control list_controllers
run rrbot_r5 ros2 control set_controller_state joint_trajectory_position_controller inactive
run rrbot_r5 ros2 control list_controllers
shot wt08_r5_load_jtc.png "Terminal 2: JTC unconfigured -> inactive, forward_position_controller van active"

step R6 "THU XUNG DOT: bat JTC trong khi forward_position_controller van giu joint1/position, joint2/position"
run rrbot_r6 ros2 control switch_controllers --activate joint_trajectory_position_controller
run rrbot_r6 ros2 control list_controllers
shot wt08_r6_conflict.png "Terminal 2: 'Error switching controllers' + Terminal 1: 'Resource conflict ... is already claimed'"

step R7 "Doi dung cach: tat controller cu va bat controller moi trong MOT lenh"
run rrbot_r7 ros2 control switch_controllers --activate joint_trajectory_position_controller --deactivate forward_position_controller
run rrbot_r7 ros2 control list_controllers
run rrbot_r7 ros2 control list_hardware_interfaces
shot wt08_r7_switch.png "Terminal 2: forward inactive, JTC active; interface van [claimed] (nay do JTC giu)"

step R8 "Gui quy dao cho JTC: joint1 -> -0.5, joint2 -> 0.8 trong 3 s"
run rrbot_r8 ros2 topic pub --once /joint_trajectory_position_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint1, joint2], points: [{positions: [-0.5, 0.8], time_from_start: {sec: 3}}]}"
echo " ... doi 15 s ..."
sleep 15
shot wt08_r8_rviz_jtc.png "RViz: tay may o tu the moi (tuy chon)"

step R9 "VONG DOI PHAN CUNG: dua RRBot ve inactive (xem Terminal 1 dem nguoc 3 s)"
run rrbot_r9 ros2 control set_hardware_component_state RRBot inactive
run rrbot_r9 ros2 control list_hardware_components -v
run rrbot_r9 ros2 control list_controllers
shot wt08_r9_hw_inactive.png "Terminal 1: 'Deactivating ... 3.0/2.0/1.0 seconds left'; Terminal 2: state inactive, interface van available, JTC van active"

step R10 "Dua RRBot ve unconfigured"
run rrbot_r10 ros2 control set_hardware_component_state RRBot unconfigured
run rrbot_r10 ros2 control list_hardware_components -v
run rrbot_r10 ros2 control list_controllers
shot wt08_r10_hw_unconfigured.png "Terminal 2: interface [unavailable], nhung JTC VAN active"

step R11 "Bat lai RRBot (active) va quan sat: tay may tu quay ve dich cu cua JTC"
( timeout 20 ros2 topic echo /joint_states --csv > "$LOG/rrbot_r11_joint_states.csv" 2>/dev/null & )
sleep 2
run rrbot_r11 ros2 control set_hardware_component_state RRBot active
echo " ... doi 16 s ..."
sleep 16
run rrbot_r11 ros2 control list_hardware_components
shot wt08_r11_hw_reactivate.png "Terminal 1: 'Reading states' ve 0.00 roi tang dan, 'Writing commands' van -0.50 / 0.80"

echo
echo "Xong RRBot. Dung Terminal 1 (Ctrl+C). Log nam trong $LOG"
