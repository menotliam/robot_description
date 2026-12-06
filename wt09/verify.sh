#!/usr/bin/env bash
# Run against an already running simulation, with the same ROS_DOMAIN_ID.
set -euo pipefail
out=${1:?usage: verify.sh OUTPUT_DIRECTORY [control|legacy|nav]}
mode=${2:-control}
mkdir -p "$out"
cd "$out"

run() {
    printf '$'; printf ' %s' "$@"; printf '\n'
    timeout -k 2 15 "$@"
}

if [[ "$mode" != legacy ]]; then
    run ros2 control list_controllers --claimed-interfaces > controllers.txt
    run ros2 control list_hardware_components > hardware.txt
    run ros2 control list_hardware_interfaces > interfaces.txt
    run ros2 param dump --no-daemon /diff_drive_controller > diff_drive_params.txt
    {
        run ros2 param get --no-daemon /controller_manager update_rate
        run ros2 param get --no-daemon /controller_manager use_sim_time
        run ros2 param get --no-daemon /controller_manager joint_state_broadcaster.type
        run ros2 param get --no-daemon /controller_manager diff_drive_controller.type
    } > manager_params.txt
fi

topics=(/cmd_vel /odom /joint_states /dynamic_joint_states /tf /tf_static /scan /imu /ground_truth)
[[ "$mode" != legacy ]] || topics=(/cmd_vel /odom /joint_states /tf /tf_static /scan /imu /ground_truth)
if [[ "$mode" == nav ]]; then
    topics+=(/cmd_vel_nav /map /amcl_pose)
    for node in map_server amcl controller_server planner_server smoother_server                 behavior_server bt_navigator waypoint_follower velocity_smoother; do
        run ros2 lifecycle get --no-daemon "/$node"
    done > lifecycle.txt
fi
for topic in "${topics[@]}"; do
    run ros2 topic info --no-daemon --spin-time 0.5 -v "$topic" > "topic_${topic#/}.txt"
done
run ros2 node list --no-daemon > nodes.txt
run ros2 run tf2_tools view_frames --wait-time 4 -o frames > tf_tree.txt
