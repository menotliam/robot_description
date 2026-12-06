# Week 9 · ROS 2 Control on diff_bot

The Week 9 launch uses the existing robot, worlds, map and sensors. Gazebo Classic loads `GazeboSystem` and its embedded Controller Manager. The legacy Week 3–7 launch files still select their original Gazebo backend. Run each experiment in its own ROS domain and use one velocity source at a time.

## Build and bring-up

On Ubuntu 22.04 with ROS 2 Humble and Gazebo Classic:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
rosdep install --from-paths src/robot_description --ignore-src -r -y --rosdistro humble
colcon build --packages-select robot_description
source install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94
export CYCLONEDDS_URI="$HOME/ros2_ws/src/robot_description/wt09/cyclonedds.xml"
ros2 launch robot_description ros2_control.launch.py gui:=true rviz:=false
```

Use the same ROS environment on each terminal. On the test host, the default Cyclone packet size exposed a LiDAR publisher but delivered no scan data. The supplied profile limits RTPS packets to 1200 bytes with 1000-byte fragments. The ordinary Gazebo LiDAR plugin delivered complete 360-ray messages with that profile. The new launch defaults to `backend:=ros2_control`, `nav2:=false`, `obstacle:=false`, and spawn pose `x:=0.0 y:=-1.8 yaw:=0.0`. Use `backend:=legacy` to reproduce the old Gazebo plugins. `gui:=false` runs the server alone. `rviz:=true` adds RViz. Custom files can be specified with `world:=`, `controllers:=`, `map:=` and `nav2_params:=`. When changing the Nav2 spawn pose, keep AMCL's initial pose and the map origin consistent.

The Humble diff-drive controller subscribes to its unstamped input remapped to `/cmd_vel` and publishes to `/odom`. A physical interface claim is visible when active. Twist is shared with teleoperation and Nav2. The controller brakes toward zero once input goes stale for 0.5 simulation seconds. Acceleration limits delay the instant the limited output and measured wheels reach zero.

```bash
ros2 daemon start
ros2 control list_controllers --claimed-interfaces
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 topic info --no-daemon -v /odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -p turn:=0.5
```

Press `i` to drive forward, comma to reverse, `j` and `l` to rotate, and `k` to stop. Press Ctrl+C in the teleop terminal before starting Nav2 or deterministic motion.

## Reproduce the evidence

Install Xvfb, Openbox, xdotool, xterm, ImageMagick, Graphviz, Poppler, Python Matplotlib and Cyclone DDS as needed. Tools require local UDP/TCP and X11 socket access. First build and source the environment above. The output directory for each run must be new. Use free ROS domains and display numbers.

```bash
cd ~/ros2_ws/src/robot_description
out=~/wt09_work/evidence/repeat
fig=~/wt09_work/report/figures_repeat
wt09/preflight.sh
python3 wt09/run_evidence.py legacy "$out/legacy" "$fig" --domain 40 --display 159
python3 wt09/run_evidence.py control "$out/control" "$fig" --domain 41 --display 160
python3 wt09/analyze.py "$out/control/motion" --plot "$fig/plot_timeout.png"
python3 wt09/analyze.py "$out/legacy/reverse" --legacy
python3 wt09/run_evidence.py basic "$out/basic" "$fig" --domain 44 --display 161
python3 wt09/run_evidence.py obstacle "$out/obstacle" "$fig" --domain 45 --display 162
```

The six motion cases run in the Week 5 room. Analysis takes a steady interval after the acceleration ramp, joins feedback by wheel name, rotates world-frame ground-truth velocity into the robot heading, interpolates ground-truth pose to odometry timestamps, and aligns the two trajectories at the start of each measurement window. Timeout compares the last received Twist with the limited output, measured joint feedback and Gazebo ground-truth speed.

`wt09/verify.sh DIRECTORY [control|legacy|nav]` inspects a running simulation and keeps CLI stdout plus the original TF PDF and DOT file. For a manual Nav2 run:

```bash
ros2 launch robot_description ros2_control.launch.py nav2:=true gui:=true rviz:=true
ros2 run robot_description nav_mission --ros-args -p "goals:=['A']" \
  -p out_dir:="$HOME/wt09_work/evidence" -p run_name:=manual_basic
```

Use a fresh launch with `obstacle:=true` and omit the goals override for the unchanged A–F mission. Goal F is inside the island. The maneuver results characterize the simulated robot and this test route. Ground truth is an evaluation signal, while odometry uses wheel-position feedback.

`analyze_nav.py` compares obstacle runs using their `goals.csv`, `loc.csv` and `ground_truth.csv`. It accepts an optional plain-world run and renders the measured paths with `--map maps/wt05_room.yaml --plot path.png`. For direct Xacro inspection in ros2_control mode, pass the absolute controller YAML as `controllers_file:=...`. The Week 9 launch passes it automatically.
