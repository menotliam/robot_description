"""navigation.launch.py - PSE_ROS_WT_07: Gazebo + robot + Nav2 (AMCL tren ban do tuan 5) + RViz2.

    ros2 launch robot_description navigation.launch.py                  # phong co vat can LA (mac dinh)
    ros2 launch robot_description navigation.launch.py obstacle:=false   # phong y het luc ve ban do

Thu tu khoi dong:
    1. Gazebo (world), robot_state_publisher, spawn_entity.py
    2. KHI spawn_entity.py thoat (robot da vao Gazebo -> da co /clock, /scan, TF odom->base_footprint):
       nav2_bringup/bringup_launch.py  = localization (map_server, amcl)
                                       + navigation (controller, smoother, planner, behavior,
                                         bt_navigator, waypoint_follower, velocity_smoother)
       va RViz2 voi cau hinh nav2_default_view.rviz cua nav2_bringup.

Tuy chon:
    obstacle:=true|false      world co them hop tim 0,6 x 0,6 m KHONG co trong ban do (mac dinh true)
    world:=<duong dan>        dung world khac (ghi de obstacle)
    map:=<file .yaml>         mac dinh maps/wt05_room.yaml (ban do tuan 5)
    nav2_params:=<file .yaml> mac dinh config/nav2_params.yaml
                              (KHONG dat ten params_file: gazebo.launch.py cua gazebo_ros cung doc
                              mot launch configuration ten params_file va se nap nham file nay
                              vao gzserver)
    use_composition:=False    moi server mot tien trinh rieng (mac dinh, de doc log tung node);
                              True = tat ca trong mot component container nhu mac dinh cua Humble
    gui:=false rviz:=false    chay khong giao dien
    x:= y:= yaw:=             vi tri spawn trong world. Doi thi phai doi initial_pose cua amcl
                              trong nav2_params.yaml (frame map = tu the spawn mac dinh 0; -1,8; 0)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory('robot_description')
    nav2_dir = get_package_share_directory('nav2_bringup')
    xacro_file = os.path.join(pkg_dir, 'urdf', 'robot.urdf.xacro')

    world_plain = os.path.join(pkg_dir, 'worlds', 'wt05_room.world')
    world_obst = os.path.join(pkg_dir, 'worlds', 'wt07_room_obstacle.world')

    # world:= de trong -> chon theo obstacle:=
    world = PythonExpression([
        "'", LaunchConfiguration('world'), "' if '", LaunchConfiguration('world'), "' else ('",
        world_obst, "' if '", LaunchConfiguration('obstacle'), "'.lower() == 'true' else '",
        world_plain, "')"])

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' wheel_collision:=sphere']), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world, 'gui': LaunchConfiguration('gui')}.items())

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'diff_bot',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.01', '-Y', LaunchConfiguration('yaw')],
        output='screen')

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={'map': LaunchConfiguration('map'),
                          'params_file': LaunchConfiguration('nav2_params'),
                          'use_sim_time': 'true',
                          'autostart': 'true',
                          'use_composition': LaunchConfiguration('use_composition'),
                          'log_level': LaunchConfiguration('log_level')}.items())

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(nav2_dir, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')), output='screen')

    start_after_spawn = RegisterEventHandler(OnProcessExit(
        target_action=spawn,
        on_exit=[LogInfo(msg='[WT07] Robot da spawn -> khoi dong Nav2 (bringup_launch.py) va RViz2'),
                 nav2, rviz]))

    return LaunchDescription([
        DeclareLaunchArgument('obstacle', default_value='true'),
        DeclareLaunchArgument('world', default_value=''),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg_dir, 'maps', 'wt05_room.yaml')),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(
            pkg_dir, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('use_composition', default_value='False'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-1.8'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        gazebo, rsp, spawn, start_after_spawn,
    ])
