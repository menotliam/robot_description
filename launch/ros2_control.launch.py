"""Bring up the Week 9 control backend, with optional Week 7 navigation."""

from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo,
    OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _after_success(process, actions, description):
    def on_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            message = f'{description} failed (exit {event.returncode})'
            return [LogInfo(msg=message), EmitEvent(event=Shutdown(reason=message))]
        return [LogInfo(msg=f'{description} succeeded'), *actions]

    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))


def _bringup(context, share):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    backend = arg('backend')
    world_name = 'wt07_room_obstacle.world' if arg('obstacle') == 'true' else 'wt05_room.world'
    world = arg('world') or str(share / 'worlds' / world_name)
    document = xacro.process_file(
        str(share / 'urdf' / 'robot.urdf.xacro'),
        mappings={'control_backend': backend, 'controllers_file': arg('controllers')},
    ).toxml()
    # The Humble Gazebo plugin forwards the URDF as a ROS parameter override.
    # XML comment text containing ": " is invalid in that YAML scalar.
    description = ElementTree.tostring(ElementTree.fromstring(document), encoding='unicode')

    gazebo_share = Path(get_package_share_directory('gazebo_ros'))
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_share / 'launch' / 'gazebo.launch.py')),
        launch_arguments={'world': world, 'gui': arg('gui')}.items(),
    )
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': description, 'use_sim_time': True}],
        output='screen',
    )
    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-topic', 'robot_description', '-entity', 'diff_bot', '-timeout', '45',
                   '-x', arg('x'), '-y', arg('y'), '-z', '0.01', '-Y', arg('yaw')],
    )

    nav_enabled = arg('nav2') == 'true'
    rviz_config = share / 'rviz' / 'sim.rviz'
    ready_actions = []
    if nav_enabled:
        nav_share = Path(get_package_share_directory('nav2_bringup'))
        rviz_config = nav_share / 'rviz' / 'nav2_default_view.rviz'
        ready_actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav_share / 'launch' / 'bringup_launch.py')),
            launch_arguments={
                'map': arg('map'), 'params_file': arg('nav2_params'),
                'use_sim_time': 'true', 'autostart': 'true',
                'use_composition': arg('use_composition'),
            }.items(),
        ))
    ready_actions.append(Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', str(rviz_config)], parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    ))

    ready = Node(
        package='robot_description', executable='control_ready', output='screen',
        parameters=[{'use_sim_time': True, 'require_control': backend == 'ros2_control',
                     'require_scan': nav_enabled}],
    )
    handlers = [_after_success(ready, ready_actions, 'Control data readiness')]
    after_spawn = [ready]
    if backend == 'ros2_control':
        spawner = Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['joint_state_broadcaster', 'diff_drive_controller',
                       '-c', '/controller_manager', '--controller-manager-timeout', '30',
                       '--service-call-timeout', '10', '--switch-timeout', '10'],
        )
        handlers.append(_after_success(spawner, [ready], 'Controller activation'))
        after_spawn = [spawner]
    handlers.append(_after_success(spawn, after_spawn, 'Gazebo robot spawn'))
    return [*handlers, gazebo, state_publisher, spawn]


def generate_launch_description():
    share = Path(get_package_share_directory('robot_description'))
    args = [
        DeclareLaunchArgument('backend', default_value='ros2_control',
                              choices=['ros2_control', 'legacy']),
        *[DeclareLaunchArgument(name, default_value=default, choices=['true', 'false'])
          for name, default in [('nav2', 'false'), ('obstacle', 'false'),
                                ('gui', 'true'), ('rviz', 'false')]],
        DeclareLaunchArgument('world', default_value=''),
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'wt05_room.yaml')),
        DeclareLaunchArgument('controllers', default_value=str(
            share / 'config' / 'ros2_controllers.yaml')),
        DeclareLaunchArgument('nav2_params', default_value=str(share / 'config' / 'nav2_params.yaml')),
        DeclareLaunchArgument('use_composition', default_value='False'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='-1.8'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]
    return LaunchDescription([*args, OpaqueFunction(function=_bringup, args=[share])])
