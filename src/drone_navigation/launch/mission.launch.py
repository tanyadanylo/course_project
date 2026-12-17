"""ROS 2 part of the system: bridge, TF, SLAM, obstacles, mission, RViz.

Gazebo, ArduPilot SITL and the DDS agent are started by
scripts/run_scenario.sh before this launch file.

Example:
  ros2 launch drone_navigation mission.launch.py scenario:=t2_baseline \
      smoothing_mode:=one_iteration run_name:=T5_one
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import EmitEvent
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('drone_navigation')
    variant = os.path.join(share, 'config', 'variant6.yaml')
    scenario_name = LaunchConfiguration('scenario').perform(context)
    scenario = os.path.join(share, 'config', 'scenarios', f'{scenario_name}.yaml')
    if not os.path.isfile(scenario):
        raise RuntimeError(f'Unknown scenario file: {scenario}')

    overrides = {'use_sim_time': True}
    smoothing = LaunchConfiguration('smoothing_mode').perform(context)
    if smoothing:
        overrides['smoothing_mode'] = smoothing
    for name in ('run_name', 'log_dir'):
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = value
    seed = LaunchConfiguration('seed').perform(context)
    obstacle_overrides = dict(overrides)
    if seed:
        obstacle_overrides['seed'] = int(seed)

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
        arguments=['/course/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                   '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        remappings=[('/course/lidar', '/scan')],
        output='screen')
    tf_bridge = Node(
        package='drone_navigation', executable='tf_bridge_node',
        parameters=[variant, {'use_sim_time': True}], output='screen')
    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[os.path.join(share, 'config', 'slam.yaml'),
                    {'use_sim_time': True}],
        output='log')
    obstacles = Node(
        package='drone_navigation', executable='obstacle_manager',
        parameters=[variant, scenario, obstacle_overrides], output='screen')
    mission = Node(
        package='drone_navigation', executable='mission_node',
        parameters=[variant, scenario, overrides], output='screen',
        emulate_tty=True)
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        arguments=['-d', os.path.join(share, 'rviz', 'mission.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')), output='log')
    stop_all = RegisterEventHandler(OnProcessExit(
        target_action=mission,
        on_exit=[EmitEvent(event=Shutdown(reason='mission finished'))]))
    return [bridge, tf_bridge, slam, obstacles, mission, rviz, stop_all]


def generate_launch_description():
    """Declare arguments and nodes."""
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='t2_baseline',
                              description='File name in config/scenarios'),
        DeclareLaunchArgument('smoothing_mode', default_value='',
                              description='off | one_iteration | until_stable'),
        DeclareLaunchArgument('run_name', default_value=''),
        DeclareLaunchArgument('log_dir', default_value=''),
        DeclareLaunchArgument('seed', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_nodes),
    ])
