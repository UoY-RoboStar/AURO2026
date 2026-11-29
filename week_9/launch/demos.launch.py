"""
Run one of Nav2's demos: a TurtleBot4 in the depot, with Nav2, and the demo's node.

  ros2 launch week_9 demos.launch.py demo:=security
  ros2 launch week_9 demos.launch.py demo:=picking
  ros2 launch week_9 demos.launch.py demo:=inspection
  ros2 launch week_9 demos.launch.py demo:=recoveries

The demos are ports of nav2_simple_commander's, in week_9/demos. The simulation and Nav2 are
nav2_bringup's tb4_simulation_launch.py, with its depot world, map, keepout and speed zones, and
route graph. (nav2_simple_commander's own demo launch files start the same world, but leave Nav2
and RViz on the wall clock, rather than the simulation's, and without the zones; and its demos'
positions are for another world, so the ports have their own, in the depot's map.)

Each demo sets the robot's initial pose itself, where the robot starts (see demos/common.py), then
waits for Nav2 to be active before it starts: that takes a while, after the simulation starts.

Launch arguments:
  demo      security, picking, inspection or recoveries (default: security)
  headless  whether to run without the Gazebo GUI (default: false)
  use_rviz  whether to start RViz (default: true)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEMOS = ['security', 'picking', 'inspection', 'recoveries']


def generate_launch_description():
    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument(
        'demo', default_value='security', choices=DEMOS, description='The demo to run'))
    ld.add_action(DeclareLaunchArgument(
        'headless', default_value='false', description='Whether to run without the Gazebo GUI'))
    ld.add_action(DeclareLaunchArgument(
        'use_rviz', default_value='true', description='Whether to start RViz'))

    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'tb4_simulation_launch.py')),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'use_sim_time': 'true',
        }.items()))

    ld.add_action(Node(
        package='week_9',
        executable=['demo_', LaunchConfiguration('demo')],
        parameters=[{'use_sim_time': True}],
        emulate_tty=True,
        output='screen'))

    return ld
