"""
Simulate a TurtleBot3 in the TurtleBot3 world, and navigate it with Nav2 on a map of that world.

  ros2 launch week_9 launch.py

Then send it goals from RViz ('Nav2 Goal'), or from a node, e.g.:

  ros2 run week_9 task3

This includes two of week_8's launch files, so that week_9 adds only its own map, Nav2 parameters
and nodes:

  week_8 turtlebot3_world_auro.launch.py  Gazebo, the world and the robot
  week_8 launch.py                        Nav2, with RViz, with nav2:=<map.yaml> or nav2:=slam

By default, Nav2 localises the robot with AMCL on maps/auro_map.yaml, with config/nav2_params.yaml,
a full copy of week_8's for this week's changes. AMCL needs to know where the robot starts: the
task nodes tell it (see week_9/task2.py), or give it with RViz's '2D Pose Estimate'. The map's
frame is the world's, so the robot's start pose in the world is also its pose in the map.

Avoid set_initial_pose:=true here. Gazebo and Nav2 start together, so AMCL can be given the start
pose before the robot is spawned, and then never localises it: AMCL keeps logging 'Please set the
initial pose...', and Nav2 never becomes active. Use it with week_8's launch.py instead, started
after the world.

Launch arguments:
  model           burger, waffle or waffle_pi (default: waffle_pi)
  x_pose, y_pose  the robot's start position in the world (default: -2.0, -0.5)
  yaw_pose        the robot's start heading (default: 0.0)
  headless        whether to run without the Gazebo GUI (default: false)
  nav2            slam, or a map's YAML file (default: package://week_9/maps/auro_map.yaml)
  keepout_mask    a keepout mask's YAML file, for areas to keep out of (default: none): see
                  week_8's launch.py
  params_file     Nav2's parameters (default: config/nav2_params.yaml)
  set_initial_pose whether AMCL starts at the robot's start pose (default: false; see above)
  rviz            whether to start RViz (default: true)
  rviz_config     RViz configuration (default: week_8's rviz/tb3_navigation2.rviz)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

package_name = 'week_9'


def generate_launch_description():
    package_share = get_package_share_directory(package_name)
    week_8_launch = os.path.join(get_package_share_directory('week_8'), 'launch')

    def config(name):
        return LaunchConfiguration(name)

    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument(
        'model', default_value='waffle_pi', choices=['burger', 'waffle', 'waffle_pi'],
        description='TurtleBot3 model'))
    for name, default, description in (
        ('x_pose', '-2.0', 'Robot start position in x (m)'),
        ('y_pose', '-0.5', 'Robot start position in y (m)'),
        ('yaw_pose', '0.0', 'Robot start heading (rad)'),
        ('headless', 'false', 'Whether to run without the Gazebo GUI'),
        ('nav2', 'package://week_9/maps/auro_map.yaml',
         "slam: build the map as the robot moves; otherwise a map's YAML file, as a path or "
         'package://<package>/<path>'),
        ('keepout_mask', '',
         "Keepout mask's YAML file, as a path or package://<package>/<path>; empty: no keepout "
         'areas'),
        ('params_file', os.path.join(package_share, 'config', 'nav2_params.yaml'),
         'Nav2 parameters file, as a path or package://<package>/<path>'),
        ('set_initial_pose', 'false',
         "With a map, whether AMCL starts at the robot's start pose, rather than waiting to be "
         'told it. Unreliable here, as AMCL can start before the robot is spawned: leave it '
         'false'),
        ('rviz', 'true', 'Whether to start RViz'),
        ('rviz_config', os.path.join(get_package_share_directory('week_8'), 'rviz',
                                     'tb3_navigation2.rviz'),
         'Full path to the RViz configuration file to use'),
    ):
        ld.add_action(DeclareLaunchArgument(name, default_value=default, description=description))

    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(week_8_launch,
                                                   'turtlebot3_world_auro.launch.py')),
        launch_arguments={name: config(name) for name in
                          ('model', 'x_pose', 'y_pose', 'yaw_pose', 'headless')}.items()))

    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(week_8_launch, 'launch.py')),
        launch_arguments={
            'nav2': config('nav2'),
            'keepout_mask': config('keepout_mask'),
            'params_file': config('params_file'),
            'set_initial_pose': config('set_initial_pose'),
            # AMCL's initial pose, with set_initial_pose: the start pose, as the map's frame is
            # the world's
            'x_pose': config('x_pose'),
            'y_pose': config('y_pose'),
            'yaw': config('yaw_pose'),
            'rviz': config('rviz'),
            'rviz_config': config('rviz_config'),
        }.items()))

    return ld
