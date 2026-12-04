"""
Task 3: send Nav2 a goal.

  ros2 launch week_9 launch.py
  ros2 run week_9_solution task3

As task 2, sets AMCL's initial pose, then waits for Nav2 to be active, and asks it to take the
robot to (0.0, 2.0) in the map. Nav2 plans a path there and follows it: watch it in RViz.

Based on:
https://github.com/ros-navigation/navigation2/blob/main/nav2_simple_commander/nav2_simple_commander/example_nav_to_pose.py
"""

import sys

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

# The robot's start pose, as in week_9's launch.py: x_pose, y_pose, yaw_pose
INITIAL_X = -2.0
INITIAL_Y = -0.5


class Task3(Node):

    def __init__(self):
        # On the simulation's clock, as Nav2 is
        super().__init__('task3_node',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])

        self.navigator = BasicNavigator()

        initial_pose = PoseStamped()
        initial_pose.header.frame_id = 'map'
        initial_pose.header.stamp = self.get_clock().now().to_msg()
        initial_pose.pose.position.x = INITIAL_X
        initial_pose.pose.position.y = INITIAL_Y
        initial_pose.pose.orientation.z = 0.0
        initial_pose.pose.orientation.w = 1.0
        self.navigator.setInitialPose(initial_pose)

        # With nav2:=slam there is no AMCL, and no initial pose to set: wait with
        # waitUntilNav2Active(localizer='slam_toolbox') instead
        self.navigator.waitUntilNav2Active()

        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg()
        goal_pose.pose.position.x = 0.0
        goal_pose.pose.position.y = 2.0
        goal_pose.pose.orientation.w = 1.0

        self.navigator.goToPose(goal_pose)

    def destroy_node(self):
        self.navigator.destroy_node()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    # In an executor of its own, rather than rclpy.spin(node): see task2.py
    executor = SingleThreadedExecutor()
    node = None

    try:
        # In the try, as the node waits for Nav2 in its constructor, and Ctrl+C may come then
        node = Task3()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        sys.exit(1)
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
