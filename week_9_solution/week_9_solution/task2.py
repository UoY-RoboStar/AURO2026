"""
Task 2: tell Nav2's localisation (AMCL) where the robot starts.

  ros2 launch week_9 launch.py
  ros2 run week_9_solution task2

AMCL cannot localise the robot on the map until it is told roughly where it is. This sets its
initial pose to the robot's start pose, as week_9's launch.py spawns it, which is also its pose in
the map, as the map's frame is the world's. In RViz, the particle cloud then appears around the
robot.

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


class Task2(Node):

    def __init__(self):
        # On the simulation's clock, as Nav2 is
        super().__init__('task2_node',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])

        self.navigator = BasicNavigator()

        initial_pose = PoseStamped()
        initial_pose.header.frame_id = 'map'
        initial_pose.header.stamp = self.get_clock().now().to_msg()
        initial_pose.pose.position.x = INITIAL_X
        initial_pose.pose.position.y = INITIAL_Y
        initial_pose.pose.orientation.z = 0.0
        initial_pose.pose.orientation.w = 1.0  # facing along x: a yaw of 0
        self.navigator.setInitialPose(initial_pose)

        # setInitialPose publishes the pose once, and that can be lost if AMCL has not yet been
        # discovered: this publishes it again until AMCL reports a pose, then waits for the rest
        # of Nav2 to be active
        self.navigator.waitUntilNav2Active()

    def destroy_node(self):
        self.navigator.destroy_node()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    # This node spins in an executor of its own: BasicNavigator spins itself in rclpy's global
    # executor, which rclpy.spin(node) would also use, and an executor cannot be spun from one of
    # its own callbacks ('Executor is already spinning'). That matters from task 4 on, which call
    # the navigator from a timer.
    executor = SingleThreadedExecutor()
    node = None

    try:
        # In the try, as the node waits for Nav2 in its constructor, and Ctrl+C may come then
        node = Task2()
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
