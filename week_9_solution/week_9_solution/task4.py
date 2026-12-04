"""
Task 4: follow a goal's progress.

  ros2 launch week_9 launch.py
  ros2 run week_9_solution task4

As task 3, then checks on the goal once a second, from a timer: while Nav2 is still navigating, it
prints the estimated time of arrival from Nav2's feedback, and when it has finished, the result.

Based on:
https://github.com/ros-navigation/navigation2/blob/main/nav2_simple_commander/nav2_simple_commander/example_nav_to_pose.py
"""

import sys

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

# The robot's start pose, as in week_9's launch.py: x_pose, y_pose, yaw_pose
INITIAL_X = -2.0
INITIAL_Y = -0.5


class Task4(Node):

    def __init__(self):
        # On the simulation's clock, as Nav2 is
        super().__init__('task4_node',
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

        self.navigator.waitUntilNav2Active()

        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg()
        goal_pose.pose.position.x = 0.0
        goal_pose.pose.position.y = 2.0
        goal_pose.pose.orientation.w = 1.0

        self.navigator.goToPose(goal_pose)

        self.timer_period = 1.0  # 1 s
        self.timer = self.create_timer(self.timer_period, self.control_loop)

    def control_loop(self):
        if not self.navigator.isTaskComplete():
            feedback = self.navigator.getFeedback()
            if feedback:  # None until Nav2 sends its first feedback
                eta = Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9
                self.get_logger().info(f'Estimated time of arrival: {eta:.0f} seconds')
        else:
            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info('Goal succeeded!')
            elif result == TaskResult.CANCELED:
                self.get_logger().info('Goal was canceled!')
            elif result == TaskResult.FAILED:
                self.get_logger().info('Goal failed!')
            else:
                self.get_logger().info('Goal has an invalid return status!')

    def destroy_node(self):
        self.navigator.destroy_node()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    # In an executor of its own, rather than rclpy.spin(node), so that control_loop can call the
    # navigator: see task2.py
    executor = SingleThreadedExecutor()
    node = None

    try:
        # In the try, as the node waits for Nav2 in its constructor, and Ctrl+C may come then
        node = Task4()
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
