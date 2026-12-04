"""
As autonomous_navigation.py, but with a multithreaded executor, and callback groups.

  ros2 launch week_9 launch.py
  ros2 run week_9_solution autonomous_navigation_multithreaded

The timer, an odom subscriber, and the cmd_vel publisher are each in a mutually exclusive
callback group of their own, so the odom callback runs alongside the control loop, in another of
the executor's threads, rather than waiting for it to return.

A state machine, run from a timer at 10 Hz:

  SET_GOAL    pick one of the remaining goals at random, with a random heading, and go there
  NAVIGATING  wait for Nav2 to get there; cancel the goal if it takes more than 30 seconds
  SPINNING    on arrival, spin 180 degrees with Nav2's spin behavior
  BACKUP      then back up 15 cm with Nav2's backup behavior, and pick the next goal
  HOMING      when the goals run out, or every 300 seconds, drive back to the map's origin
              directly, publishing cmd_vel without Nav2

Times are in simulated time.

Based on:
https://github.com/ros-navigation/navigation2/blob/main/nav2_simple_commander/nav2_simple_commander/example_nav_to_pose.py
"""

from enum import Enum
import math
import random
import sys

from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf_transformations import euler_from_quaternion, quaternion_from_euler

# The robot's start pose, as in week_9's launch.py: x_pose, y_pose, yaw_pose
INITIAL_X = -2.0
INITIAL_Y = -0.5
INITIAL_YAW = 0.0  # degrees


class State(Enum):
    SET_GOAL = 0
    NAVIGATING = 1
    SPINNING = 2
    BACKUP = 3
    HOMING = 4


class AutonomousNavigation(Node):

    def __init__(self):
        # On the simulation's clock, as Nav2 is
        super().__init__('autonomous_navigation_multithreaded',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])

        self.state = State.SET_GOAL

        subscriber_callback_group = MutuallyExclusiveCallbackGroup()
        publisher_callback_group = MutuallyExclusiveCallbackGroup()
        timer_callback_group = MutuallyExclusiveCallbackGroup()

        self.odom_subscriber = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            10,
            callback_group=subscriber_callback_group)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.x = 0.0
        self.y = 0.0
        self.distance = 0.0
        self.angle = 0.0

        self.current_goal = 0
        self.potential_goals = []

        self.potential_goals.append(Point(x=0.0, y=0.0))

        self.potential_goals.append(Point(x=0.0, y=-2.0))
        self.potential_goals.append(Point(x=0.0, y=-1.0))
        self.potential_goals.append(Point(x=0.0, y=1.0))
        self.potential_goals.append(Point(x=0.0, y=2.0))

        self.potential_goals.append(Point(x=-2.0, y=0.0))
        self.potential_goals.append(Point(x=-1.0, y=0.0))
        self.potential_goals.append(Point(x=1.0, y=0.0))
        self.potential_goals.append(Point(x=2.0, y=0.0))

        self.navigator = BasicNavigator()

        initial_pose = PoseStamped()
        initial_pose.header.frame_id = 'map'
        initial_pose.header.stamp = self.get_clock().now().to_msg()
        initial_pose.pose.position.x = INITIAL_X
        initial_pose.pose.position.y = INITIAL_Y

        (initial_pose.pose.orientation.x,
         initial_pose.pose.orientation.y,
         initial_pose.pose.orientation.z,
         initial_pose.pose.orientation.w) = quaternion_from_euler(
            0, 0, math.radians(INITIAL_YAW), axes='sxyz')

        self.navigator.setInitialPose(initial_pose)

        self.navigator.waitUntilNav2Active()

        # TwistStamped, as the simulation's bridge expects
        self.cmd_vel_publisher = self.create_publisher(TwistStamped, 'cmd_vel', 10,
                                                       callback_group=publisher_callback_group)

        self.timer_period = 0.1  # 100 milliseconds = 10 Hz
        self.timer = self.create_timer(self.timer_period, self.control_loop,
                                       callback_group=timer_callback_group)

        self.previous_time = self.get_clock().now()

    def odom_callback(self, msg):
        self.get_logger().info(f'odom: ({msg.pose.pose.position.x:.2f}, '
                               f'{msg.pose.pose.position.y:.2f})')

    def control_loop(self):

        try:
            t = self.tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                rclpy.time.Time())

            self.x = t.transform.translation.x
            self.y = t.transform.translation.y

            (roll, pitch, yaw) = euler_from_quaternion([t.transform.rotation.x,
                                                        t.transform.rotation.y,
                                                        t.transform.rotation.z,
                                                        t.transform.rotation.w])

            self.distance = math.sqrt(self.x ** 2 + self.y ** 2)
            self.angle = math.atan2(self.y, self.x)

            # self.get_logger().info(f'self.x: {self.x:.2f}')
            # self.get_logger().info(f'self.y: {self.y:.2f}')
            # self.get_logger().info(f'yaw (degrees): {math.degrees(yaw):.2f}')
            # self.get_logger().info(f'distance: {self.distance:.2f}')
            # self.get_logger().info(f'angle (degrees): {math.degrees(self.angle):.2f}')

        except TransformException as e:
            self.get_logger().info(f'{e}')

        time_difference = self.get_clock().now() - self.previous_time

        if time_difference > Duration(seconds=300):
            self.navigator.cancelTask()
            self.previous_time = self.get_clock().now()
            self.get_logger().info('Homing...')
            self.state = State.HOMING

        self.get_logger().info(f'State: {self.state}')

        match self.state:

            case State.SET_GOAL:

                if len(self.potential_goals) == 0:
                    self.state = State.HOMING
                    return

                self.current_goal = random.randint(0, len(self.potential_goals) - 1)
                angle = random.uniform(-180, 180)

                goal_pose = PoseStamped()
                goal_pose.header.frame_id = 'map'
                goal_pose.header.stamp = self.get_clock().now().to_msg()
                goal_pose.pose.position = self.potential_goals[self.current_goal]

                del self.potential_goals[self.current_goal]

                (goal_pose.pose.orientation.x,
                 goal_pose.pose.orientation.y,
                 goal_pose.pose.orientation.z,
                 goal_pose.pose.orientation.w) = quaternion_from_euler(
                    0, 0, math.radians(angle), axes='sxyz')

                self.get_logger().info('Remaining goals:')

                for goal in self.potential_goals:
                    self.get_logger().info(f'{goal}')

                self.get_logger().info(f'Navigating to: ({goal_pose.pose.position.x:.2f}, '
                                       f'{goal_pose.pose.position.y:.2f}), {angle:.2f} degrees')

                self.navigator.goToPose(goal_pose)
                self.state = State.NAVIGATING

            case State.NAVIGATING:

                if not self.navigator.isTaskComplete():

                    feedback = self.navigator.getFeedback()
                    if not feedback:  # None until Nav2 sends its first feedback
                        return

                    eta = Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9
                    self.get_logger().info(f'Estimated time of arrival: {eta:.0f} seconds')

                    if Duration.from_msg(feedback.navigation_time) > Duration(seconds=30):
                        self.get_logger().info('Navigation took too long... cancelling')
                        self.navigator.cancelTask()

                else:

                    result = self.navigator.getResult()

                    match result:

                        case TaskResult.SUCCEEDED:
                            self.get_logger().info('Goal succeeded!')

                            self.get_logger().info('Spinning')

                            self.navigator.spin(spin_dist=math.radians(180), time_allowance=10)
                            self.state = State.SPINNING

                        case TaskResult.CANCELED:
                            self.get_logger().info('Goal was canceled!')

                            self.state = State.SET_GOAL

                        case TaskResult.FAILED:
                            self.get_logger().info('Goal failed!')

                            self.state = State.SET_GOAL

                        case _:
                            self.get_logger().info('Goal has an invalid return status!')

            case State.SPINNING:

                if not self.navigator.isTaskComplete():

                    feedback = self.navigator.getFeedback()
                    if feedback:
                        self.get_logger().info(
                            f'Turned: {math.degrees(feedback.angular_distance_traveled):.2f} '
                            'degrees')

                else:

                    result = self.navigator.getResult()

                    match result:

                        case TaskResult.SUCCEEDED:
                            self.get_logger().info('Goal succeeded!')

                            self.get_logger().info('Backing up')

                            self.navigator.backup(backup_dist=0.15, backup_speed=0.025,
                                                  time_allowance=10)
                            self.state = State.BACKUP

                        case TaskResult.CANCELED:
                            self.get_logger().info('Goal was canceled!')

                            self.state = State.SET_GOAL

                        case TaskResult.FAILED:
                            self.get_logger().info('Goal failed!')

                            self.state = State.SET_GOAL

                        case _:
                            self.get_logger().info('Goal has an invalid return status!')

            case State.BACKUP:

                if not self.navigator.isTaskComplete():

                    feedback = self.navigator.getFeedback()
                    if feedback:
                        self.get_logger().info(
                            f'Distance travelled: {feedback.distance_traveled:.2f} metres')

                else:

                    result = self.navigator.getResult()

                    match result:

                        case TaskResult.SUCCEEDED:
                            self.get_logger().info('Goal succeeded!')

                            self.state = State.SET_GOAL

                        case TaskResult.CANCELED:
                            self.get_logger().info('Goal was canceled!')

                            self.state = State.SET_GOAL

                        case TaskResult.FAILED:
                            self.get_logger().info('Goal failed!')

                            self.state = State.SET_GOAL

                        case _:
                            self.get_logger().info('Goal has an invalid return status!')

            case State.HOMING:

                if self.distance < 0.1:
                    self.navigator.spin(spin_dist=math.radians(180), time_allowance=10)
                    self.previous_time = self.get_clock().now()
                    self.get_logger().info('Made it home!')
                    self.state = State.SPINNING
                    return

                try:
                    t = self.tf_buffer.lookup_transform(
                        'base_footprint',
                        'map',
                        rclpy.time.Time())

                    x = t.transform.translation.x
                    y = t.transform.translation.y

                    (roll, pitch, yaw) = euler_from_quaternion([t.transform.rotation.x,
                                                                t.transform.rotation.y,
                                                                t.transform.rotation.z,
                                                                t.transform.rotation.w])

                    distance = math.sqrt(x ** 2 + y ** 2)
                    angle = math.atan2(y, x)

                    self.get_logger().info(f'x: {x:.2f}')
                    self.get_logger().info(f'y: {y:.2f}')
                    self.get_logger().info(f'yaw (degrees): {math.degrees(yaw):.2f}')
                    self.get_logger().info(f'distance: {distance:.2f}')
                    self.get_logger().info(f'angle (degrees): {math.degrees(angle):.2f}')

                    msg = TwistStamped()
                    msg.header.stamp = self.get_clock().now().to_msg()

                    if math.fabs(angle) > math.radians(15):
                        msg.twist.linear.x = 0.0
                    else:
                        msg.twist.linear.x = 0.3 * distance

                    msg.twist.angular.z = 0.5 * angle

                    self.cmd_vel_publisher.publish(msg)

                except TransformException as e:
                    self.get_logger().info(f'{e}')

            case _:
                pass

    def destroy_node(self):
        # Only this node's: Nav2 keeps running, for the next node to use. (In AURO2025 this also
        # called self.navigator.lifecycleShutdown(), which shuts down all of Nav2.)
        self.get_logger().info('Shutting down')
        self.navigator.destroy_node()
        super().destroy_node()


def main(args=None):

    # Without rclpy's signal handler, Ctrl+C is only a KeyboardInterrupt: ROS stays up until
    # rclpy.try_shutdown() below, so that callbacks still running, and destroy_node, can finish
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    # A multithreaded executor of its own: see the docstring above, and task2.py for why not
    # rclpy's global executor
    executor = MultiThreadedExecutor()
    node = None

    try:
        # In the try, as the node waits for Nav2 in its constructor, and Ctrl+C may come then
        node = AutonomousNavigation()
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
