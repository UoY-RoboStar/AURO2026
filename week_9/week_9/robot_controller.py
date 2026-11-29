"""
Roam around near the robot's start, avoiding obstacles, without Nav2: as in earlier weeks.

  ros2 launch week_9 launch.py
  ros2 run week_9 robot_controller

A state machine, run from a timer at 10 Hz, driving the robot directly with cmd_vel:

  FORWARD    drive forwards; turn when the lidar sees an obstacle ahead or to a side, or after
             1 m, and return when further than ROAMING_RADIUS from the odom frame's origin
  TURNING    turn by the angle chosen, then go FORWARD
  RETURNING  head back to the odom frame's origin, until within HOME_RADIUS of it

It publishes cmd_vel itself, so do not run it while Nav2 is navigating.
"""

from enum import Enum
import math
import random
import sys

from geometry_msgs.msg import Pose, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf_transformations import euler_from_quaternion

LINEAR_VELOCITY = 0.3
ANGULAR_VELOCITY = 0.5

TURN_LEFT = 1
TURN_RIGHT = -1

SCAN_THRESHOLD = 0.5
SCAN_FRONT = 0
SCAN_LEFT = 1
SCAN_BACK = 2
SCAN_RIGHT = 3

ROAMING_RADIUS = 1.0
HOME_RADIUS = 0.5


def normalize_angle(angle):
    """Return angle, in radians, normalised to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class State(Enum):
    FORWARD = 0
    TURNING = 1
    RETURNING = 2


class RobotController(Node):

    def __init__(self):
        super().__init__('robot_controller')

        self.state = State.FORWARD
        self.pose = Pose()
        self.pose_history = []
        self.previous_pose = Pose()
        self.yaw = 0.0
        self.previous_yaw = 0.0
        self.turn_angle = 0.0
        self.turn_direction = TURN_LEFT
        self.scan_triggered = [False] * 4

        self.x_to_odom = 0.0
        self.y_to_odom = 0.0
        self.distance_to_odom = 0.0
        self.angle_to_odom = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.odom_subscriber = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            10)

        self.scan_subscriber = self.create_subscription(
            LaserScan,
            'scan',
            self.scan_callback,
            QoSPresetProfiles.SENSOR_DATA.value)

        # TwistStamped, as the simulation's bridge expects
        self.cmd_vel_publisher = self.create_publisher(TwistStamped, 'cmd_vel', 10)

        self.timer_period = 0.1  # 100 milliseconds = 10 Hz
        self.timer = self.create_timer(self.timer_period, self.control_loop)

    def odom_callback(self, msg):
        self.pose = msg.pose.pose

        (roll, pitch, yaw) = euler_from_quaternion([self.pose.orientation.x,
                                                    self.pose.orientation.y,
                                                    self.pose.orientation.z,
                                                    self.pose.orientation.w])

        self.yaw = yaw

    def scan_callback(self, msg):
        front_ranges = msg.ranges[331:359] + msg.ranges[0:30]
        left_ranges = msg.ranges[31:90]
        back_ranges = msg.ranges[91:270]
        right_ranges = msg.ranges[271:330]

        self.scan_triggered[SCAN_FRONT] = min(front_ranges) < SCAN_THRESHOLD
        self.scan_triggered[SCAN_LEFT] = min(left_ranges) < SCAN_THRESHOLD
        self.scan_triggered[SCAN_BACK] = min(back_ranges) < SCAN_THRESHOLD
        self.scan_triggered[SCAN_RIGHT] = min(right_ranges) < SCAN_THRESHOLD

    def control_loop(self):

        target_frame = 'base_link'
        source_frame = 'odom'

        try:
            t = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rclpy.time.Time())

            self.x_to_odom = t.transform.translation.x
            self.y_to_odom = t.transform.translation.y

            self.distance_to_odom = math.sqrt(self.x_to_odom ** 2 + self.y_to_odom ** 2)
            self.angle_to_odom = math.atan2(self.y_to_odom, self.x_to_odom)

        except TransformException as e:
            self.get_logger().info(f'{e}')

        self.get_logger().info(f'STATE: {self.state}')

        match self.state:

            case State.FORWARD:

                if self.scan_triggered[SCAN_FRONT]:
                    self.previous_yaw = self.yaw
                    self.state = State.TURNING
                    self.turn_angle = random.uniform(150, 170)
                    self.turn_direction = random.choice([TURN_LEFT, TURN_RIGHT])
                    return

                if self.scan_triggered[SCAN_LEFT] or self.scan_triggered[SCAN_RIGHT]:
                    self.previous_yaw = self.yaw
                    self.state = State.TURNING
                    self.turn_angle = 45
                    if self.scan_triggered[SCAN_LEFT] and self.scan_triggered[SCAN_RIGHT]:
                        self.turn_direction = random.choice([TURN_LEFT, TURN_RIGHT])
                    elif self.scan_triggered[SCAN_LEFT]:
                        self.turn_direction = TURN_RIGHT
                    else:  # self.scan_triggered[SCAN_RIGHT]
                        self.turn_direction = TURN_LEFT

                if self.distance_to_odom > ROAMING_RADIUS:
                    self.state = State.RETURNING
                    return

                msg = self.twist()
                msg.twist.linear.x = LINEAR_VELOCITY
                self.cmd_vel_publisher.publish(msg)

                difference_x = self.pose.position.x - self.previous_pose.position.x
                difference_y = self.pose.position.y - self.previous_pose.position.y
                distance = math.sqrt(difference_x ** 2 + difference_y ** 2)

                if distance > 1:
                    self.previous_yaw = self.yaw
                    self.state = State.TURNING
                    self.turn_angle = random.uniform(30, 150)
                    self.turn_direction = random.choice([TURN_LEFT, TURN_RIGHT])

            case State.TURNING:

                msg = self.twist()
                msg.twist.angular.z = self.turn_direction * ANGULAR_VELOCITY
                self.cmd_vel_publisher.publish(msg)

                yaw_difference = normalize_angle(self.yaw - self.previous_yaw)

                if math.fabs(yaw_difference) >= math.radians(self.turn_angle):
                    self.previous_pose = self.pose
                    self.state = State.FORWARD

            case State.RETURNING:

                if self.distance_to_odom < HOME_RADIUS:
                    self.previous_pose = self.pose
                    self.state = State.FORWARD

                msg = self.twist()

                scale_rotation_rate = 0.5
                msg.twist.angular.z = scale_rotation_rate * self.angle_to_odom

                scale_forward_speed = 0.25
                msg.twist.linear.x = scale_forward_speed * self.distance_to_odom

                self.cmd_vel_publisher.publish(msg)

            case _:
                pass

    def twist(self):
        """Return a TwistStamped of zero velocity, stamped now, to fill in."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        return msg

    def destroy_node(self):
        msg = self.twist()
        self.cmd_vel_publisher.publish(msg)
        self.get_logger().info(f'Stopping: {msg}')
        super().destroy_node()


def main(args=None):

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    node = RobotController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
