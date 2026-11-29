"""
What Nav2's demos share: starting the navigator, making poses, waiting for tasks, and stopping.

Each demo is a plain script, as in nav2_simple_commander: it calls the navigator, and waits for
each task with wait(), rather than from a node's timers. That is fine here, as nothing else spins.

Ctrl+C cancels the navigator's task, so that the robot stops, rather than carrying on without the
demo. While there is a task, it only asks the demo to stop, for wait() to act on between the
navigator's calls: a KeyboardInterrupt in the middle of one can leave it half done, or come out
as another exception.
"""

import math
import signal
import sys

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
import rclpy
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions

# Where the robot starts in the depot's map, nav2_bringup's maps/depot.yaml:
# tb4_simulation_launch.py spawns it at (-8.0, 0.0) in the world, which is here in the map, whose
# origin is its corner. (nav2_simple_commander's demos use (0.0, 0.0), which is outside this map.)
INITIAL_X = 7.1
INITIAL_Y = 7.675
INITIAL_YAW = 0.0


class Stopped(Exception):
    """Raised by wait() when Ctrl+C has asked the demo to stop, once it has cancelled the task."""


class _Interrupt:
    """Ctrl+C: always remembered; a KeyboardInterrupt only while there is no task to cancel."""

    requested = False
    waiting = False

    @classmethod
    def handler(cls, signum, frame):
        cls.requested = True
        if not cls.waiting:
            raise KeyboardInterrupt


def pose(navigator, x, y, yaw=0.0):
    """Return a pose in the map at (x, y), heading yaw radians, stamped now."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


def initial_pose(navigator):
    """Return the robot's start pose in the map, stamped now."""
    return pose(navigator, INITIAL_X, INITIAL_Y, INITIAL_YAW)


def wait(navigator, task, report=None, every=5):
    """
    Wait for the navigator's task to complete, and return its result.

    While waiting, call report(feedback) with every every-th feedback, if given. On Ctrl+C, cancel
    the task and raise Stopped.
    """
    _Interrupt.waiting = True
    try:
        i = 0
        while not navigator.isTaskComplete(task=task):
            if _Interrupt.requested:
                navigator.cancelTask()
                raise Stopped
            i += 1
            feedback = navigator.getFeedback(task=task)
            if report and feedback and i % every == 0:
                report(feedback)
        return navigator.getResult()
    finally:
        _Interrupt.waiting = False


def run(demo):
    """
    Run demo(navigator), once Nav2 is active, and exit with the code it returns.

    The navigator is on the simulation's clock, as Nav2 is.
    """
    # Our own Ctrl+C handler, rather than rclpy's, which would shut ROS down at once, before the
    # navigator can cancel its task
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _Interrupt.handler)
    navigator = None
    code = 0

    try:
        navigator = BasicNavigator()
        navigator.set_parameters([Parameter('use_sim_time', value=True)])

        navigator.setInitialPose(initial_pose(navigator))
        navigator.waitUntilNav2Active()

        code = demo(navigator)
    except (KeyboardInterrupt, Stopped):
        pass
    except Exception:
        # A KeyboardInterrupt in the middle of rclpy's own code can come out as another exception
        if not _Interrupt.requested:
            raise
    finally:
        if navigator is not None:
            navigator.destroy_node()
        rclpy.try_shutdown()

    sys.exit(code)
