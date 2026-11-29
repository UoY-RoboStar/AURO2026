"""
Security demo: patrol a route through the depot, back and forth, until stopped.

  ros2 launch week_9 demos.launch.py demo:=security

The robot follows the route with Navigate Through Poses, as a security robot with cameras might,
reporting its estimated time to finish it; at the end it reverses the route and starts again.

Ported from nav2_simple_commander's demo_security.py (Apache 2.0, Samsung Research America):
goThroughPoses now takes a nav_msgs/Goals, rather than a list of poses, and the route is around
the depot's walls, as the original's is for another world (see common.py).
"""

from nav2_simple_commander.robot_navigator import TaskResult
from nav_msgs.msg import Goals
from rclpy.duration import Duration

from week_9.demos.common import pose, run, wait

# The patrol route, in the depot's map: (x, y), around its walls
SECURITY_ROUTE = [
    [2.0, 2.0],
    [29.0, 1.5],
    [29.0, 13.8],
    [2.0, 13.8],
]
# Longer than the original's 180 s: the route around the depot takes about four minutes
ROUTE_TIMEOUT = Duration(seconds=600)


def demo(navigator):
    route = list(SECURITY_ROUTE)

    while True:
        goals = Goals()
        goals.header.frame_id = 'map'
        goals.header.stamp = navigator.get_clock().now().to_msg()
        goals.goals = [pose(navigator, x, y) for x, y in route]
        task = navigator.goThroughPoses(goals)

        # Do something during the route (e.g. look for anomalies in the camera's images): here,
        # print the estimated time to finish it
        def report(feedback):
            eta = Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9
            print(f'Estimated time to complete current route: {eta:.0f} seconds.')

            # The robot is clearly stuck
            if Duration.from_msg(feedback.navigation_time) > ROUTE_TIMEOUT:
                print(f'Navigation has exceeded timeout of '
                      f'{ROUTE_TIMEOUT.nanoseconds / 1e9:.0f}s, canceling request.')
                navigator.cancelTask()

        result = wait(navigator, task, report)
        if result == TaskResult.SUCCEEDED:
            print('Route complete! Restarting...')
        elif result == TaskResult.FAILED:
            error_code, error_msg = navigator.getTaskError()
            print(f'Security route failed!: {error_code}: {error_msg}')
            print('Restarting from the other end...')

        # At the end of the route: reverse it, to patrol it the other way
        route.reverse()


def main():
    run(demo)


if __name__ == '__main__':
    main()
