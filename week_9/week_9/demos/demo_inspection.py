"""
Inspection demo: visit the depot's shelves in turn, to inspect their stock, then return.

  ros2 launch week_9 demos.launch.py demo:=inspection

A robot with cameras or RFID readers might check stock levels at each shelf: this one follows the
inspection points with the Waypoint Follower, reporting which it is at, then goes back to where
it started.

Ported from nav2_simple_commander's demo_inspection.py (Apache 2.0, Samsung Research America),
with the route moved to the depot's shelving, as the original's is for another world (see
common.py).
"""

import math

from nav2_simple_commander.robot_navigator import TaskResult

from week_9.demos.common import initial_pose, pose, run, wait

# The inspection route, in the depot's map: (x, y, yaw). A real application might read it from a
# file, or record it by driving it once.
# Here: in front of each of the bottom row's five shelving units, then behind each of the top
# row's.
INSPECTION_ROUTE = [
    [15.4, 1.2, math.pi / 2],
    [18.3, 1.2, math.pi / 2],
    [21.1, 1.2, math.pi / 2],
    [23.7, 1.2, math.pi / 2],
    [26.5, 1.2, math.pi / 2],
    [26.5, 7.0, -math.pi / 2],
    [23.7, 7.0, -math.pi / 2],
    [21.1, 7.0, -math.pi / 2],
    [18.3, 7.0, -math.pi / 2],
    [15.4, 7.0, -math.pi / 2],
]


def demo(navigator):
    inspection_points = [pose(navigator, *point) for point in INSPECTION_ROUTE]
    task = navigator.followWaypoints(inspection_points)

    # Do something on the way (e.g. analyse the stock, or upload it): here, print the waypoint
    # the robot is going to
    def report(feedback):
        print(f'Executing current waypoint: {feedback.current_waypoint + 1}/'
              f'{len(inspection_points)}')

    result = wait(navigator, task, report)
    if result == TaskResult.SUCCEEDED:
        print('Inspection of shelves complete! Returning to start...')
    elif result == TaskResult.CANCELED:
        print('Inspection of shelving was canceled. Returning to start...')
    else:
        error_code, error_msg = navigator.getTaskError()
        print(f'Inspection of shelving failed!: {error_code}: {error_msg}')
        print('Returning to start...')

    task = navigator.goToPose(initial_pose(navigator))
    return 0 if wait(navigator, task) == TaskResult.SUCCEEDED else 1


def main():
    run(demo)


if __name__ == '__main__':
    main()
