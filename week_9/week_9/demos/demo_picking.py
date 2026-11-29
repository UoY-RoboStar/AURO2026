"""
Picking demo: fetch an item from a shelf in the depot, and take it to a freight bay.

  ros2 launch week_9 demos.launch.py demo:=picking

A person at the shelf would put the item on the robot, and another at the freight bay take it
off. The robot goes to each with Navigate To Pose, reporting its estimated time of arrival.

Ported from nav2_simple_commander's demo_picking.py (Apache 2.0, Samsung Research America), with
the shelves and freight bays moved to the depot's, as the original's are for another world (see
common.py).
"""

import math

from nav2_simple_commander.robot_navigator import TaskResult
from rclpy.duration import Duration

from week_9.demos.common import initial_pose, pose, run, wait

# Shelves to pick from, in the depot's map: (x, y, yaw), facing the shelving units. A and B are
# in front of the bottom row's, C and D behind the top row's.
SHELF_POSITIONS = {
    'shelf_A': [15.4, 1.2, math.pi / 2],
    'shelf_B': [18.3, 1.2, math.pi / 2],
    'shelf_C': [21.1, 7.0, -math.pi / 2],
    'shelf_D': [26.5, 7.0, -math.pi / 2],
}

# Where picked items are shipped from, by the depot's west wall: (x, y, yaw)
SHIPPING_DESTINATIONS = {
    'freight_bay_1': [1.2, 12.0, math.pi],
    'freight_bay_2': [1.2, 7.7, math.pi],
    'freight_bay_3': [1.2, 3.0, math.pi],
}

# The request: pick the item on shelf A, and take it to freight bay 3
REQUEST_ITEM_LOCATION = 'shelf_A'
REQUEST_DESTINATION = 'freight_bay_3'


def demo(navigator):
    print(f'Received request for item picking at {REQUEST_ITEM_LOCATION}.')
    task = navigator.goToPose(pose(navigator, *SHELF_POSITIONS[REQUEST_ITEM_LOCATION]))

    # Do something on the way (e.g. queue up future tasks): here, tell the worker at the shelf
    # when the robot will get there
    def report(feedback):
        eta = Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9
        print(f'Estimated time of arrival at {REQUEST_ITEM_LOCATION} for worker: '
              f'{eta:.0f} seconds.')

    result = wait(navigator, task, report)
    if result == TaskResult.SUCCEEDED:
        print(f'Got product from {REQUEST_ITEM_LOCATION}! Bringing product to shipping '
              f'destination ({REQUEST_DESTINATION})...')
        task = navigator.goToPose(pose(navigator, *SHIPPING_DESTINATIONS[REQUEST_DESTINATION]))
    elif result == TaskResult.CANCELED:
        print(f'Task at {REQUEST_ITEM_LOCATION} was canceled. Returning to staging point...')
        task = navigator.goToPose(initial_pose(navigator))
    else:
        error_code, error_msg = navigator.getTaskError()
        print(f'Task at {REQUEST_ITEM_LOCATION} failed!: {error_code}: {error_msg}')
        return 1

    if wait(navigator, task) == TaskResult.SUCCEEDED:
        print('Done!')
        return 0
    error_code, error_msg = navigator.getTaskError()
    print(f'Could not get there!: {error_code}: {error_msg}')
    return 1


def main():
    run(demo)


if __name__ == '__main__':
    main()
