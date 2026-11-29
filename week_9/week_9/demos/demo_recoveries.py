"""
Recoveries demo: drive to a pretend dead end, back up and turn around, then return.

  ros2 launch week_9 demos.launch.py demo:=recoveries

Shows Nav2's backup and spin behaviors, called directly from the navigator, as a robot might use
them to get out of a dead end.

Ported from nav2_simple_commander's demo_recoveries.py (Apache 2.0, Samsung Research America),
with the dead end moved into the depot, as the original's is for another world (see common.py).
"""

import math

from nav2_simple_commander.robot_navigator import TaskResult
from rclpy.duration import Duration

from week_9.demos.common import initial_pose, pose, run, wait

# The pretend dead end, in the depot's map: the entrance to the aisle between its shelving rows
DEAD_END_X = 14.0
DEAD_END_Y = 4.3


def demo(navigator):
    task = navigator.goToPose(pose(navigator, DEAD_END_X, DEAD_END_Y))
    wait(navigator, task, lambda feedback: print(
        'Estimated time of arrival to destination is: '
        f'{Duration.from_msg(feedback.estimated_time_remaining).nanoseconds / 1e9:.0f} seconds'))

    # Robot hit a dead end, back it up
    print("Robot hit a dead end (let's pretend), backing up...")
    task = navigator.backup(backup_dist=0.5, backup_speed=0.1)
    wait(navigator, task, lambda feedback: print(
        f'Distance traveled: {feedback.distance_traveled:.2f} m'))

    # Turn it around
    print('Spinning robot around...')
    task = navigator.spin(spin_dist=math.pi)
    result = wait(navigator, task, lambda feedback: print(
        f'Spin angle traveled: {math.degrees(feedback.angular_distance_traveled):.0f} degrees'))

    if result == TaskResult.SUCCEEDED:
        print('Dead end confirmed! Returning to start...')
    elif result == TaskResult.CANCELED:
        print('Recovery was canceled. Returning to start...')
    else:
        error_code, error_msg = navigator.getTaskError()
        print(f'Recovering from dead end failed!: {error_code}: {error_msg}')
        print('Returning to start...')

    task = navigator.goToPose(initial_pose(navigator))
    return 0 if wait(navigator, task) == TaskResult.SUCCEEDED else 1


def main():
    run(demo)


if __name__ == '__main__':
    main()
