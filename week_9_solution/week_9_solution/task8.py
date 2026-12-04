"""
Task 8: change one of Nav2's parameters while it runs.

  ros2 launch week_9 launch.py
  ros2 run week_9_solution task8

Sets the local costmap's inflation radius to 5.0 m, through the costmap node's set_parameters
service: watch the inflated area around obstacles grow in RViz's local costmap. The same change
from the command line:

  ros2 param set /local_costmap/local_costmap inflation_layer.inflation_radius 5.0

Not every parameter can be changed while Nav2 runs; those that cannot are rejected, with a reason.
To change them, or to make a change that lasts, edit config/nav2_params.yaml instead.
"""

from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

SERVICE = '/local_costmap/local_costmap/set_parameters'
PARAMETER = 'inflation_layer.inflation_radius'
VALUE = 5.0


class Task8Node(Node):

    def __init__(self):
        super().__init__('task8_node')

        self.cli = self.create_client(SetParameters, SERVICE)
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f'Waiting for {SERVICE}...')

    def set_parameter(self):
        """Ask the local costmap to set PARAMETER to VALUE; return the future of its reply."""
        req = SetParameters.Request()
        req.parameters = [Parameter(PARAMETER, Parameter.Type.DOUBLE, VALUE).to_parameter_msg()]
        return self.cli.call_async(req)


def main(args=None):
    rclpy.init(args=args)

    node = None

    try:
        # In the try, as the node waits for the service in its constructor
        node = Task8Node()
        future = node.set_parameter()
        rclpy.spin_until_future_complete(node, future)
        result = future.result().results[0]
        if result.successful:
            node.get_logger().info(f'Set {PARAMETER} to {VALUE}')
        else:
            node.get_logger().error(f'Could not set {PARAMETER}: {result.reason}')
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
