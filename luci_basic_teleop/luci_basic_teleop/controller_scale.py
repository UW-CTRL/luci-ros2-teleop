"""What /cmd_vel values the central controller turns into a given joystick percent.

/cmd_vel is in m/s and rad/s, but LUCI drives the chair with a joystick position, and the
controller converts with its own idea of what speed is 100 %. Teleop nodes that think in
joystick percent ask the controller for those two numbers instead of assuming them.
"""

import math

import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters


def controller_full_scale(node, controller_name):
    """The linear and angular speed the /cmd_vel controller takes to be 100 % joystick."""
    client = node.create_client(GetParameters, '/{}/get_parameters'.format(controller_name))
    while not client.wait_for_service(timeout_sec=1.0):
        node.get_logger().info('Waiting for {} ...'.format(controller_name))
    request = GetParameters.Request(names=['max_linear_speed', 'max_angular_speed'])
    # Ask again if no answer comes: over a network the first answer can be lost, when the
    # controller replies before it has found this node
    values = []
    for attempt in range(15):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        if future.result() is not None:
            values = future.result().values
            break
        client.remove_pending_request(future)
        node.get_logger().info(
            'No answer from {} yet, asking again ({})'.format(controller_name, attempt + 1)
        )
    if len(values) != 2 or any(
        v.type != ParameterType.PARAMETER_DOUBLE or v.double_value <= 0.0 for v in values
    ):
        raise RuntimeError(
            '{} did not give max_linear_speed and max_angular_speed'.format(controller_name)
        )
    node.get_logger().info(
        '{} takes {:.3f} m/s and {:.3f} rad/s to be 100 % joystick'.format(
            controller_name, values[0].double_value, values[1].double_value
        )
    )
    return values[0].double_value, values[1].double_value


def cmd_value(pct, full):
    """The /cmd_vel value the controller turns into this joystick percent."""
    # A hair above the percentage: the controller cuts it down to a whole percent
    return 0.0 if pct == 0 else (pct + math.copysign(0.01, pct)) / 100.0 * full
