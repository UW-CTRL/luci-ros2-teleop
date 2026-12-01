"""Drives the chair from a gamepad's left stick through /cmd_vel (AUTONAV).

Left stick up/down is forward/backward, left/right turns. A arms: LUCI is asked for
AUTONAV and the stick is sent. B disarms: a stop is sent and LUCI is asked for IDLE.
While armed, /cmd_vel is published as soon as the stick changes and otherwise at a steady
rate, zeros included, so letting go of the stick stops the chair at once; if the gamepad
goes quiet, zeros are sent as well.

Full stick is forward_pct / reverse_pct / turn_pct percent of the chair's joystick (see
controller_scale.py for how that becomes /cmd_vel).
"""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from luci_basic_teleop.controller_scale import cmd_value, controller_full_scale

A_BUTTON = 0
B_BUTTON = 1
LEFT_STICK_LEFT_RIGHT = 0  # +1 is left
LEFT_STICK_UP_DOWN = 1  # +1 is up

# joy_node repeats its last message at its autorepeat_rate; nothing for this long means
# the gamepad is gone
JOY_TIMEOUT_S = 0.3

# A stick on the move sends hundreds of messages a second: changes are passed on at once,
# but no closer together than this (the steady loop sends whatever was held back)
MIN_CHANGE_SPACING_S = 0.005


def stick(value, deadzone):
    """A stick axis with the dead zone taken out: 0 inside it, growing to +-1 at full."""
    if abs(value) <= deadzone:
        return 0.0
    return (abs(value) - deadzone) / (1.0 - deadzone) * (1.0 if value > 0 else -1.0)


def stick_to_percent(axes, forward_pct, reverse_pct, turn_pct, deadzone):
    """(forward_back, left_right) in whole joystick percent; left_right negative is left."""
    up = stick(axes[LEFT_STICK_UP_DOWN] if len(axes) > LEFT_STICK_UP_DOWN else 0.0, deadzone)
    left = stick(
        axes[LEFT_STICK_LEFT_RIGHT] if len(axes) > LEFT_STICK_LEFT_RIGHT else 0.0, deadzone
    )
    forward_back = up * (forward_pct if up > 0 else reverse_pct)
    return int(round(forward_back)), int(round(-left * turn_pct))


class XboxCmdVel(Node):
    def __init__(self):
        super().__init__('xbox_cmd_vel_node')

        self.declare_parameter('forward_pct', 100.0)
        self.declare_parameter('reverse_pct', 100.0)
        self.declare_parameter('turn_pct', 100.0)
        # True where a positive angular.z on /cmd_vel turns the chair right
        self.declare_parameter('invert_turn', False)
        self.declare_parameter('deadzone', 0.1)
        self.declare_parameter('rate', 30.0)
        self.declare_parameter('controller_node', 'luci_central_controller_node')

        self.forward_pct = self.percent('forward_pct')
        self.reverse_pct = self.percent('reverse_pct')
        self.turn_pct = self.percent('turn_pct')
        self.invert_turn = bool(self.get_parameter('invert_turn').value)
        self.deadzone = float(self.get_parameter('deadzone').value)
        if not 0.0 <= self.deadzone < 1.0:
            raise ValueError('deadzone must be from 0 to below 1')

        self.full_linear, self.full_angular = controller_full_scale(
            self, self.get_parameter('controller_node').value
        )

        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.autonav_pub = self.create_publisher(Bool, '/luci/autonav_request', 10)
        self.joy_sub = self.create_subscription(Joy, 'joy', self.joy_callback, 10)
        self.state_sub = self.create_subscription(
            String, '/luci/state_machine', self.state_callback, 10
        )

        self.armed = False
        self.luci_state = None
        self.axes = []
        self.buttons = []
        self.joy_stamp = None
        self.sent = None
        self.change_stamp = None  # when a change was last passed on outside the loop
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.tick)
        self.get_logger().info(
            'Full stick asks for joystick {:.0f} % forward, {:.0f} % backward, {:.0f} % turning. '
            'A arms (AUTONAV), B stops and disarms (IDLE)'.format(
                self.forward_pct, self.reverse_pct, self.turn_pct
            )
        )

    def percent(self, name):
        value = float(self.get_parameter(name).value)
        if not 0.0 <= value <= 100.0:
            raise ValueError('{} must be from 0 to 100, got {}'.format(name, value))
        return value

    def state_callback(self, msg: String):
        if self.armed and self.luci_state == 'AUTONAV' and msg.data != 'AUTONAV':
            self.armed = False
            self.get_logger().warn(
                'LUCI left AUTONAV ({}): disarmed, A arms again'.format(msg.data)
            )
        self.luci_state = msg.data

    def joy_callback(self, msg: Joy):
        pressed = [
            bool(b) and not (i < len(self.buttons) and self.buttons[i])
            for i, b in enumerate(msg.buttons)
        ]
        self.axes, self.buttons = list(msg.axes), list(msg.buttons)
        self.joy_stamp = self.get_clock().now()
        # B first: it is the stop button, whatever else is held down
        if len(pressed) > B_BUTTON and pressed[B_BUTTON]:
            if self.armed:
                self.get_logger().info('B: stopped and disarmed')
            self.armed = False
            self.cmd_vel_pub.publish(Twist())
        elif len(pressed) > A_BUTTON and pressed[A_BUTTON] and not self.armed:
            self.armed = True
            self.luci_state = None  # wait to see AUTONAV before taking its loss as a disarm
            self.get_logger().info('A: armed, the left stick drives')
        elif self.armed:
            # The stick moved: do not wait for the loop
            twist, percent = self.command()
            spaced = (
                self.change_stamp is None
                or (self.joy_stamp - self.change_stamp).nanoseconds / 1e9 >= MIN_CHANGE_SPACING_S
            )
            if percent != self.sent and spaced:
                self.change_stamp = self.joy_stamp
                self.publish(twist, percent)

    def joy_is_stale(self):
        if self.joy_stamp is None:
            return True
        return (self.get_clock().now() - self.joy_stamp).nanoseconds / 1e9 > JOY_TIMEOUT_S

    def command(self):
        """The Twist for the stick as it is now; a stop if the gamepad has gone quiet."""
        twist = Twist()
        if self.joy_is_stale():
            self.get_logger().warn(
                'Nothing from the gamepad for {} s: sending stop'.format(JOY_TIMEOUT_S),
                throttle_duration_sec=5.0,
            )
            return twist, (0, 0)
        forward_back, left_right = stick_to_percent(
            self.axes, self.forward_pct, self.reverse_pct, self.turn_pct, self.deadzone
        )
        twist.linear.x = cmd_value(forward_back, self.full_linear)
        # left_right is negative for left; angular.z is positive for left unless inverted
        turn = left_right if self.invert_turn else -left_right
        twist.angular.z = cmd_value(turn, self.full_angular)
        return twist, (forward_back, left_right)

    def tick(self):
        if not self.armed:
            # Let go of AUTONAV if it is still ours to let go of
            if self.luci_state == 'AUTONAV' and self.sent is not None:
                self.autonav_pub.publish(Bool(data=False))
                self.cmd_vel_pub.publish(Twist())
            elif self.luci_state == 'IDLE':
                self.sent = None
            return
        if self.luci_state != 'AUTONAV':
            self.autonav_pub.publish(Bool(data=True))
        self.publish(*self.command())

    def publish(self, twist, percent):
        self.cmd_vel_pub.publish(twist)
        if percent != self.sent:
            self.get_logger().info(
                'forward_back {:+d} %, left_right {:+d} %'.format(*percent),
                throttle_duration_sec=0.5,
            )
        self.sent = percent

    def stop(self):
        self.armed = False
        self.cmd_vel_pub.publish(Twist())
        self.autonav_pub.publish(Bool(data=False))


def main(args=None):
    rclpy.init(args=args)
    node = XboxCmdVel()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
