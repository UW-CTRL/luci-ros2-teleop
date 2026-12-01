import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from luci_messages.msg import LuciJoystick
from luci_basic_teleop.controller_scale import cmd_value, controller_full_scale
from luci_basic_teleop.wait_for_key import read_single_keypress
import sys
from std_msgs.msg import String
from std_srvs.srv import Empty
from sensor_msgs.msg import Joy
import signal, time


UP_KEY_STRING = r"'\x1b', '[', 'A'"
DOWN_KEY_STRING = r"'\x1b', '[', 'B'"
LEFT_KEY_STRING = r"'\x1b', '[', 'D'"
RIGHT_KEY_STRING = r"'\x1b', '[', 'C'"
CTRL_c_KEY_STRING = r"('\x03',)"
q_KEY_STRING = r"('q',)"

# NOTE:
# Joystick Zones and Input Sources 
# should match with what is
# defined in the gRPC proto file:

# enum JoystickZone {
#     Front = 0;
#     FrontLeft = 1;
#     FrontRight = 2;
#     Left = 3;
#     Right = 4;
#     BackLeft = 5;
#     BackRight = 6;
#     Back = 7;
#     Origin = 8;
# }

# enum InputSource {
#     RampAssist = 0;
#     Remote = 1;
#     WDI = 2;
#     ChairVirtual = 3;
#     ChairPhysical = 4;
# }

JS_FRONT = 0
JS_RIGHT = 4
JS_LEFT = 3
JS_BACK = 7
JS_ORIGIN = 8

REMOTE = 1


def key_direction(keys):
    """'F', 'B', 'L' or 'R' for an arrow key or W/A/S/D (either case), None for any other key."""
    data = str(keys)
    # A letter only counts on its own: arrow keys arrive as an escape sequence ending in A to D
    plain = keys[-1].lower() if keys and '\x1b' not in keys else ''
    if UP_KEY_STRING in data or plain == 'w':
        return 'F'
    if DOWN_KEY_STRING in data or plain == 's':
        return 'B'
    if LEFT_KEY_STRING in data or plain == 'a':
        return 'L'
    if RIGHT_KEY_STRING in data or plain == 'd':
        return 'R'
    return None


def key_timer_handler(signum, frame):
    # raise timeout error for input key timer.
    raise TimeoutError()


class KeyboardPublisher(Node):

    def __init__(self):
        super().__init__('keyboard_control_node')

        self.declare_parameter('use_cmd_vel', False)
        # What a held key asks for, in joystick percent (0 to 100). LUCI drives the chair with
        # a joystick position, not a speed: what speed a percentage gives depends on the
        # chair and its speed setting, and differs forward, backward and turning.
        self.declare_parameter('forward_pct', 100.0)
        self.declare_parameter('reverse_pct', 100.0)
        self.declare_parameter('turn_pct', 100.0)
        # True where a positive angular.z on /cmd_vel turns the chair right (use_cmd_vel only)
        self.declare_parameter('invert_turn', False)
        # The node that turns /cmd_vel into joystick percent (use_cmd_vel only)
        self.declare_parameter('controller_node', 'luci_central_controller_node')

        self.use_cmd_vel = self.as_bool(self.get_parameter('use_cmd_vel').value)
        self.forward_pct = self.percent('forward_pct')
        self.reverse_pct = self.percent('reverse_pct')
        self.turn_pct = self.percent('turn_pct')
        self.invert_turn = self.as_bool(self.get_parameter('invert_turn').value)

        self.publisher_ = self.create_publisher(LuciJoystick, 'luci/remote_joystick', 10)
        self.cmd_vel_publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        self.joy_publisher_ = self.create_publisher(Joy, '/joy', 10)
        self.set_auto_input_client = self.create_client(Empty, '/luci/set_auto_remote_input')
        self.rm_auto_input_client = self.create_client(Empty, '/luci/remove_auto_remote_input')
        if self.use_cmd_vel:
            # Everything goes through the controller, which sends the chair its own input
            # source: this node sends the chair nothing directly and adds no input source.
            # /cmd_vel is in m/s and rad/s, so ask the controller what it takes to be 100 %
            self.full_linear, self.full_angular = self.controller_full_scale()
        else:
            while not self.set_auto_input_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info('Waiting for /luci/set_auto_remote_input service...')
            self.set_auto_service() #enable auto remote input
        timer_period = 0.05  # Rate at which to send joystick commands in seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info('Keys ask for joystick {:.0f} % forward, {:.0f} % backward, {:.0f} % turning'.format(self.forward_pct, self.reverse_pct, self.turn_pct))
        if self.use_cmd_vel:
            self.get_logger().info('Keyboard control node started. Publishing to /cmd_vel and entering AUTONAV mode.')
        else:
            self.get_logger().info('Keyboard control node started. Publishing to /luci/remote_joystick and entering TELEOP mode.')

    def as_bool(self, value):
        if isinstance(value, str):
            return value.lower() in ('true', '1', 'yes')
        return bool(value)

    def percent(self, name):
        value = float(self.get_parameter(name).value)
        if not 0.0 <= value <= 100.0:
            raise ValueError('{} must be from 0 to 100, got {}'.format(name, value))
        return value

    def controller_full_scale(self):
        return controller_full_scale(self, self.get_parameter('controller_node').value)

    def cmd_value(self, pct, full):
        return cmd_value(pct, full)

    def set_auto_service(self):
        # Call this to enable auto remote input (remote joystick control)
        req = Empty.Request()
        future = self.set_auto_input_client.call_async(req)
        future.add_done_callback(self.handle_response)

    def rm_auto_service(self):
        # Call this to disable auto remote input (remote joystick control)
        req = Empty.Request()
        future = self.rm_auto_input_client.call_async(req)
        future.add_done_callback(self.handle_response)

    def handle_response(self, future):
        # Handler for service calls
        try:
            future.result()  # Empty service has no response fields
            self.get_logger().info('Service call succeeded!')
        except Exception as e:
            self.get_logger().error(f'Service call failed: {e}')

    def publish_motion(self, msg, dir_char):
        if self.use_cmd_vel:
            twist_msg = Twist()
            twist_msg.linear.x = self.cmd_value(msg.forward_back, self.full_linear)
            # left_right is negative for left; angular.z is positive for left unless inverted
            turn = msg.left_right if self.invert_turn else -msg.left_right
            twist_msg.angular.z = self.cmd_value(turn, self.full_angular)
            self.cmd_vel_publisher_.publish(twist_msg)
            if dir_char != ' ':
                self.request_autonav(True)
            self.get_logger().info('dir: {} js_zone:{}| Publishing to /cmd_vel: linear.x={} angular.z={}'.format(dir_char, msg.joystick_zone, twist_msg.linear.x, twist_msg.angular.z))
        else:
            self.publisher_.publish(msg)
            self.get_logger().info('dir: {} js_zone:{}| Publishing to /luci/remote_joystick: forward_back={} left_right={}'.format(dir_char, msg.joystick_zone, msg.forward_back, msg.left_right))

    def request_autonav(self, enable):
        joy = Joy()
        joy.header.stamp = self.get_clock().now().to_msg()
        joy.axes = [0.0] * 8
        joy.buttons = [0] * 12
        if enable:
            joy.buttons[2] = 1
        else:
            joy.buttons[1] = 1
        self.joy_publisher_.publish(joy)
    
    def timer_callback(self):
        msg = LuciJoystick()
        msg.input_source = REMOTE

        # Set a timer that times out if no keys are pressed
        signal.signal(signal.SIGALRM, key_timer_handler)
        signal.setitimer(signal.ITIMER_REAL, 0.5)

        try:
            # Wait for a key to be pressed
            keys = read_single_keypress()
            keyboard_data = str(keys)

        except TimeoutError:
            # If no key is pressed send zeros to the joystick
            msg = LuciJoystick()
            dir_char = ' '
            msg.forward_back = 0
            msg.left_right = 0
            msg.joystick_zone = JS_ORIGIN
            if self.use_cmd_vel:
                self.publish_motion(msg, dir_char)
                return
            self.publisher_.publish(msg)
            self.get_logger().info('dir: {} js_zone:{}| Publishing: {} {}'.format(dir_char, msg.joystick_zone, msg.forward_back, msg.left_right))
            return

        finally:
            # Disable the timer when the program terminates
            signal.setitimer(signal.ITIMER_REAL, 0)

        print(keyboard_data)
        direction = key_direction(keys)

        # Keyboard input is converted to joytick commands
        # q or ctrl+c to stop keyboard and sends zeros to chair
        if keyboard_data == q_KEY_STRING or keyboard_data == CTRL_c_KEY_STRING:
            msg.forward_back = 0
            msg.left_right = 0
            msg.joystick_zone = JS_ORIGIN
            if self.use_cmd_vel:
                self.cmd_vel_publisher_.publish(Twist())
                self.request_autonav(False)
            else:
                self.publisher_.publish(msg)
                self.rm_auto_service()
            print("\n keyboard control ended")
            sys.exit(0)

        # UP or W -> Forward
        elif direction == 'F':
            msg.forward_back = int(round(self.forward_pct))
            msg.left_right = 0
            dir_char = 'F'
            msg.joystick_zone = JS_FRONT

        # DOWN or S -> Backwards
        elif direction == 'B':
            msg.forward_back = -int(round(self.reverse_pct))
            msg.left_right = 0
            dir_char = 'B'
            msg.joystick_zone = JS_BACK

        # LEFT or A -> Left turn
        elif direction == 'L':
            msg.forward_back = 0
            # negative number goes left
            msg.left_right = -int(round(self.turn_pct))
            dir_char = 'L'
            msg.joystick_zone = JS_LEFT

        # RIGHT or D -> Right turn
        elif direction == 'R':
            msg.forward_back = 0
            msg.left_right = int(round(self.turn_pct))
            dir_char = 'R'
            msg.joystick_zone = JS_RIGHT

        # All other inputs will stop the motors
        else:
            dir_char = '?'
            msg.forward_back = 0
            msg.left_right = 0
            msg.joystick_zone = JS_ORIGIN

        # Publish joystick commands
        self.publish_motion(msg, dir_char)

def main(args=None):
    rclpy.init(args=args)

    keyboard_publisher = KeyboardPublisher()
    rclpy.spin(keyboard_publisher)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    if keyboard_publisher.use_cmd_vel:
        keyboard_publisher.request_autonav(False)
    else:
        keyboard_publisher.rm_auto_service()
    keyboard_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()