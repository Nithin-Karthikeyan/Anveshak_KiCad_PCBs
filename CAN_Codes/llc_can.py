"""
Simple drive controller for the 6-wheel skid-steer rover.

Manual:     /joy  -> six PWM values on /drive_pwm
Autonomous: /motion (Twist, m/s and rad/s) -> six PWM values on /drive_pwm

No feedback, no PID, no calibration files. Edit the constants below.
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Int32MultiArray


# =============================================================================
#  EDIT THESE
# =============================================================================

# Motor direction for each wheel, order [FR, FL, MR, ML, RR, RL].
# If a wheel spins the wrong way, flip its 1 to -1 (or -1 to 1).
INIT_DIR = [-1,-1,1, 1, 1, 1]

# Joystick mapping
FB_AXIS = 1          # forward / back
LR_AXIS = 2          # left / right
AUTO_BTN = 0         # toggle manual <-> autonomous
DIR_BTN = 100          # flip which end of the rover is "front"
MODE_DOWN_BTN = 6    # slower
MODE_UP_BTN = 7      # faster

SPEED_MODES = [0.15, 0.30, 0.45, 0.60, 0.80, 1.00]   # fraction of MAX_PWM
START_MODE = 0
MAX_PWM = 255
DEADZONE = 0.08

# Autonomous only: converts /motion (m/s, rad/s) to PWM
V_MAX = 0.60         # m/s at full PWM
TRACK_WIDTH = 1.43   # effective track width, m (1.10 * scrub 1.3)

# Safety: stop if commands go quiet for this long (s)
JOY_TIMEOUT = 0.7
MOTION_TIMEOUT = 0.5

RATE_HZ = 20.0

# =============================================================================


class Drive(Node):
    def __init__(self):
        super().__init__('LLC')

        self.auto = False
        self.reversed = False
        self.mode = START_MODE

        self.fb = 0.0
        self.lr = 0.0
        self.auto_v = 0.0
        self.auto_w = 0.0

        self.prev_buttons = []
        self.joy_stamp = 0.0
        self.motion_stamp = 0.0

        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.create_subscription(Joy, '/joy', self.joy_cb, best_effort)
        self.create_subscription(Twist, '/motion', self.motion_cb, reliable)
        self.pwm_pub = self.create_publisher(Int32MultiArray, '/drive_pwm', reliable)
        self.state_pub = self.create_publisher(Bool, '/state', reliable)

        self.create_timer(1.0 / RATE_HZ, self.loop)
        self.get_logger().info('Simple LLC up')

    # ---- inputs -------------------------------------------------------------
    def joy_cb(self, joy):
        self.joy_stamp = time.time()

        def pressed(b):
            # True only on the press itself, not while held
            now = joy.buttons[b] if b < len(joy.buttons) else 0
            before = self.prev_buttons[b] if b < len(self.prev_buttons) else 0
            return now and not before

        if pressed(AUTO_BTN):
            self.auto = not self.auto
            self.auto_v = self.auto_w = 0.0
            self.get_logger().info('AUTONOMOUS' if self.auto else 'MANUAL')
        if pressed(DIR_BTN):
            self.reversed = not self.reversed
            self.get_logger().info('direction REVERSED' if self.reversed else 'direction NORMAL')
        if pressed(MODE_UP_BTN):
            self.mode = min(self.mode + 1, len(SPEED_MODES) - 1)
            self.get_logger().info(f'speed mode {self.mode}')
        if pressed(MODE_DOWN_BTN):
            self.mode = max(self.mode - 1, 0)
            self.get_logger().info(f'speed mode {self.mode}')
        self.prev_buttons = list(joy.buttons)

        def axis(i):
            x = joy.axes[i] if i < len(joy.axes) else 0.0
            return 0.0 if abs(x) < DEADZONE else x

        self.fb = axis(FB_AXIS)
        self.lr = axis(LR_AXIS)

    def motion_cb(self, msg):
        self.motion_stamp = time.time()
        if self.auto:
            self.auto_v = msg.linear.x
            self.auto_w = msg.angular.z

    # ---- main loop ----------------------------------------------------------
    def loop(self):
        now = time.time()
        self.state_pub.publish(Bool(data=self.auto))

        if now - self.joy_stamp > JOY_TIMEOUT:
            self.publish(0.0, 0.0)
            self.get_logger().warn('no /joy -- motors stopped', throttle_duration_sec=1.0)
            return

        if self.auto:
            if now - self.motion_stamp > MOTION_TIMEOUT:
                self.publish(0.0, 0.0)
                self.get_logger().warn('no /motion -- motors stopped', throttle_duration_sec=1.0)
                return
            fwd = self.auto_v / V_MAX
            turn = self.auto_w * (TRACK_WIDTH / 2.0) / V_MAX
            scale = 1.0
        else:
            fwd = -self.fb if self.reversed else self.fb
            turn = self.lr
            scale = SPEED_MODES[self.mode]

        right = fwd + 0.7*turn
        left = fwd - 0.7*turn

        # If either side is over 1, scale both down so the turn shape is kept
        peak = max(abs(right), abs(left), 1.0)
        self.publish(scale * right / peak, scale * left / peak)

    def publish(self, right, left):
        """right/left in [-1, 1]. Even wheel indices are RIGHT, odd are LEFT."""
        out = []
        for i in range(6):
            side = right if i >= 3 else left
            out.append(int(round(side * MAX_PWM)) * INIT_DIR[i])
        self.pwm_pub.publish(Int32MultiArray(data=out))


def main(args=None):
    rclpy.init(args=args)
    node = Drive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pwm_pub.publish(Int32MultiArray(data=[0] * 6))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
