import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from mentorpi_msgs.msg import Gimbal

DEADZONE = 0.1


def apply_deadzone(value, deadzone=DEADZONE):
    if abs(value) < deadzone:
        return 0.0
    return value


class MentorPiTeleop(Node):
    def __init__(self):
        super().__init__('mentorpi_teleop')

        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.gimbal_pub = self.create_publisher(Gimbal, '/gimbal/cmd', 10)

        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 1.5)

        # Default mapping verified 2026-12-16 on Xbox 360 / X-Input wireless pad
        # (045e:028e Microsoft X-Box 360 pad, 8 axes / 11 buttons):
        #   axes[0]=LX (+left), axes[1]=LY (+up), axes[2]=LT,
        #   axes[3]=RX (+left), axes[4]=RY (+up), axes[5]=RT,
        #   buttons[4]=LB, buttons[5]=RB.
        # (For legacy Beitong BTP-KP20D D-Input: axis_rx=2, axis_ry=3, rb_button=7.)
        self.declare_parameter('axis_lx', 0)
        self.declare_parameter('axis_ly', 1)
        self.declare_parameter('axis_rx', 3)
        self.declare_parameter('axis_ry', 4)
        self.declare_parameter('rb_button', 5)
        # Verified 2026-12-16 after PWM 1/2 swap:
        #   yaw > 90 deg = pan LEFT  (RX left is +1.0 -> +80 deg)
        #   pitch < 90 deg = tilt UP (RY up   is +1.0 -> -45 deg)
        self.declare_parameter('gimbal_yaw_range_deg', 80.0)
        self.declare_parameter('gimbal_pitch_range_deg', 45.0)
        self.declare_parameter('gimbal_yaw_stick_sign', 1.0)
        self.declare_parameter('gimbal_pitch_stick_sign', -1.0)

        # 边沿触发发布: 摇杆居中时不能持续刷零 cmd_vel, 否则 20Hz 零流会和
        # motion_node / follow 的指令争用 /cmd_vel。归零后补发几帧零确保停车,
        # 然后静默。
        self._zero_repeat = 0
        self._rb_prev = False
        self._gimbal_repeat = 0

        self.get_logger().info(
            "Teleop node started (mecanum mode, Xbox360 X-Input default). "
            "Hold RB for gimbal control.")

    def joy_callback(self, msg):
        ax_lx = int(self.get_parameter('axis_lx').value)
        ax_ly = int(self.get_parameter('axis_ly').value)
        ax_rx = int(self.get_parameter('axis_rx').value)
        ax_ry = int(self.get_parameter('axis_ry').value)
        rb_idx = int(self.get_parameter('rb_button').value)

        if len(msg.axes) <= max(ax_lx, ax_ly, ax_rx, ax_ry):
            return

        max_l = float(self.get_parameter('max_linear_vel').value)
        max_a = float(self.get_parameter('max_angular_vel').value)
        yaw_range = float(self.get_parameter('gimbal_yaw_range_deg').value)
        pitch_range = float(self.get_parameter('gimbal_pitch_range_deg').value)
        yaw_sign = float(self.get_parameter('gimbal_yaw_stick_sign').value)
        pitch_sign = float(self.get_parameter('gimbal_pitch_stick_sign').value)

        rb_held = len(msg.buttons) > rb_idx and bool(msg.buttons[rb_idx])

        twist = Twist()
        gimbal = Gimbal()

        twist.linear.x = apply_deadzone(msg.axes[ax_ly]) * max_l
        twist.linear.y = apply_deadzone(msg.axes[ax_lx]) * max_l

        if rb_held:
            # RB 按住: 右摇杆控制云台, 底盘不旋转
            twist.angular.z = 0.0
            gimbal.yaw = 90.0 + yaw_sign * apply_deadzone(msg.axes[ax_rx]) * yaw_range
            gimbal.pitch = 90.0 + pitch_sign * apply_deadzone(msg.axes[ax_ry]) * pitch_range
        else:
            # 松开: 右摇杆X控制旋转, 云台回中
            twist.angular.z = apply_deadzone(msg.axes[ax_rx]) * max_a
            gimbal.pitch = 90.0
            gimbal.yaw = 90.0

        # cmd_vel: 活动时发布; 刚归零时补 5 帧零 (~200ms) 确保停车, 之后静默,
        # 把 /cmd_vel 让给 motion_node / mentorpi_follow。动摇杆随时可打断。
        moving = (twist.linear.x != 0.0 or twist.linear.y != 0.0
                  or twist.angular.z != 0.0)
        if moving:
            self._zero_repeat = 5
            self.cmd_vel_pub.publish(twist)
        elif self._zero_repeat > 0:
            self._zero_repeat -= 1
            self.cmd_vel_pub.publish(twist)

        # gimbal: RB 按住时持续发布; 松开瞬间补 5 帧回中, 之后静默。
        if rb_held:
            self._gimbal_repeat = 5
            self.gimbal_pub.publish(gimbal)
        elif self._rb_prev or self._gimbal_repeat > 0:
            if self._gimbal_repeat > 0:
                self._gimbal_repeat -= 1
            self.gimbal_pub.publish(gimbal)
        self._rb_prev = rb_held


def main(args=None):
    rclpy.init(args=args)
    node = MentorPiTeleop()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
