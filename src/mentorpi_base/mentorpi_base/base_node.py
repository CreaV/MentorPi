import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, BatteryState, LaserScan, JointState
from std_msgs.msg import String
from mentorpi_msgs.msg import Gimbal, MotorStatus, Buzzer
from rclpy.qos import (qos_profile_sensor_data, QoSProfile,
                       ReliabilityPolicy, DurabilityPolicy)
from tf2_ros import TransformBroadcaster
import serial
import struct
import math
import threading
import time


def yaw_to_quaternion(yaw):
    q = Quaternion()
    q.w = math.cos(yaw / 2.0)
    q.z = math.sin(yaw / 2.0)
    q.x = 0.0
    q.y = 0.0
    return q

# 官方 CRC8 查表法
crc8_table = [
    0, 94, 188, 226, 97, 63, 221, 131, 194, 156, 126, 32, 163, 253, 31, 65,
    157, 195, 33, 127, 252, 162, 64, 30, 95, 1, 227, 189, 62, 96, 130, 220,
    35, 125, 159, 193, 66, 28, 254, 160, 225, 191, 93, 3, 128, 222, 60, 98,
    190, 224, 2, 92, 223, 129, 99, 61, 124, 34, 192, 158, 29, 67, 161, 255,
    70, 24, 250, 164, 39, 121, 155, 197, 132, 218, 56, 102, 229, 187, 89, 7,
    219, 133, 103, 57, 186, 228, 6, 88, 25, 71, 165, 251, 120, 38, 196, 154,
    101, 59, 217, 135, 4, 90, 184, 230, 167, 249, 27, 69, 198, 152, 122, 36,
    248, 166, 68, 26, 153, 199, 37, 123, 58, 100, 134, 216, 91, 5, 231, 185,
    140, 210, 48, 110, 237, 179, 81, 15, 78, 16, 242, 172, 47, 113, 147, 205,
    17, 79, 173, 243, 112, 46, 204, 146, 211, 141, 111, 49, 178, 236, 14, 80,
    175, 241, 19, 77, 206, 144, 114, 44, 109, 51, 209, 143, 12, 82, 176, 238,
    50, 108, 142, 208, 83, 13, 239, 177, 240, 174, 76, 18, 145, 207, 45, 115,
    202, 148, 118, 40, 171, 245, 23, 73, 8, 86, 180, 234, 105, 55, 213, 139,
    87, 9, 235, 181, 54, 104, 138, 212, 149, 203, 41, 119, 244, 170, 72, 22,
    233, 183, 85, 11, 136, 214, 52, 106, 43, 117, 151, 201, 74, 20, 246, 168,
    116, 42, 200, 150, 21, 75, 169, 247, 182, 232, 10, 84, 215, 137, 107, 53
]

def checksum_crc8(data):
    check = 0
    for b in data:
        check = crc8_table[check ^ b]
    return check & 0xFF

FUNC_SYS = 0
FUNC_BUZZER = 2
FUNC_MOTOR = 3
FUNC_PWM_SERVO = 4
FUNC_IMU = 7

# SYS sub-ids
SYS_BATTERY = 0x04

GRAVITY = 9.80665

# Packet parser states
STATE_START1 = 0
STATE_START2 = 1
STATE_FUNC = 2
STATE_LEN = 3
STATE_DATA = 4
STATE_CRC = 5

class MentorPiBase(Node):
    def __init__(self):
        super().__init__('mentorpi_base')

        self.declare_parameter('port', '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B21250490-if00')
        self.declare_parameter('baudrate', 1000000)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value

        try:
            # write_timeout: STM32 卡死(欠压锁死)但 USB 仍枚举时,CDC ACM
            # 缓冲填满后 write() 会无限阻塞,把主线程连同全部定时器冻住
            # (odom/battery 全停、无异常无日志,2026-07-16 实测)。加超时让
            # 它抛 SerialTimeoutException(SerialException 子类)走既有的
            # 关闭-重连路径,STM32 恢复供电后自动复活。
            self.ser = serial.Serial(None, baud, timeout=0.1, write_timeout=0.2)
            self.ser.rts = False
            self.ser.dtr = False
            self.ser.setPort(port)
            self.ser.open()
            self.get_logger().info(f"Connected to RRCLite: {port} at {baud}")
        except Exception as e:
            self.get_logger().error(f"Serial error: {e}")
            self.ser = None

        # 初始化：停止所有电机
        self.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])

        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.gimbal_sub = self.create_subscription(Gimbal, '/gimbal/cmd', self.gimbal_callback, 10)
        self.buzzer_sub = self.create_subscription(Buzzer, '/buzzer', self.buzzer_callback, 10)

        # Odometry state (command-based dead-reckoning)
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_wz = 0.0
        # Ramped (estimated actual) velocity: cmd_vel is a step, the chassis is
        # not — integrating the step over-counts distance at every start/stop.
        self.est_vx = 0.0
        self.est_vy = 0.0
        self.est_wz = 0.0
        self.last_odom_time = self.get_clock().now()

        # Max chassis accel used for the odom ramp model (0 = integrate raw cmd)
        self.declare_parameter('accel_limit_linear', 1.5)    # m/s^2
        self.declare_parameter('accel_limit_angular', 10.0)  # rad/s^2
        self.accel_limit_linear = self.get_parameter('accel_limit_linear').value
        self.accel_limit_angular = self.get_parameter('accel_limit_angular').value

        # 轮径: 标称 0.065, 卷尺标定 2026-07-05 两轮迭代 (3x 1m 粗标 0.9864
        # -> 0.0641; 精读 0.983/0.9914 再乘 0.9915) -> 0.0636。
        self.declare_parameter('wheel_diameter', 0.0636)
        self.wheel_diameter = self.get_parameter('wheel_diameter').value

        # 麦轮横移尺度(只作用于电机指令, odom 积分仍用原始 cmd)。
        # 卷尺标定 2026-07-05: 首测 1.148m/1m 是坏数据(航向保持关闭+
        # 单轮参考系); 复测(航向保持开)原生增益 ≈1.005 -> 保持 1.0。
        self.declare_parameter('vy_scale', 1.0)
        self.vy_scale = self.get_parameter('vy_scale').value

        # 标定参数支持运行时 ros2 param set 即时生效(微调不用重启)。
        self.add_on_set_parameters_callback(self._on_param_update)

        # 陀螺仪零偏在线估计。2026-07-12 实测静止零偏 gz ≈ +0.28°/s:
        # EKF 直接融合 vyaw 会把零偏积分成 ~15°/min 的持续"自转",
        # 定位模式下 yaw 先验越滑越远,激光相对地图整体旋转。
        # 停车(指令为零 >0.5s 且角速率接近当前零偏,即没被手搬)时
        # 用 EMA 学习零偏,发布 /imu/data_raw 前扣除。
        self.declare_parameter('gyro_bias_estimation', True)
        self.gyro_bias_estimation = self.get_parameter('gyro_bias_estimation').value
        # 陀螺 z 轴比例 (Step 2.4, 2026-07-16 对墙旋转标定): gyro 积分比
        # 激光真值高 0.71% (CCW +0.65% / CW +0.76%, 两方向一致 → 刻度
        # 误差而非噪声), k_gyro=1.0071 → 零偏扣除后乘 1/k_gyro。
        self.declare_parameter('gyro_scale_z', 0.9930)
        self.gyro_scale_z = self.get_parameter('gyro_scale_z').value
        self._gyro_bias = [0.0, 0.0, 0.0]
        self._gyro_bias_n = 0
        self._last_motion_time = 0.0

        # 激光避障兜底 (obstacle guard)。所有 /cmd_vel(手柄/手机/Foxglove/
        # VLA 原语)都经 base_node 变成电机指令,这里是唯一咽喉。
        # 只拦截"撞向障碍"的平移分量: 障碍进入 slow 距离线性减速,
        # 进入 stop 距离清零该分量;其余方向和原地旋转不受影响,
        # 所以被墙挡住后仍可倒车/横移/转身脱困。
        # 雷达数据停更 (>guard_scan_timeout) 时自动放行——安全网退化,
        # 但不会把车锁死。距离从雷达中心起算 (车身半径 ~0.15m 已含在
        # stop 默认值里)。
        self.declare_parameter('obstacle_guard', True)
        self.declare_parameter('guard_stop_distance', 0.30)   # m, 分量清零
        self.declare_parameter('guard_slow_distance', 0.60)   # m, 开始减速
        self.declare_parameter('guard_scan_timeout', 1.0)     # s, 雷达失联放行
        # 自体遮挡过滤: 雷达能看到车尾自身结构 (实测 ±160~175° 一簇
        # 0.11~0.13m 的点, 随车旋转不动 → 是自己)。比该半径近的点全部
        # 忽略, 否则倒车永久被"自己"挡住。
        self.declare_parameter('guard_ignore_radius', 0.16)   # m
        # 前向低障补盲: 2D 雷达看不见 <0.18m 的障碍, /depth_scan (深度相机
        # 光轴高度带的虚拟激光, 见 camera.launch.py) 只护前向。深度相机
        # 近距失效 (~0.2m 以内无深度), 所以低障的停止线放远到 0.45m
        # (从底盘中心, 含相机前置偏移), 在深度还可靠的距离就拦停,
        # 避免"太近看不见→放行→蹭上去"的爬行。
        self.declare_parameter('guard_depth_stop_distance', 0.45)  # m, 从底盘中心
        self.declare_parameter('guard_depth_offset_x', 0.143)      # 相机在中心前方
        self.obstacle_guard = self.get_parameter('obstacle_guard').value
        self.guard_stop_distance = self.get_parameter('guard_stop_distance').value
        self.guard_slow_distance = self.get_parameter('guard_slow_distance').value
        self.guard_scan_timeout = self.get_parameter('guard_scan_timeout').value
        self.guard_ignore_radius = self.get_parameter('guard_ignore_radius').value
        self.guard_depth_stop_distance = self.get_parameter('guard_depth_stop_distance').value
        self.guard_depth_offset_x = self.get_parameter('guard_depth_offset_x').value
        # 四扇区最近障碍 (front/back/left/right, 各 90° 无死角覆盖)
        self._scan_sectors = None
        self._scan_time = 0.0
        self._depth_min = float('inf')   # 低障虚拟激光最近距离 (已折算到底盘中心)
        self._depth_time = 0.0
        self._raw_cmd = (0.0, 0.0, 0.0)   # 最近一次 /cmd_vel 原始值
        self._applied_cmd = (0.0, 0.0, 0.0)
        self._blocked = ()
        self.create_subscription(LaserScan, '/scan', self._scan_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/depth_scan', self._depth_scan_cb,
                                 qos_profile_sensor_data)
        # latched: 晚订阅的客户端 (Foxglove/VLA) 一连上就能拿到当前状态
        self.blocked_pub = self.create_publisher(
            String, '/guard/blocked',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.blocked_pub.publish(String(data=''))
        # 指令不变但墙在靠近的场景 (手柄持续held / 原语 20Hz 流): 10Hz 复核
        self.create_timer(0.1, self._guard_recheck)

        self.declare_parameter('publish_odom_tf', False)
        self.publish_odom_tf = self.get_parameter('publish_odom_tf').value

        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.cmd_vel_timeout = self.get_parameter('cmd_vel_timeout').value
        self.last_cmd_vel_time = self.get_clock().now()

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery', 10)
        # 2-DOF PWM 云台无编码器, 以最新下发的指令角估测关节位置, 供
        # joint_state_publisher (source_list) 合并进 /joint_states -> TF,
        # 以及 mentorpi_follow 计算目标在 base_link 下的方位角。
        self.declare_parameter('gimbal_duration_ms', 60)
        self.declare_parameter('gimbal_yaw_center_deg', 90.0)
        self.declare_parameter('gimbal_pitch_center_deg', 90.0)
        # REP-103 约定: yaw=+ 左转 (CCW), pitch=+ 低头 (绕 +y 轴右手定则)。
        # 2026-12-16 实机云台 5 帧抓图标定 (PWM 1=pitch, 2=yaw 对调确认后):
        #   yaw 90->125° = 向左转 (+yaw) -> gimbal_yaw_sign = +1.0
        #   pitch 90->65° = 抬头 (-pitch), 90->125° = 低头 (+pitch) -> gimbal_pitch_sign = +1.0
        self.declare_parameter('gimbal_yaw_sign', 1.0)
        self.declare_parameter('gimbal_pitch_sign', 1.0)
        self.gimbal_duration_ms = int(self.get_parameter('gimbal_duration_ms').value)
        self.gimbal_yaw_center_deg = float(self.get_parameter('gimbal_yaw_center_deg').value)
        self.gimbal_pitch_center_deg = float(self.get_parameter('gimbal_pitch_center_deg').value)
        self.gimbal_yaw_sign = float(self.get_parameter('gimbal_yaw_sign').value)
        self.gimbal_pitch_sign = float(self.get_parameter('gimbal_pitch_sign').value)
        self._gimbal_yaw_deg = self.gimbal_yaw_center_deg
        self._gimbal_pitch_deg = self.gimbal_pitch_center_deg
        self.gimbal_js_pub = self.create_publisher(JointState, '/gimbal/joint_states', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(0.02, self.odom_timer_callback)  # 50 Hz
        self.create_timer(0.05, self._publish_gimbal_joint_state)  # 20 Hz
        self.create_timer(0.1, self.watchdog_callback)     # 10 Hz cmd_vel timeout check

        # Start serial receive thread for IMU/battery data (also handles late
        # USB plug-in: _recv_loop idles while self.ser is None until watchdog
        # reconnects).
        if self.ser:
            time.sleep(0.5)  # let STM32 settle after port open
        self._recv_thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._recv_thread.start()
        self.get_logger().info("IMU/battery receive thread started")

    def _recv_loop(self):
        """Background thread: parse incoming packets from STM32."""
        state = STATE_START1
        frame = []
        recv_count = 0

        while rclpy.ok():
            ser = self.ser  # snapshot — watchdog 可能并发把它清成 None
            if ser is None:
                time.sleep(0.2)
                state = STATE_START1
                frame = []
                continue
            try:
                raw = ser.read(64)
            except (OSError, serial.SerialException, AttributeError, TypeError):
                # 让 watchdog 接管重连; 这里只复位解析状态。
                # TypeError: watchdog 并发 close() 会把 pyserial 的 fd 置
                # None, os.read(None) 抛 TypeError —— USB 过流掉线时实测
                # 命中过,不接住的话本线程死掉,重连后 IMU 永久失联。
                time.sleep(0.2)
                state = STATE_START1
                frame = []
                continue
            if not raw:
                continue
            for dat in raw:
                if state == STATE_START1:
                    if dat == 0xAA:
                        state = STATE_START2
                elif state == STATE_START2:
                    if dat == 0x55:
                        state = STATE_FUNC
                    else:
                        state = STATE_START1
                elif state == STATE_FUNC:
                    if dat < 12:  # valid function codes 0-11
                        frame = [dat, 0]
                        state = STATE_LEN
                    else:
                        state = STATE_START1
                elif state == STATE_LEN:
                    frame[1] = dat
                    recv_count = 0
                    state = STATE_DATA if dat > 0 else STATE_CRC
                elif state == STATE_DATA:
                    frame.append(dat)
                    recv_count += 1
                    if recv_count >= frame[1]:
                        state = STATE_CRC
                elif state == STATE_CRC:
                    if checksum_crc8(bytes(frame)) == dat:
                        func = frame[0]
                        data = bytes(frame[2:])
                        try:
                            if func == FUNC_IMU and len(data) == 24:
                                self._publish_imu(data)
                            elif func == FUNC_SYS and len(data) == 3 and data[0] == SYS_BATTERY:
                                self._publish_battery(data[1:])
                        except Exception as e:
                            # rclpy context 关闭时 publish 抛 RCLError;其余
                            # 异常也不能杀本线程(它没有替补)。
                            if not rclpy.ok():
                                return
                            self.get_logger().warn(
                                f"publish failed in recv thread: {e}",
                                throttle_duration_sec=5.0)
                    state = STATE_START1

    def _publish_imu(self, data):
        ax, ay, az, gx, gy, gz = struct.unpack('<6f', data)

        msg = Imu()
        msg.header.frame_id = 'imu_link'
        msg.header.stamp = self.get_clock().now().to_msg()

        # No orientation estimate from raw IMU
        msg.orientation.w = 0.0
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = 0.0
        msg.orientation_covariance = [
            -1.0, 0.0, 0.0,
             0.0, 0.0, 0.0,
             0.0, 0.0, 0.0,
        ]

        # Accelerometer: g -> m/s²
        msg.linear_acceleration.x = ax * GRAVITY
        msg.linear_acceleration.y = ay * GRAVITY
        msg.linear_acceleration.z = az * GRAVITY
        msg.linear_acceleration_covariance = [
            0.0004, 0.0, 0.0,
            0.0, 0.0004, 0.0,
            0.0, 0.0, 0.004,
        ]

        # Gyroscope: deg/s -> rad/s
        gx_r = math.radians(gx)
        gy_r = math.radians(gy)
        gz_r = math.radians(gz)

        if self.gyro_bias_estimation:
            # 前 500 样本 (~10s) 快速收敛,之后等效时间常数 ~10s@50Hz,
            # 缓慢跟踪温漂。0.05 rad/s (~3°/s) 门限挡住手搬/外力扰动。
            if (self.cmd_vx == 0.0 and self.cmd_vy == 0.0 and self.cmd_wz == 0.0
                    and time.monotonic() - self._last_motion_time > 0.5
                    and abs(gx_r - self._gyro_bias[0]) < 0.05
                    and abs(gy_r - self._gyro_bias[1]) < 0.05
                    and abs(gz_r - self._gyro_bias[2]) < 0.05):
                self._gyro_bias_n += 1
                k = 1.0 / min(self._gyro_bias_n, 500)
                self._gyro_bias[0] += k * (gx_r - self._gyro_bias[0])
                self._gyro_bias[1] += k * (gy_r - self._gyro_bias[1])
                self._gyro_bias[2] += k * (gz_r - self._gyro_bias[2])
                if self._gyro_bias_n == 100:
                    b = self._gyro_bias
                    self.get_logger().info(
                        f"gyro bias locked: [{math.degrees(b[0]):+.3f}, "
                        f"{math.degrees(b[1]):+.3f}, {math.degrees(b[2]):+.3f}] deg/s")
            gx_r -= self._gyro_bias[0]
            gy_r -= self._gyro_bias[1]
            gz_r -= self._gyro_bias[2]

        gz_r *= self.gyro_scale_z

        msg.angular_velocity.x = gx_r
        msg.angular_velocity.y = gy_r
        msg.angular_velocity.z = gz_r
        msg.angular_velocity_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01,
        ]

        self.imu_pub.publish(msg)

    def _publish_battery(self, data):
        # STM32 SYS packet sub-id 0x04: uint16 LE millivolts of input rail.
        # 反映 STM32 电源输入电压(电池或 DC 适配器),不是 Pi 自己的供电。
        mv = struct.unpack('<H', data)[0]
        msg = BatteryState()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = mv / 1000.0
        msg.current = float('nan')
        msg.charge = float('nan')
        msg.capacity = float('nan')
        msg.design_capacity = float('nan')
        msg.percentage = float('nan')
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        msg.present = mv > 1000  # <1V 视为没接电池/采样异常
        self.battery_pub.publish(msg)

    def send_packet(self, func, data):
        if not self.ser:
            return
        buf = [0xAA, 0x55, int(func)]
        buf.append(len(data))
        buf.extend(data)
        buf.append(checksum_crc8(bytes(buf[2:])))
        try:
            self.ser.write(bytes(buf))
        except (OSError, serial.SerialException) as e:
            # 保住进程不被串口瞬态错误(USB线松动 / STM32 reset)杀掉
            # 否则 watchdog 也会跟着死, STM32 上最后一笔速度无人撤销 -> 跑飞
            self.get_logger().error(f"Serial write failed: {e} — closing port, will retry")
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def buzzer_callback(self, msg):
        # uint16 LE: freq, on_time_ms, off_time_ms, repeat
        on_ms = max(0, min(0xFFFF, int(msg.on_time * 1000)))
        off_ms = max(0, min(0xFFFF, int(msg.off_time * 1000)))
        data = struct.pack('<HHHH', int(msg.freq), on_ms, off_ms, int(msg.repeat))
        self.send_packet(FUNC_BUZZER, data)

    def set_motor_speed(self, speeds):
        """speeds: list of [motor_id, speed], motor_id 1-based, speed -1.0~1.0"""
        data = [0x01, len(speeds)]
        for motor_id, speed in speeds:
            data.extend(struct.pack("<Bf", int(motor_id - 1), float(speed)))
        self.send_packet(FUNC_MOTOR, data)

    @staticmethod
    def _ramp(current, target, max_delta):
        if max_delta <= 0.0:
            return target
        delta = target - current
        if delta > max_delta:
            delta = max_delta
        elif delta < -max_delta:
            delta = -max_delta
        return current + delta

    def odom_timer_callback(self):
        now = self.get_clock().now()
        dt = (now - self.last_odom_time).nanoseconds / 1e9
        self.last_odom_time = now
        # Guard against scheduler hiccups blowing up a single integration step
        dt = min(dt, 0.1)

        # First-order chassis response: slew estimated velocity toward the
        # commanded one instead of assuming the step is reached instantly.
        self.est_vx = self._ramp(self.est_vx, self.cmd_vx, self.accel_limit_linear * dt)
        self.est_vy = self._ramp(self.est_vy, self.cmd_vy, self.accel_limit_linear * dt)
        self.est_wz = self._ramp(self.est_wz, self.cmd_wz, self.accel_limit_angular * dt)

        vx = self.est_vx
        vy = self.est_vy
        wz = self.est_wz

        # Dead-reckoning: rotate body-frame velocity to world frame
        self.pose_x += (vx * math.cos(self.pose_yaw) - vy * math.sin(self.pose_yaw)) * dt
        self.pose_y += (vx * math.sin(self.pose_yaw) + vy * math.cos(self.pose_yaw)) * dt
        self.pose_yaw += wz * dt

        q = yaw_to_quaternion(self.pose_yaw)
        stamp = now.to_msg()

        # Publish odom -> base_link TF (only when EKF is not handling it)
        if self.publish_odom_tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_link'
            t.transform.translation.x = self.pose_x
            t.transform.translation.y = self.pose_y
            t.transform.translation.z = 0.0
            t.transform.rotation = q
            self.tf_broadcaster.sendTransform(t)

        # Publish Odometry message
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.pose_x
        odom.pose.pose.position.y = self.pose_y
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        # Covariance: low when stopped, higher when moving (dead-reckoning drift).
        # The EKF fuses the TWIST (vx/vy/vyaw), so twist covariance is the one
        # that matters — leaving it at 0 makes robot_localization treat the
        # commanded velocity as ground truth. There is no encoder feedback, so
        # while moving these are honest "open-loop mecanum" numbers: strafe
        # (vy) slips more than forward (vx), in-place rotation (vyaw) slips
        # worst; the gyro should dominate yaw in the EKF.
        moving = not (vx == 0.0 and vy == 0.0 and wz == 0.0
                      and self.cmd_vx == 0.0 and self.cmd_vy == 0.0 and self.cmd_wz == 0.0)
        if moving:
            pose_var, var_vx, var_vy, var_wz = 1e-3, 0.02, 0.05, 0.2
        else:
            pose_var, var_vx, var_vy, var_wz = 1e-9, 1e-6, 1e-6, 1e-6
        odom.pose.covariance[0] = pose_var
        odom.pose.covariance[7] = pose_var
        odom.pose.covariance[35] = pose_var
        odom.twist.covariance[0] = var_vx    # vx
        odom.twist.covariance[7] = var_vy    # vy
        odom.twist.covariance[35] = var_wz   # vyaw
        self.odom_pub.publish(odom)

    def _on_param_update(self, params):
        # 标定参数运行时热更新 (ros2 param set /mentorpi_base ...)
        # 必须为正: 轮径/横移尺度。允许 0 (=关闭斜坡): accel_limit_*。
        positive = {'wheel_diameter', 'vy_scale', 'gyro_scale_z'}
        non_negative = {'accel_limit_linear', 'accel_limit_angular',
                        'guard_stop_distance', 'guard_slow_distance',
                        'guard_scan_timeout', 'guard_ignore_radius',
                        'guard_depth_stop_distance', 'guard_depth_offset_x',
                        'gimbal_yaw_center_deg', 'gimbal_pitch_center_deg'}
        signed_floats = {'gimbal_yaw_sign', 'gimbal_pitch_sign'}
        for p in params:
            if p.name == 'obstacle_guard':
                if not isinstance(p.value, bool):
                    return SetParametersResult(
                        successful=False, reason='obstacle_guard must be a bool')
                self.obstacle_guard = p.value
                self.get_logger().info(f'param obstacle_guard -> {p.value}')
                continue
            if p.name == 'gimbal_duration_ms':
                if not isinstance(p.value, int) or p.value < 10 or p.value > 2000:
                    return SetParametersResult(
                        successful=False, reason='gimbal_duration_ms must be int in [10, 2000]')
                self.gimbal_duration_ms = p.value
                self.get_logger().info(f'param gimbal_duration_ms -> {p.value}')
                continue
            if p.name in signed_floats:
                if not isinstance(p.value, (int, float)) or p.value == 0:
                    return SetParametersResult(
                        successful=False, reason=f'{p.name} must be non-zero float')
                setattr(self, p.name, float(p.value))
                self.get_logger().info(f'param {p.name} -> {float(p.value)}')
                continue
            if p.name not in positive | non_negative:
                continue
            if not isinstance(p.value, float):
                return SetParametersResult(
                    successful=False, reason=f'{p.name} must be a float')
            if p.value <= 0.0 and p.name in positive or p.value < 0.0:
                return SetParametersResult(
                    successful=False, reason=f'{p.name} out of range')
            setattr(self, p.name, p.value)
            self.get_logger().info(f'param {p.name} -> {p.value}')
        return SetParametersResult(successful=True)

    def _scan_cb(self, msg):
        """四扇区最近障碍距离。laser_frame 与 base_link 同向 (静态 TF 无旋转),
        角度 0 = 车头 +x。扇区各 90° (边界 ±45°/±135°),全 360° 无死角。"""
        front = back = left = right = float('inf')
        a = msg.angle_min
        inc = msg.angle_increment
        lo, hi = msg.range_min, msg.range_max
        lo = max(lo, self.guard_ignore_radius)  # 滤掉车体自身结构
        quarter = math.pi / 4.0
        for r in msg.ranges:
            ang = a
            a += inc
            if not (lo < r < hi) or not math.isfinite(r):
                continue
            ang = math.atan2(math.sin(ang), math.cos(ang))  # wrap [-pi, pi]
            if -quarter <= ang <= quarter:
                if r < front: front = r
            elif ang > 3.0 * quarter or ang < -3.0 * quarter:
                if r < back: back = r
            elif ang > 0.0:
                if r < left: left = r
            else:
                if r < right: right = r
        self._scan_sectors = (front, back, left, right)
        self._scan_time = time.monotonic()

    def _depth_scan_cb(self, msg):
        """前向低障虚拟激光 (相机系): 取全 FOV 最小距离,折算到底盘中心。"""
        m = float('inf')
        lo, hi = msg.range_min, msg.range_max
        for r in msg.ranges:
            if lo < r < hi and math.isfinite(r) and r < m:
                m = r
        self._depth_min = m + self.guard_depth_offset_x
        self._depth_time = time.monotonic()

    def _guard(self, vx, vy):
        """按扇区障碍距离缩放平移分量。返回 (vx, vy, blocked_tuple)。"""
        if not self.obstacle_guard or self._scan_sectors is None:
            return vx, vy, ()
        if time.monotonic() - self._scan_time > self.guard_scan_timeout:
            return vx, vy, ()  # 雷达失联: 放行,不锁死
        stop = self.guard_stop_distance
        slow = max(self.guard_slow_distance, stop + 1e-3)
        band = slow - stop

        def scale(dist, stop_at=stop):
            if dist <= stop_at:
                return 0.0
            if dist >= stop_at + band:
                return 1.0
            return (dist - stop_at) / band

        front, back, left, right = self._scan_sectors
        blocked = []
        if vx > 0.0:
            k = scale(front)
            tag = 'front'
            # 低障补盲 (深度相机只护前向); 停更即忽略,不锁死
            if time.monotonic() - self._depth_time <= self.guard_scan_timeout:
                kd = scale(self._depth_min, self.guard_depth_stop_distance)
                if kd < k:
                    k, tag = kd, 'front_low'
            vx *= k
            if k == 0.0: blocked.append(tag)
        elif vx < 0.0:
            k = scale(back)
            vx *= k
            if k == 0.0: blocked.append('back')
        if vy > 0.0:  # ROS +y = 左
            k = scale(left)
            vy *= k
            if k == 0.0: blocked.append('left')
        elif vy < 0.0:
            k = scale(right)
            vy *= k
            if k == 0.0: blocked.append('right')
        return vx, vy, tuple(blocked)

    def cmd_vel_callback(self, msg):
        self._raw_cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd_vel_time = self.get_clock().now()
        if msg.linear.x != 0.0 or msg.linear.y != 0.0 or msg.angular.z != 0.0:
            # 零偏估计的"停车"判据用: 最近一次非零运动指令的时刻
            self._last_motion_time = time.monotonic()
        self._apply_cmd()

    def _guard_recheck(self):
        """指令没变但障碍在靠近/远离时重估 (10Hz)。只在有活跃指令时做。"""
        raw = self._raw_cmd
        if raw == (0.0, 0.0, 0.0):
            return
        elapsed = (self.get_clock().now() - self.last_cmd_vel_time).nanoseconds / 1e9
        if elapsed > self.cmd_vel_timeout:
            return  # watchdog 的地盘
        gvx, gvy, _ = self._guard(raw[0], raw[1])
        avx, avy, _ = self._applied_cmd
        if abs(gvx - avx) > 1e-3 or abs(gvy - avy) > 1e-3:
            self._apply_cmd()

    def _apply_cmd(self):
        # 麦克纳姆轮逆运动学 (官方参数)
        #        x
        # motor1 | ↑ | motor3
        #   +y-  |   |
        # motor2 |   | motor4
        raw_vx, raw_vy, wz = self._raw_cmd
        vx, vy_raw, blocked = self._guard(raw_vx, raw_vy)
        if blocked != self._blocked:
            self._blocked = blocked
            self.blocked_pub.publish(String(data=','.join(blocked)))
            if blocked:
                self.get_logger().warn(
                    f"obstacle guard: blocking {','.join(blocked)} "
                    f"(sectors={tuple(round(s, 2) for s in self._scan_sectors)})")
        # 横移标定预缩(见 __init__): 只作用于电机指令。odom 积分(下方
        # capture)用守卫后的指令 —— 电机实际执行的就是它。
        vy = vy_raw * self.vy_scale

        # Capture for odometry dead-reckoning (guard 后的值 = 物理真值)
        self.cmd_vx = vx
        self.cmd_vy = vy_raw
        self.cmd_wz = wz

        # 有效几何 (Step 1.2, 2026-07-16 对墙旋转标定 calibrate_rotation.py,
        # CCW/CW 各 2 圈, k_geom=odom/actual=1.117): 物理尺量 0.1368/0.1410,
        # 差值是麦轮原地旋转的滚轮打滑,吸收进有效轴距后旋转前馈和 odom
        # 积分才与实际一致。CCW/CW 差 2.1% (轻微左右不对称,暂不处理)。
        # 改这里必须同步 mecanum.xacro 的 wheelbase/track_width。
        wheelbase = 0.1528      # 前后轴距(有效)
        track_width = 0.1575    # 左右轴距(有效)
        wheel_diameter = self.wheel_diameter  # 轮径(标定参数, 见 __init__)

        vp = wz * (wheelbase + track_width) / 2.0

        m1 = vx - vy - vp
        m2 = vx + vy - vp
        m3 = vx + vy + vp
        m4 = vx - vy + vp

        # 转换为 rps (转/秒)，并按官方取反规则
        def to_rps(v):
            return v / (math.pi * wheel_diameter)

        self.set_motor_speed([
            [1, to_rps(-m1)],
            [2, to_rps(-m2)],
            [3, to_rps(m3)],
            [4, to_rps(m4)],
        ])
        self._applied_cmd = (vx, vy_raw, wz)

    def watchdog_callback(self):
        # 串口断了就尝试重连, 重连后立即发停车
        if self.ser is None:
            try:
                port = self.get_parameter('port').value
                baud = self.get_parameter('baudrate').value
                self.ser = serial.Serial(None, baud, timeout=0.1,
                                         write_timeout=0.2)  # 见 __init__ 注释
                self.ser.rts = False
                self.ser.dtr = False
                self.ser.setPort(port)
                self.ser.open()
                self.get_logger().info(f"Serial reconnected: {port}")
                # 重连成功必须立即停车 — STM32 上之前可能还在跑
                self.cmd_vx = 0.0
                self.cmd_vy = 0.0
                self.cmd_wz = 0.0
                self._raw_cmd = (0.0, 0.0, 0.0)
                self._applied_cmd = (0.0, 0.0, 0.0)
                self.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])
            except Exception:
                self.ser = None  # 还连不上, 下次再试
            return

        # 如果 /cmd_vel 超时未到达, 主动停车并清里程计速度
        # 防止 teleop 崩溃 / 手柄断连 时 STM32 上最后一笔速度无人撤销
        elapsed = (self.get_clock().now() - self.last_cmd_vel_time).nanoseconds / 1e9
        if elapsed > self.cmd_vel_timeout:
            if self.cmd_vx != 0.0 or self.cmd_vy != 0.0 or self.cmd_wz != 0.0:
                self.get_logger().warn(
                    f"/cmd_vel timeout ({elapsed:.2f}s > {self.cmd_vel_timeout}s) — stopping motors")
                self.cmd_vx = 0.0
                self.cmd_vy = 0.0
                self.cmd_wz = 0.0
                self._raw_cmd = (0.0, 0.0, 0.0)
                self._applied_cmd = (0.0, 0.0, 0.0)
                self.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])

    def _publish_gimbal_joint_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['gimbal_yaw_joint', 'gimbal_pitch_joint']
        yaw_rad = math.radians(
            (self._gimbal_yaw_deg - self.gimbal_yaw_center_deg) * self.gimbal_yaw_sign)
        pitch_rad = math.radians(
            (self._gimbal_pitch_deg - self.gimbal_pitch_center_deg) * self.gimbal_pitch_sign)
        msg.position = [yaw_rad, pitch_rad]
        self.gimbal_js_pub.publish(msg)

    def gimbal_callback(self, msg):
        def clamp_angle(angle):
            return max(0.0, min(180.0, float(angle)))

        def angle_to_pulse(angle):
            return int(500 + (angle / 180.0) * 2000)

        pitch_deg = clamp_angle(msg.pitch)
        yaw_deg = clamp_angle(msg.yaw)
        self._gimbal_pitch_deg = pitch_deg
        self._gimbal_yaw_deg = yaw_deg

        p_pulse = angle_to_pulse(pitch_deg)
        y_pulse = angle_to_pulse(yaw_deg)

        duration_ms = max(10, min(2000, int(self.gimbal_duration_ms)))
        # 官方格式: [0x01, dur_lo, dur_hi, count, id, pos_lo, pos_hi, ...]
        data = [0x01, duration_ms & 0xFF, (duration_ms >> 8) & 0xFF, 2]
        data.extend(struct.pack("<BH", 1, p_pulse))
        data.extend(struct.pack("<BH", 2, y_pulse))
        self.send_packet(FUNC_PWM_SERVO, data)
        self._publish_gimbal_joint_state()

def main(args=None):
    rclpy.init(args=args)
    node = MentorPiBase()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 退出前停车,避免 STM32 上残留最后一笔速度继续跑
        try:
            node.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
