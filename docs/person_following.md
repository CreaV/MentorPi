# 主动视觉人体跟随与双摄共存架构（Gemini 2 + 云台单目 + MS200 雷达）

本文档说明 MentorPi 上**双目深度相机（Gemini 2）+ 原装 2-DOF PWM 云台单目摄像头**的机械与软件共存方案，以及新建包 `mentorpi_follow` 的人体跟随算法架构。

---

## 1. 问题本质与传感器分工

实测标定内参（`fx=fy=518.6 @ 640×480`）下，直装 Gemini 2 的彩色视场仅 **63.4° 水平 × 49.7° 垂直**，且光心离地仅 `~10.4 cm`（`z=0.0535 m` in `base_link`）。人稍微侧移、拐弯或靠近（<1m 只拍到小腿）即跟丢。

**传感器职责分离（不互相破坏）：**

| 传感器 | 安装方式 | ROS 命名空间 | 职责 |
|---|---|---|---|
| **Orbbec Gemini 2** | 中层甲板直装（保持 2026-07-24 AprilTag 外参不动） | `/camera/color/*`, `/camera/depth/*` | 3D SLAM / 定位、前向低障 `/depth_scan`、**正前方 ±26° 精确测距（Tier 1）** |
| **原装 USB 单目 + 2-DOF 云台** | 雷达上方跨桥（离地 ~20.7 cm，±90° 偏航） | `/mono_cam/*`, `/gimbal/cmd`, `/gimbal/joint_states` | **主动视觉人体检测、云台锁人（等效视场 ~240°）、丢失扫视找回** |
| **MS200 2D 激光雷达** | 顶板直装（`z=92.5 mm`, 离地 14.3 cm） | `/scan` | 2D/3D SLAM、360° 避障守卫、**全向 ±180° 人腿聚类测距（Tier 2）**、侧向障碍微避让 |

> **关键原则**：PWM 舵机开环无编码器（~1–2° 误差），**严禁把云台单目接入 SLAM / 建图**；Gemini 2 原位不动，无需重标定。

---

## 2. 人体跟随算法架构（`mentorpi_follow`）

系统拆分为**感知节点**与**跟踪控制节点**两层，支持纯 Pi 5 本地闭环，也支持把检测节点无缝迁移到局域网 4070S：

```
/mono_cam/image_raw (BGR8, 15Hz target)
        │
        ▼
┌─────────────────────────────────────────┐
│ person_detector_node (可跑 Pi 5 或 4070S)│
│  - YOLO11n / YOLOv8n ONNX (320x320)     │
│  - 兜底: OpenCV HOG (零权重开箱即测)     │
│  - 提取躯干中部 16-bin HSV 外观特征      │
└───────────────────┬─────────────────────┘
                    │ /follow/detections (mentorpi_msgs/PersonDetectionArray)
                    ▼
┌──────────────────────────────────────────────────────────────────────┐
│ person_follower_node (始终在 Pi 5 本地 20Hz 闭环，断网安全)           │
│                                                                      │
│  1. 三级测距融合 (RangeFusion)                                        │
│     ├─ Tier 1: |θ|<26° 且深度新鲜 -> Gemini 2 深度 ROI 30% 分位数     │
│     ├─ Tier 2: 全向 ±180° -> MS200 /scan 扇区人腿聚类 (剔除宽墙面)    │
│     └─ Tier 3: 兜底 -> 单目框高估距 (高方差 + 限速)                   │
│                                                                      │
│  2. odom 系卡尔曼跟踪 + 轻量 ReID + 状态机 (PersonTracker)            │
│     ├─ 状态: [x, y, vx, vy] in odom (车身转弯/云台转头完全解耦!)      │
│     ├─ 关联: odom 距离 + 方位角 + 躯干 HSV Bhattacharyya 相似度       │
│     └─ 状态机: IDLE → ACQUIRING → TRACKING → COASTING → SEARCHING → LOST │
│                                                                      │
│  3. 双环解耦控制 (DualLoopFollowController)                           │
│     ├─ 内环 (云台视觉伺服): 死区增量 PD + 车身角速度前馈 (-wz*dt)      │
│     │                      + 软限位 + 丢失方向优先扫视                │
│     └─ 外环 (麦轮底盘跟随): 朝向对齐 + 余弦门控前进 + 近距后退         │
│                            + 雷达不对称前侧障碍微横移 (vy)            │
│                                                                      │
│  4. 安全接管: /joy 任意摇杆或 RB 按下 -> 立刻让出控制权               │
└──────────────┬──────────────────────────────────┬────────────────────┘
               │ /gimbal/cmd                      │ /cmd_vel
               ▼                                  ▼
         base_node (PWM 舵机 + /gimbal/joint_states + obstacle_guard 硬件兜底)
```

### 为什么这套架构能解决真实场景的 4 个顽疾？

1. **大转弯/急侧移跟丢**：云台内环先把人锁在单目中心（并带 `-wz·dt` 前馈抵消车身旋转耦合），底盘再平稳跟进把云台“拉回 90°”；真跟丢时在 `SEARCHING` 态沿最后消失方向做 ±70° 快速云台扫视。
2. **近距离只拍到腿导致检测失效**：雷达上方跨桥把单目镜头抬高到离地 `~20.7 cm`，且云台 Pitch 伺服默认把目标框锁在偏上位置（`gimbal_target_ey = -0.10`），近距离自动抬头看躯干。
3. **车身旋转时跟踪器发散**：Kalman 滤波跑在 **`odom` 世界系**而非图像像素系，小车旋转 45° 时静止人体的 `odom` 坐标不变，轨迹平滑。
4. **多人交叉跟错人**：每次检测附带躯干中部 16-bin Hue+Value 外观直方图（仅 64 字节，兼顾彩色与黑白灰衣物），仅在单人高置信帧慢速 EMA 更新，路人穿过时不会被吸走。

---

## 3. 双摄共存机制

### 3.1 机械共存：前置云台 + 高位后置雷达一体化支架（v2 互换布局）

- **参数化 CAD 源**：`mechanical/printable/dual_cam_lidar_mount.py`（已导出 `.step`、`stl/dual_cam_lidar_mount.stl`、三视图快照 `snapshots/dual_cam_lidar_mount_iso.png`，并同步到 `src/mentorpi_description/meshes/accessories/dual_cam_lidar_mount.stl`）
- **几何间隙校验**：`mechanical/measurements/check_gimbal_bridge_clearance.py`
- **关键几何优势**：
  - 单件 3D 打印（`98×74×94.5 mm`，40% PETG 约 66.6 g），固定在顶板后方 4 个现成 M4 通孔（`x=-61 mm, y=±8/±24 mm`），4 颗沉头孔均在双立柱内侧完全敞开。
  - **2-DOF 云台前置低位**（`x=-5 mm, z=62.5 mm`，单目镜头离地 `~157 mm`）：支持水平 ±90°+ 旋转与俯仰 ±45°，雷达塔架位于云台后方 45+ mm，**前向 180°+ 视野零遮挡**。
  - **MS200 雷达架高后移**（`x=-52 mm`，平台顶 `z=152 mm` → 扫描面 `z=187 mm`，离地 `237.5 mm`）：扫描面高出云台最大抬头包络 **51.9 mm**，**360° 全向雷达 0.00° 遮挡**。
  - **Gemini 2 原位不动**（中层甲板直装 `x=101.7 mm, z=53.5 mm`，免重做 AprilTag 外参标定）。
  - `mecanum.xacro` 已在 `with_mono_cam:=true` 分支自动切换 `laser_joint` 到 `xyz="-0.052 0 0.187"`，`follow_params.yaml` 同步 `lidar_offset_x_m: -0.052`。
  - **打印前卡尺复核**：核对原装云台底座 M3 孔距（已预留 28/42 mm 双组 M3 长圆槽）与 MS200 底座 M3 槽距（`y=±16 mm`）。

### 3.2 USB / Topic / TF 共存

- **USB 物理隔离**：Gemini 2 接 Pi USB 3.0（或带独立供电的 USB 3.0 Hub）；单目接 **Pi USB 2.0 口**。原装 icSpring 实测仅支持 `YUYV`，配置 640×480@15fps，驱动输出 BGR8，Foxglove 订阅 JPEG 压缩话题。2026-12-20 双摄同时运行时单目实测 6.3fps、Gemini 2 彩色 14.8fps。
- **设备稳定绑定**：安装 `scripts/99-mentorpi-cameras.rules` 生成 `/dev/mono_cam`（或直接传 `/dev/v4l/by-id/...`），杜绝 `/dev/video0` 与 Gemini 2 抢设备。
- **Topic 命名空间**：
  - Gemini 2：`/camera/color/*`, `/camera/depth/*`（零改动）
  - 云台单目：`/mono_cam/image_raw`, `/mono_cam/image_raw/compressed`, `/mono_cam/camera_info`
  - 远程低频预览：`remote.launch.py` 提供 `lazy: True` 的 2Hz `/viewer/mono_compressed`
- **TF 合并**：`base_node` 以 20Hz 发布 `/gimbal/joint_states`，`base.launch.py` 中的 `joint_state_publisher` 通过 `source_list: ['/gimbal/joint_states']` 与 4 轮零位合并后统一发 `/joint_states`，无冲突。
- **按需启停 vs 常驻**：
  - 直接 CLI launch 默认（`with_mono_cam:=false`）：平时 SLAM/idle 零开销，切入 supervisor `follow` 模式时由 `follow.launch.py` 按需启动单目驱动与跟随节点。
  - systemd 生产部署默认常驻（`with_mono_cam:=true`）：`base.launch.py` 常驻单目与云台 URDF TF；`supervisor_node` 会自动给 `follow.launch.py` 传 `start_mono_cam:=false`，避免二次打开 V4L2 设备。
- **DDS 传输**：2026-12-20 实机对比确认默认共享内存路径无消息，而 UDPv4 可收单目、雷达数据。`scripts/mentorpi-remote.service` 设置 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 后双摄、深度、雷达、IMU 恢复，后续需验证 SLAM/跟随负载。

---

## 4. Pi 5 部署与上车验证清单

1. **安装依赖（Pi 5）**：
   ```bash
   sudo apt install -y ros-jazzy-v4l2-camera ros-jazzy-image-transport-plugins
   # 强烈建议装 onnxruntime 并放 YOLO11n ONNX（比 HOG 准得多且更快）：
   pip install --break-system-packages onnxruntime
   # 在有 ultralytics 的 PC 导出后拷到 Pi ~/models/yolo11n.onnx：
   # yolo export model=yolo11n.pt format=onnx imgsz=320 simplify=True
   ```
2. **绑定单目设备**（避免 `/dev/video0` 冲突）：
   ```bash
   ls -l /dev/v4l/by-id/
   # 填写 VID/PID 安装 scripts/99-mentorpi-cameras.rules，或启动时显式传 mono_cam_device:=...
   ```
3. **编译并重启**：
   ```bash
   cd ~/workdir/mentorpi/mentorpi_ws
   source /opt/ros/jazzy/setup.bash
   colcon build --packages-select mentorpi_msgs mentorpi_base mentorpi_description mentorpi_bringup mentorpi_supervisor mentorpi_follow
   ```
4. **先测云台方向（务必架空车轮或先暂停底盘）**：
   - 启动 `ros2 launch mentorpi_bringup follow.launch.py`（或通过 `/mode/set` 切 `follow`）。
   - 人站画面**左侧**：确认云台朝**左**转；人抬头站高处：确认云台**抬头**。若方向相反，在 `base_node` 与 `follow_params.yaml` 同步把 `gimbal_yaw_sign` 或 `gimbal_pitch_sign` 乘以 `-1`（`base_node` 支持 `ros2 param set` 热调）。
5. **切模式 / 启停服务**：
   ```bash
   # 通过 supervisor 切换跟随模式
   ros2 service call /mode/set mentorpi_msgs/srv/SetMode "{mode: 'follow'}"
   # 暂停/恢复跟随（保持节点在线）
   ros2 service call /follow/enable std_srvs/srv/SetBool "{data: false}"
   # 重新锁定目标
   ros2 service call /follow/reset std_srvs/srv/Trigger "{}"
   # 查看实时跟踪状态（状态机、测距来源 depth/lidar/mono_bbox、方位/距离）
   ros2 topic echo /follow/status
   ```
