# Agent Handoff

- 更新时间：2026-12-16
- 分支：`main`（HEAD `b58272f` 已推；v2 支架 CAD/STL/URDF + 2026-12-16 真机实测标定与新手柄映射在工作树，待提交并部署 Pi 5）
- 运行环境：macOS 工作机（Python 3.14 + `numpy`）+ 直连 Pi 5 实机（`ssh pi@raspberrypi5`，`eth0: 192.168.8.116` / `wlan0: 192.168.8.117`）

本文是整个仓库唯一的滚动会话交接。下一次 agent 先读本文，结束时重写覆盖。

## 本会话（2026-12-16）：Pi 5 真机全套体检 + 云台标定 + 单目调焦 + 新手柄映射
- **全车硬件在线**：Gemini 2（USB3 `5000M`，深度有效点 95.4%）、MS200 雷达（`/scan` 10 Hz，435/450 有效点，360° 无盲区）、STM32（`/dev/ttyACM0`，电池 7.72 V，IMU 正常）、原装单目（`icSpring 32e6:9005`，调焦后清晰度从 14 → **1018.3**）。
- **云台 PWM 1/2 对调并实测标定方向**：
  - `yaw` 90°→125° = 向左转 → `gimbal_yaw_sign = +1.0`
  - `pitch` 90°→65° = 抬头（90°→125° = 低头）→ `gimbal_pitch_sign = +1.0`
  - 已同步写入 `base_node.py`、`controller.py`、`follower_node.py`、`follow_params.yaml`（同时修复了 `base_node.py` 开机无串口时热插拔重连后 `_recv_thread` 未启动的 bug），单目 udev 规则 `scripts/99-mentorpi-cameras.rules` 已填入实测 ID `32e6:9005`。
- **新无线手柄实测映射（Xbox 360 X-Input 模式 `045e:028e`，8 轴 11 键）**：
  - `axes[0]`=LX (+左)，`axes[1]`=LY (+前)，`axes[2]`=LT，`axes[3]`=RX (+左)，`axes[4]`=RY (+上)，`axes[5]`=RT (空闲为 +1.0)，`buttons[4]`=LB，`buttons[5]`=RB。
  - 已更新 `src/mentorpi_teleop/mentorpi_teleop/teleop_node.py`（全部轴号/键号参数化，默认切为实测 Xbox360 映射 + 正确云台方向）及 `follower_node.py` `_joy_cb`（避开空闲 +1.0 的扳机轴 `axes[5]`）。
- **Pi 5 当前状态与待办**：Pi 5 尚在旧分支 `feat/voice-vla-extensions`（`0846f7e`），且旧版 `teleop_node` 当前处于 `max_linear_vel=0.0` / `max_angular_vel=0.0` 安全锁定态。下一步：提交推送本地改动 → Pi 5 切 `main` 拉取 + 安装 `99-mentorpi-cameras.rules` + 安装 `ros-jazzy-v4l2-camera` / `onnxruntime` + `colcon build` + 重启 `mentorpi-remote` 实测手柄遥控与主动跟随。
- 开始和结束前均检查 Git 状态。已有双摄支架、URDF、跟随配置/代码与文档改动按前次 agent 工作保留；`.gitignore`、`.DS_Store`、`powercable.stl` 按前次交接认定为用户自有。没有暂存、覆盖或回退这些文件。
- 雷达核查无剩余工作。其他任务继续以下待办；若继续支架工作，先检查当前源和 Git diff，再做卡尺复核与打印/部署验证。

## 前次任务待续：双摄共存机制 + 主动视觉人体跟随（`mentorpi_follow`）

### 目标与用户确认事实
- 痛点：直装 Gemini 2 视场角小（标定内参推算 63.4°×49.7°）、机位低（离地 ~10.4 cm），跟人易丢。
- 用户确认：
  1. 单目摄像头和 2-DOF PWM 舵机云台为 MentorPi 原装配套件；
  2. **暂不安装 SO-101 机械臂**；
  3. 需新建人体跟随包，并同时解决双摄共存（支架 + Topic/TF/驱动）与跟随算法架构。

### 已完成的改动
1. **双摄共存基础设施（不破坏现有 Gemini 2 / SLAM / 标定链路）**：
   - `src/mentorpi_base/mentorpi_base/base_node.py`：新增 `/gimbal/joint_states`（20Hz，基于下发指令角估测）和可热更新参数 `gimbal_duration_ms`（默认 60ms）、`gimbal_{yaw,pitch}_{center_deg,sign}`。
   - `src/mentorpi_description/urdf/mecanum.xacro`：新增 `with_mono_cam:=false` 分支（雷达上方跨桥 + `gimbal_yaw_joint` / `gimbal_pitch_joint` + `mono_cam_optical_frame`）。默认关闭，Gemini 2 外参未动。
   - `src/mentorpi_bringup/launch/mono_camera.launch.py`（新）：基于 `v4l2_camera` 启动 `/mono_cam/*`（`MJPG` 640×480@15fps），绑定 `/dev/mono_cam` 避免与 Gemini 2 抢 `/dev/video0`。
   - `src/mentorpi_bringup/launch/base.launch.py`：新增 `with_mono_cam`、`mono_cam_device` 参数；`joint_state_publisher` 配置 `source_list: ['/gimbal/joint_states']` 合并轮子与云台关节。
   - `src/mentorpi_bringup/launch/follow.launch.py`（新）：`follow` 模式专用 launch（默认按需起单目驱动 + 检测 + 跟随节点）。
   - `src/mentorpi_supervisor/mentorpi_supervisor/supervisor_node.py` & `launch/remote.launch.py` & `web/{index.html,app.js}`：加入 `follow` 模式、防重复拉起单目驱动的 `mono_cam_in_base` 透传、lazy 2Hz `/viewer/mono_compressed` 预览节流、手机端 Follow 按钮。
   - `scripts/99-mentorpi-cameras.rules`（新）：绑定原装单目到 `/dev/mono_cam` 的 udev 模板。
2. **双摄同时安装支架 CAD（v2 互换布局：云台前置下方 + 雷达架高后移）**：
   - `mechanical/printable/dual_cam_lidar_mount.py`（新，`build123d` 参数化源）已导出 `.step` / `stl/dual_cam_lidar_mount.stl`（9,368 三角面，`98×74×94.5 mm`，体积 `88.74 cm³`，40% PETG 约 66.6 g）及快照 `snapshots/dual_cam_lidar_mount_iso.png`，并同步至 `src/mentorpi_description/meshes/accessories/dual_cam_lidar_mount.stl`、`mecanum.xacro`、`mentorpi_mono_cam{,.viewer}.urdf`、`follow_params.yaml`（`lidar_offset_x_m: -0.052`）。
   - 几何结果：云台在 `x=-5, z=62.5 mm`（±90°+ 水平、±45° 俯仰，前向 180°+ 零遮挡），雷达在 `x=-52, laser_frame z=187 mm`（离地 237.5 mm，**360° 零遮挡**），Gemini 2 原位不动。
   - `mechanical/measurements/check_gimbal_bridge_clearance.py`：已更新并 PASS。
3. **新建 `mentorpi_follow` 包 + 消息 + 架构文档**：
   - `src/mentorpi_msgs/msg/{PersonDetection,PersonDetectionArray}.msg` + `CMakeLists.txt` / `package.xml`（加入 `std_msgs` 依赖）。
   - `src/mentorpi_follow/`（新包）：
     - `types.py` / `range_fusion.py`（三级测距：正前方 Gemini 2 深度 ROI → 全向 360° 雷达人腿聚类剔除宽墙 → 单目框高兜底）
     - `tracker.py`（`odom` 系常速卡尔曼滤波 + 躯干 16-bin HSV Bhattacharyya 轻量 ReID + `IDLE/ACQUIRING/TRACKING/COASTING/SEARCHING/LOST` 状态机）
     - `controller.py`（云台死区增量 PD + 车身角速度前馈 `-wz·dt` + 丢失方向扫视 + 麦轮余弦门控跟随 + 不对称前侧障碍微横移）
     - `detectors.py`（`onnx_yolo` 优先 + OpenCV `hog` 零权重兜底 + 躯干 HSV 直方图提取）
     - `detector_node.py`（可跑 Pi 5 或 4070S）+ `follower_node.py`（Pi 本地 20Hz 闭环，支持 `/joy` 立即接管、`/follow/enable`、`/follow/reset`、`/follow/status`）
     - `config/follow_params.yaml`、`test/test_follow_core.py`
   - `docs/person_following.md`（新）：完整架构、双摄共存与 Pi 5 上车验证文档。

### 已执行的验证（与未执行的验证）
- **已通过**：
  - `python3 -m py_compile` 覆盖全部 18 个新增/修改 Python 文件：PASS。
  - `xml.etree.ElementTree.parse` 校验 `mecanum.xacro`、`mentorpi_msgs/package.xml`、`mentorpi_follow/package.xml`：PASS。
  - `uv run --python 3.12 --with build123d python mechanical/printable/gimbal_over_lidar_bridge.py`：成功导出真实 `mechanical/printable/gimbal_over_lidar_bridge.step` 与 `stl/gimbal_over_lidar_bridge.stl`（8,276 三角面，尺寸 `95.0×74.0×55.5 mm`，体积 `58.10 cm³`，40% PETG 约 43.6 g），并同步至 `src/mentorpi_description/meshes/accessories/gimbal_over_lidar_bridge.stl` 与 `mecanum.xacro`；渲染并复核 `mechanical/printable/snapshots/gimbal_over_lidar_bridge_iso.png`（复核中顺手修复了外侧两颗 M4 孔被立柱遮挡、以及 M3 槽间壁厚过薄两个问题）。
  - `python3 mechanical/measurements/check_gimbal_bridge_clearance.py`（真 STL 几何校验）：PASS — 后立柱距雷达后缘 **15.96 mm**，加强筋底距雷达顶面 **10.50 mm**，前向雷达遮挡 **0.00°**，后立柱仅在正后方 ±28.3°~±40.5° 各占 12.2°，支架前端距 Gemini 2 光心后退 **78.7 mm**（零视野遮挡），单目镜头离地高度升至 **~207.5 mm**。
  - `python3 -m unittest -v src/mentorpi_follow/test/test_follow_core.py`：10/10 PASS。
- **未执行（受限于本机环境）**：
  - 未在 ROS 2 Jazzy / Pi 5 上执行 `colcon build`、`ros2 launch`、真机云台方向实测和 USB 枚举实测。

### 剩余事项与下一步
1. **卡尺复核 + 切片打印**：核对原装 2-DOF 云台底座 M3 孔距（当前预留 28 mm / 42 mm 双组 M3 长圆槽），如需微调改 `GIMBAL_MOUNT_DX/DY` 后重跑 `uv` 导出命令；打印后提交本次新生成的 STEP/STL/snapshot 与 `mecanum.xacro` 更新。
2. **Pi 5 部署与验证**（详单见 `docs/person_following.md §4`）：
   - 装 `ros-jazzy-v4l2-camera`、`onnxruntime`，导出并放置 `~/models/yolo11n.onnx`；
   - 查 `ls -l /dev/v4l/by-id/` 配 `scripts/99-mentorpi-cameras.rules` 生成 `/dev/mono_cam`（单目插 Pi USB 2.0 口）；
   - `colcon build` 上述 6 个包；
   - 架空车轮验证 `gimbal_yaw_sign` / `gimbal_pitch_sign` 方向正确后再落地试跑。

### 工作树状态（注意区分用户自有脏文件）
- **用户自有，严禁覆盖/回退/误提交**：
  - `M .gitignore`（追加了 `.DS_Store`）
  - `M src/mentorpi_description/meshes/.DS_Store`
  - `?? src/mentorpi_description/meshes/mecanum/powercable.stl`

---

## 其他并行任务线与权威标定值（保留供续接）

### 当前标定状态（权威值）
| 项 | 值 | 来源 |
|---|---|---|
| wheelbase / track_width（有效值） | 0.1528 / 0.1575 | 2026-07-16 对墙旋转标定 |
| wheel_diameter | 0.0636 | 2026-07-05 卷尺 |
| gyro_scale_z | 0.9930 | 2026-07-16 |
| `camera_joint` | `xyz 0.1017 0.0137 0.0535 / rpy -0.0171 -0.1196 0.0323` | 2026-07-24 AprilTag 手眼，RMS 9.6mm，已部署 Pi |
| `laser_joint` | `xyz -0.012242 0 0.092501` | 直装恢复值，扫描面离地 143.001mm |
| `imu_joint` | `xyz -0.054 0 0.05` | 估计值，Part 2 标定未做 |

### 既有遗留任务线（本会话未触及）
- **3D 建图 P0 & 纯视觉 roadmap**：`origin/feat/3d-mapping-p0` 分支（`b5cc4bb`）有未合入的 3D 建图加固与 `camera_imu` 开关；入口 `docs/vision_mapping_roadmap.md`。
- **3D 地图重扫 / IMU Part 2 / SO-101 暂缓项 / 相机型号引用（`TODO.md §4.7`）**：状态不变。
- **Pi 连接与部署**：`pi@192.168.8.117`，部署 = pull + `colcon build` + `sudo systemctl restart mentorpi-remote`。
- **AIRE 配对仓库**（`/media/luo/Game/data/code/AIRE`）：经 rosbridge `:9090` 调 `mentorpi_motion`。
