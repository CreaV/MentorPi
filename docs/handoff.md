# Agent Handoff

- 更新时间：2026-11-23
- 分支：`main`（基于 `037972f` 提交本会话改动）
- 运行环境：macOS 工作机（Python 3.14 + `numpy`，**无 ROS 2、无 `build123d`、无 Pi 硬件**）

本文是整个仓库唯一的滚动会话交接。下一次 agent 先读本文，结束时重写覆盖。

## 本会话（2026-11-23）：双摄共存机制 + 主动视觉人体跟随（`mentorpi_follow`）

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
2. **双摄同时安装支架 CAD（雷达上方悬臂跨桥）**：
   - `mechanical/printable/gimbal_over_lidar_bridge.py`（新，`build123d` 参数化源）：固定在顶板后方已确认的 4 个 M4 通孔（`x=-61mm, y=±8/±24mm`），平台顶面 `z=113mm`（加强筋底 `z=103mm`），Gemini 2 原位不动、前向雷达 0° 遮挡。云台底座 M3 孔距为暂定值（带长圆槽），打印前需卡尺复核。
   - `mechanical/measurements/check_gimbal_bridge_clearance.py`（新）：纯 Python/numpy 对真 STL 的几何校验脚本。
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
  - `python3 mechanical/measurements/check_gimbal_bridge_clearance.py`（真 STL 几何校验）：PASS — 后立柱距雷达后缘 **15.96 mm**，加强筋底距雷达顶面 **10.50 mm**，前向雷达遮挡 **0.00°**，后立柱仅在正后方 ±18.2°~±31.3° 各占 13.1°，支架前端距 Gemini 2 光心后退 **78.7 mm**（零视野遮挡），单目镜头离地高度升至 **~207.5 mm**。
  - `python3 -m unittest -v src/mentorpi_follow/test/test_follow_core.py`：10/10 PASS（涵盖三级测距、车身旋转下 `odom` 跟踪稳定、多人穿行 ReID 防切人、状态机转换、云台伺服限位、搜索扫视、侧向避障、丢失安全停车）。
- **未执行（受限于本机环境）**：
  - 未在有 `build123d` 的机器上导出 `gimbal_over_lidar_bridge.step/.stl` 及生成渲染截图；
  - 未在 ROS 2 Jazzy / Pi 5 上执行 `colcon build`、`ros2 launch`、真机云台方向实测和 USB 枚举实测。

### 剩余事项与下一步
1. **卡尺复核 + 导出打印支架**：在 dev 机量原装 2-DOF 云台底座 M3 孔距，确认/微调 `mechanical/printable/gimbal_over_lidar_bridge.py` 顶部 `GIMBAL_MOUNT_DX/DY`，用 `build123d` 导出 STEP/STL 并 3D 打印。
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
