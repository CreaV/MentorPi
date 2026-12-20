# Agent Handoff

- 更新时间：2026-12-20
- 当前任务：将已在实机验证的双摄、雷达串口、Fast DDS 修复及 Foxglove 布局纳入 `main`，提交主题 `fix(bringup): persist verified dual-camera and DDS configuration`。本地提交，未要求推送；Pi 仍以 `ecd0451` 为 HEAD，已部署下述修复的等效配置，后续有需要再同步 Git。SSH `pi@raspberrypi5`，名称解析失败时 `ssh -o HostKeyAlias=raspberrypi5 pi@192.168.8.116`。

## 已验证状态及本次入库

- 用户重新排布 USB 走线后，实机枚举：单目直连 USB2 `2-2`，STM32 `2-1`；Gemini 2 经 5000M USB3 Hub `5-1.2`，雷达经其 USB2 Hub `4-1.4`，手柄 `4-2`。未确认实际电源规格或连接拓扑。重新启动后的观察窗无 USB 过流、掉线或 Gemini watchdog 恢复。
- `src/mentorpi_bringup/launch/mono_camera.launch.py`：ROS Jazzy 不接受列表内嵌 `ParameterValue`，改用 `OpaqueFunction` 解析整数数组；实测 icSpring `32e6:9005` 仅支持 YUYV，默认改 YUYV，ROS 输出 BGR8。`/dev/mono_cam` udev 已生效，`v4l2_camera` 已安装，独立内参 YAML 尚未标定。
- `src/mentorpi_bringup/launch/base.launch.py`：雷达由硬编码 `/dev/ttyUSB0` 改稳定 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`，避免 USB 重枚举变 `/dev/ttyUSB1` 后无 `/scan`。两个源文件同步 Pi 并 `colcon build --packages-select mentorpi_bringup` 成功；`tf2_echo base_link laser_frame` 正常。
- DDS：同一现场 12s 默认传输订阅两相机、雷达、IMU 全部为 0，临时 UDPv4 订阅单目 raw/压缩各 68 条、雷达 115 条，说明默认共享内存路径异常。Pi 的 systemd drop-in `10-mono-camera.conf` 启用 `with_mono_cam:=true`，`20-dds-udp.conf` 设置 `Environment=FASTDDS_BUILTIN_TRANSPORTS=UDPv4`；最终服务 18:07:59 重启并成功。此次把等效设置写入 `scripts/mentorpi-remote.service`，`scripts/install-systemd.sh` 原有安装路径即可复制生产配置。CLI launch 的可选 mono 默认仍为 false，生产 systemd 默认 true。已有实机 drop-in 与新 unit 配置一致，无需为本次提交再次重启实际服务。
- 25s 并发 UDPv4 订阅实测 Gemini JPEG 14.84Hz、单目 JPEG 6.32Hz、depth raw 15.08Hz、scan 10.12Hz、IMU 50.08Hz。18:09:41 服务 active、NRestarts=0、PMIC 5.0853V、throttled=0x0，无最终启动后新增内核过流/USB 断开/reset 或 watchdog recovery。双摄短时验证通过，长时稳定性、单目低于配置 15fps 原因和 SLAM/跟随高负载未验证。
- Foxglove 3.8.0 已登录并连接 `ws://192.168.8.116:8765`，个人布局保存，只显示双 JPEG `/camera/color/image_raw/compressed`、`/mono_cam/image_raw/compressed`，关闭重复 color raw、IR、depth raw 图像面板，保留 3D/IMU 等。实际两个画面同屏。仓库 `src/mentorpi_supervisor/foxglove_layout/mentorpi.json` 的现有远控布局也将原始深度预览替换为单目 JPEG，其他控件保留。`docs/person_following.md` 更新实机格式、常驻和 DDS 配置。
- 本次校验：两个 launch 文件 Python 编译、布局 JSON 解析、安装脚本 bash 语法、Git diff whitespace 检查。当前 live unit 等效配置已在 Pi 实测，本次仅入库，无新的真机重启或构建。若需要配置回退，需同时处理 Pi 上的 drop-in 与仓库 unit。

## 其他已定位问题

- 2026-12-20 ROS 上午反复重启：`apt-daily-upgrade.service` 09:36:18–11:31:06，`/var/log/unattended-upgrades/unattended-upgrades-dpkg.log` 明确 35 条 `systemctl restart ... mentorpi-remote.service`，原因 Ubuntu needrestart 自动更新库后重启服务。此前 33 次 Gemini USB reset 与服务重启对应。用户只要求定因，未改更新策略；若需预防可定向在 `/etc/needrestart/conf.d/` 设 `override_rc` 排除该服务的自动重启并安排维护窗口。开机 NTP 时钟跳变触发 `mentorpi-clockguard` 属既有保护。
- 旧走线双摄曾产生真实 USB over-current，hub、雷达、STM32、相机、手柄反复掉线；用户重新排布后当前测试正常。5A EEPROM 与 USB 高电流模式配置不能证明电源供给能力；电源线/充电宝实际接法仍待用户确认。彩色 `compressedDepth` 不符合输入语义，Foxglove zstd 曾显示红叉。`/cmd_vel` 按需发布，空闲无消息正常。

## 前次任务与延续

- `ecd0451` 已包含真机新手柄映射、云台方向、单目 udev ID、v2 双摄支架；`b58272f` 主动视觉人体跟随。用户暂不装 SO-101。跟随实车验证待完成，见 `docs/person_following.md`；先核查 ONNX 模型/onnxruntime、底盘架空验证、再实际试跑。手柄前次 `045e:028e` 本次 USB `2563:0575`，需验证映射。
- 双摄 v2 支架 CAD/STL/URDF 已入库；之前 Python 编译、XML、geometry clearance 与跟随核心 10 个单元测试通过。卡尺复核并打印待办。
- 标定权威值：wheelbase/track 0.1528/0.1575、wheel_diameter 0.0636、gyro_scale_z 0.9930；camera_joint xyz 0.1017 0.0137 0.0535，rpy -0.0171 -0.1196 0.0323，2026-07-24 RMS 9.6mm；laser_joint 原直装 xyz -0.012242 0 0.092501，双摄模式位置以 xacro 为准；IMU xyz 0 0 0.05 仍为估计。
- 其他待办：`origin/feat/3d-mapping-p0` (`b5cc4bb`) 未合入；纯视觉路线见 `docs/vision_mapping_roadmap.md`；3D 重扫、IMU Part 2、SO-101 暂缓与相机型号见 `TODO.md §4.7`；AIRE 经 rosbridge `:9090` 对接 motion。

## 工作树

- 用户自有且保留：`.gitignore`、`src/mentorpi_description/meshes/.DS_Store`、未跟踪 `src/mentorpi_description/meshes/mecanum/powercable.stl`。本次提交仅双摄/雷达 launch、systemd unit、Foxglove 布局、跟随文档与本交接，不包含这些文件。
