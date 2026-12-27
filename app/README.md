# MentorPi Mobile Remote App (Android & iOS)

React Native + Expo（TypeScript）横屏 FPV 远程控制与状态显示客户端，面向局域网 Wi-Fi 直连树莓派 5 上常驻的 `rosbridge_websocket`（默认 `:9090`），严格兼容 **Expo Go**，同时支持本地 Xcode / EAS 编译独立安装包。

## 主要功能

- **固定横屏 FPV 驾驶舱**：支持在 **Gemini 2 主摄 / 云台单目 / 2D 激光雷达 / 2D SLAM 地图 / 3D 点云** 间切换主视口，底部支持可切换/互换画中画（副摄 / 迷你雷达 / IMU 姿态地平仪）。
- **交互式地图设点与自主导航**：
  - 2D 地图同时支持 2D 建图/定位（`/map`）与 3D 建图/定位（`/rtabmap/grid_map`）。
  - 地图工具栏提供 `浏览 / 导航 / 设点 / 初位` 四种模式：单指点击并拖出朝向箭头即可**即点即走**、保存命名地图点位（如客厅/充电点/门口，支持快捷名称标签与机器人端持久化同步）或设置 2D 定位初始位姿（`/initialpose`）。
  - 实时绘制全局规划路径（`/nav/plan`）、命名点位标记（点击即可出发/加入巡航/删除）与多点巡航路线；顶部全局悬浮条支持在任意视口下查看目标、剩余距离、ETA 并随时 `暂停/继续/跳过/取消`；急停或推摇杆自动取消导航。
- **交互式 3D 点云**：支持 360° 单指拖拽旋转、双指缩放与视角预设（透视 / 俯视 / 车后），同步叠加 360° 激光雷达环与车体坐标系；优先消费 Pi 端懒订阅降采样 `/viewer/points_3d`（或 3D SLAM `/rtabmap/cloud`），未部署 Pi 降采样节点前自动低频回退直连 `/camera/depth/points`。
- **底盘与云台控制**：
  - 左摇杆全向平移（前后/横移），右摇杆转向；三档速度（低/中/高）。
  - 双方式 2-DOF 云台控制：主视口为相机时单指拖拽调俯仰/偏航，或点击 `云台 (RB)` 将右摇杆切为云台控制；支持 `回中 (90°, 90°)`。
  - **按需发布 + 归零脉冲**：仅在触控时以 20Hz 发 `/cmd_vel`，松手 / 300ms deadman / 切后台后发 4 帧归零脉冲并静默，不与实体手柄、Follow 或运动原语抢控。
  - **急停锁定（E-Stop）**：发归零脉冲 + 调 `/motion/stop` + Follow 模式下暂停跟随，锁定摇杆直到手动解锁，**不中断正在进行的 SLAM/定位**。
- **全模式与动作控制**：切换 `idle` / `slam_2d` / `slam_3d` / `loc_2d` / `loc_3d` / `follow`、列出与选择地图、3D 增量续图（`load_all_nodes`）、2D 一键保存地图（`/slam_toolbox/serialize_map`）、Follow 暂停/恢复与重置目标、避障兜底（`obstacle_guard`）热开关、蜂鸣器寻车、定距运动原语（`/motion/primitive`）。
- **实时状态与安全可视化**：STM32 2S 锂电电压与电量（含 ≤6.6V 告警与 <5.5V 开关未开提示）、四向避障拦截红边与震动反馈、标定 `-90°` IMU 车体姿态地平仪、树莓派 5 系统与 PMIC `EXT5V_V` / `throttled` 健康面板（需 Pi 侧部署 `system_health_node`，未部署时自动降级不影响遥控）。

## 快速启动（Expo Go，推荐 Android & iOS 真机调试）

确保手机与树莓派、本机 Mac 在同一局域网 Wi-Fi 下：

```bash
cd app
npm install   # 首次运行（如尚未安装依赖）
npx expo start
```

- **iOS**：使用 iPhone 相机扫描终端二维码，通过 App Store 的 **Expo Go** 打开。
- **Android**：使用 Google Play / 官网安装的 **Expo Go** 扫描终端二维码打开。
- 打开后点击左上角连接状态（或右侧抽屉 `连接设置`），选择预设（内置 `192.168.8.117`、`192.168.8.118`、`raspberrypi5.local`）或新增机器人 IP 即可连上 `:9090`。

## 本地测试与构建校验

```bash
cd app
npm run typecheck   # TypeScript 严格类型检查
npm test            # Vitest 单元测试（协议、安全控车、IMU 姿态、2S 电池、雷达、2D PNG 编码）
```

### 独立原生打包（可选）

- **iOS（本机 Xcode）**：
  ```bash
  cd app
  npx expo prebuild --platform ios
  npx expo run:ios --device
  ```
- **Android（安装 Android SDK 或使用 EAS）**：
  ```bash
  cd app
  npx expo prebuild --platform android
  npx expo run:android
  ```

## 树莓派端节点部署（导航 + 系统健康 + 3D 点云降采样）

本仓库已新增：
- `src/mentorpi_nav`：零额外 apt 依赖的自主导航包（A* 路径规划 + 障碍物膨胀 + 动态雷达重规划 + 20Hz 麦轮跟踪 + `~/maps/waypoints.json` 点位持久化，同时兼容 `/map` 与 `/rtabmap/grid_map`）。
- `src/mentorpi_supervisor`：`system_health_node`（1Hz Pi 硬件/供电健康）与 `viewer_pointcloud_node`（懒订阅 3D 点云 160× 降采样）。

三者均默认接入 `remote.launch.py`（可用 `enable_nav:=false` / `enable_system_health:=false` / `enable_viewer_pointcloud:=false` 按需关闭）。将 `src/mentorpi_nav` 和 `src/mentorpi_supervisor` 同步到树莓派后构建并重启服务即可生效：

```bash
cd /home/pi/workdir/mentorpi/mentorpi_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select mentorpi_nav mentorpi_supervisor
sudo systemctl restart mentorpi-remote
```
