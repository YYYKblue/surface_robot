# surface_ws 水面清洗机器人

本仓库包含机器人 A 的 Nano 控制系统和 Windows 双机器人操作台。机器人 A 通过 F103 控制水面运动，通过独立 H7 服务控制水下设备。机器人 B 的上位机有[独立使用说明](operator_app/operator_app_189/README.md)，本仓库的 [Nano 部署指南](DEPLOY_NANO.md)适用于 A。

## 从哪里开始

1. **首次部署**。按部署指南在 Nano 上构建 11 个 ROS 2 Humble 包，检查雷达、串口、服务和输出许可。只在可信局域网内开放控制端口。
2. **连接操作台**。在 Windows 的 `operator_app` 目录运行 `python main.py`，选择机器人并核对 IP。首次使用先[安装依赖](operator_app/README.md#命令行启动)。离线演示用 `python main.py --mock`。
3. **建图或载入地图**。在“建图与选图”中选择室内或室外，按[建图步骤](src/f1_mapping_bringup/README.md)保存快照。已有图直接选择主地图。
4. **重定位**。在“自动任务”中开始定位，发布船体中心和船头方向。根据[定位状态](src/f1_localization/README.md)确认所选任务就绪。
5. **选择任务**。巡游先预览航线和接入点。清洗先核对墙段、起点、墙距和输出设置。任务中断后检查原因，人工暂停可在条件满足时继续，取消会清除断点。

| 任务 | 适用地图与起步方式 |
|---|---|
| [矩形四边清洗](src/f1_pool_cleaning/README.md) | 单一封闭矩形池，选择起始边，按边检查清洗覆盖 |
| [开放多段直墙清洗](src/f1_l_cleaning/README.md) | 连续墙链，从起始位置向后执行，清洗整链应从首边入口附近开始 |
| [水域弓字巡游](src/f1_area_patrol/README.md) | 仅在连通水域内规划，从最近航点向剩余航程较长的一侧行驶。预览无法确认现场净空 |

## 项目结构

| 目录 / 功能包 | 职责 |
|---|---|
| [`f1_interfaces`](src/f1_interfaces/README.md) | 统一执行器、控制状态、墙观测、目标边和 RTK 消息与服务 |
| [`f1_nano_bridge`](src/f1_nano_bridge/README.md) | F103 串口协议、CTRL/ACK、控制租约、超时保护和 IMU 遥测 |
| [`f1_lidar_driver`](src/f1_lidar_driver/README.md) | PAVO2 驱动与 SDK、雷达参数、独立启动及开机服务模板 |
| [`f1_rtk_driver`](src/f1_rtk_driver/README.md) | 独立读取 WTRTK-982，发布主天线位置 `/f1/rtk/fix`、质量状态及串口原文 |
| [`f1_wt102_driver`](src/f1_wt102_driver/README.md) | Nano 板载 UART 采集 WT102 相对航向和 Z 轴角速度 |
| [`f1_mapping_bringup`](src/f1_mapping_bringup/README.md) | Cartographer 2D 雷达与 GNSS 辅助建图、静态雷达 TF 和扫描检查 |
| [`f1_localization`](src/f1_localization/README.md) | 固定地图定位、初始位姿、轨迹管理和定位就绪门控 |
| [`f1_pool_cleaning`](src/f1_pool_cleaning/README.md) | 墙感知、简单动作靠近、沿墙控制、矩形四边任务及覆盖记录 |
| [`f1_l_cleaning`](src/f1_l_cleaning/README.md) | 开放多段直墙路线，复用右转并支持前行出墙端、左移、左转 |
| [`f1_area_patrol`](src/f1_area_patrol/README.md) | 已知水域弓字形巡游、地图航线预览、按航迹带宽统计覆盖 |
| [`f1_operator_gateway`](src/f1_operator_gateway/README.md) | 水面 WebSocket 网关（8765）、任务管理与[水质采集](src/f1_operator_gateway/README.md#水质采集) |
| [`under_control/`](under_control/README.md) | 独立水下 H7 网关、会话与 RS485 桥（8766），由 systemd 托管，不依赖 ROS |
| [`operator_app/`](operator_app/README.md) | Qt 操作员界面，包含建图/选图、底图、实时位姿、实际轨迹、手动输入和任务按钮 |
| `maps/` | 主地图三件套、室外配套 `.water.*` 和可选 `.track.json`。地图被 Git 忽略，日常同步保留 Nano 地图，首次部署或更新地图时按同名整组传输 |

## 数据与控制链路

```text
PAVO2 驱动 → /pavo2_scan → Cartographer → /map、map → base_link TF
                 │                            │
                 └──────────┬─────────────────┘
                            ▼
                  墙感知 + 定位门控 + 清洗控制器
                            │ /f1/* 租约与执行器命令
                            ▼
Qt App ←→ WebSocket :8765 ←→ 网关 → f1_nano_bridge ←→ F103
   └───←→ WebSocket :8766 ←→ under_control ←→ USB-RS485 ←→ H7
```

水面使用 W/A/S/D，水下使用方向键，两条连接分别显示状态。水质经水面网关上报。App 受管入口负责切换建图和定位，复用独立雷达和 RTK 服务。手动调试前先排除重复的串口读者、网关和 Cartographer 实例。

地图、固件目录 `under/`、诊断记录及构建产物不受当前 Git 跟踪。请单独保存地图和现场配置。

## 构建

以下为 PC 开发工作空间的 ROS 符号链接构建示例，在工作空间根目录执行。Nano 已使用复制安装，应按[完整部署指南](DEPLOY_NANO.md#5-nano编译)构建，不直接套用下面的 `--symlink-install`。`under_control` 不由 colcon 构建或测试，使用独立的 Python 依赖与 systemd 启动流程，见[水下服务说明](under_control/README.md)。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --base-paths src --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
colcon list --base-paths src --names-only
```

## 离线验证

构建完成后，在单独测试终端加载 ROS 和工作空间环境：

```bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=173
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PWD/src/f1_operator_gateway/test/cyclonedds_localhost.xml"
colcon test --base-paths src --executor sequential --return-code-on-test-failure
colcon test-result --verbose
```

完整测试需要本地 `under/F103firmware` 或设置 `F1_FIRMWARE_DIR`。Nano 使用[精简部署测试](DEPLOY_NANO.md#7-nano离线测试)。[Qt 测试](operator_app/README.md#开发验证)和[水下测试](under_control/README.md#验证)单独执行。测试结束后关闭隔离终端，避免实机通信沿用 localhost 配置。
