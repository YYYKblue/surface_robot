# surface_ws：水面清洗机器人 ROS 2 工作空间

2026-11-16：清洗速度已改为 App 0–100 滑条，由控制器映射为 0–50 挡。已同步 Nano 并编译四个相关包，Nano 无硬件验证 267 项通过，运行网关已提供 `cleaning_speed_v1`。Windows 使用源码命令行启动，本次未生成 exe。部署时设备连接情况和验证边界见[清洗速度部署记录](docs/pool_cleaning/DEVELOPMENT_AND_ACCEPTANCE.md#2026-11-16-nano-部署验证)。

2026-11-12：Windows App 新增水下 H7 的独立箭头控制，可与水面 W/A/S/D 同时操作。Nano 水下服务使用 `:8766`、USB 转 RS485，不依赖 ROS；水面链路保持 `:8765`。部署、协议和双机操作见 [under_control](under_control/README.md)。

人工暂停续跑、取消及地图删除／卸载的接口和使用边界见[功能说明](docs/TASK_PAUSE_AND_MAP_MANAGEMENT.md)。

2026-12-15 新增[室内外水域建图、重定位和长边弓字巡游](docs/WATER_MAPPING_AND_PATROL.md)。目标环境为 Ubuntu 22.04 / ROS 2 Humble，机器人端运行于 ARM64 Nano，操作员端为无需安装 ROS 的 Qt App。

F103 控制链现对接仓库内 `under/F103firmware` 的协议 v3：手动主电机输出支持整数 0–100，Windows App 提供滑条、数值输入和快捷值，反馈区分设定值、固件报告值与目标 PWM；RC 原始通道独立用于诊断。旧固件协议会明确阻止控制。新标度 25% 为 PWM 偏移 100 μs，旧 25 档为 125 μs；自主清洗的纠偏、靠近和换边保留新 25% 输出，沿墙前进辅助由 App 0–100 设置映射为 0–50 输出，实际效果需实船验证。接口包、桥接、网关、依赖节点和 Windows App 应一起升级，见[协议与迁移](src/f1_nano_bridge/README.md#f103-v3-连续输出2026-11-11)。

项目包含 PAVO2 雷达与 GNSS 辅助建图、固定地图定位、F103 串口控制、矩形四边清洗、开放多段直墙清洗和 WebSocket 操作员网关。历史配置加载修复基线为 `9db6798`。已记录的软件回归、现场反馈及后续验收项见[开发与验收记录](docs/pool_cleaning/DEVELOPMENT_AND_ACCEPTANCE.md#7-测试和证据要求)；历史基本测试反馈不代表新增左转换边或本次v3输出已完成实船验收。

当前实机雷达为 **PAVO2-LS-50HC（360°）**。2026-11-11 用户完成换装并确认安装外参不变；提供的扫描检查为约 50.35 Hz、4500 点/帧、0.08°/点，随后反馈建图、定位和矩形清洗效果良好。详细数据与记录边界见[雷达换装记录](src/f1_lidar_driver/README.md#当前设备与换装记录2026-11-11)。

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
| [`f1_area_patrol`](src/f1_area_patrol/README.md) | 已知水域弓字形巡游、地图航线预览、实际带宽覆盖统计 |
| [`f1_operator_gateway`](src/f1_operator_gateway/README.md) | 水面 App 的 WebSocket 手动控制、任务服务和遥测入口（8765） |
| [`under_control/`](under_control/README.md) | 独立水下 H7 网关、会话与 RS485 桥（8766），由 systemd 托管，不依赖 ROS |
| [`operator_app/`](operator_app/README.md) | Qt 操作员界面，包含建图/选图、底图、实时位姿、实际轨迹、手动输入和任务按钮 |
| `maps/` | 主地图三件套、室外配套 `.water.*` 和可选 `.track.json`。地图被 Git 忽略，日常同步保留 Nano 地图，首次部署或更新地图时按同名整组传输 |
| `docs/`、`tools/` | 开发验收、历史试验记录和离线路线示意工具 |

仓库共有十一个 ROS 功能包，另有独立的 `under_control/` Python 服务。PAVO2 驱动与 SDK 已迁入 `f1_lidar_driver`；本地固件源码位于 `under/F103firmware`、`under/black/H7_under` 与 `under/blue/H7_under_blue`。`under/` 和地图目录被 Git 忽略，重新克隆后需另行准备；本页测试使用当前 PC 本地固件副本。Nano 双机部署同步 `src/`、`under_control/`、文档和工具，不需要 Windows App 或固件工程，命令见 [Nano 部署指南](DEPLOY_NANO.md#3-pc把源码和文档传到-nano)。Nano 编译与旧雷达服务迁移流程见[驱动说明](src/f1_lidar_driver/README.md)。旧 ZMQ 网关和旧 UI 协议已移除。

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

同一 App 可同时操作水面 W/A/S/D 与水下箭头；两条连接和控制状态独立。水下 ←/→ 为左转/右转；顶部“两台手动停止”仅撤销两台手动输出，不取消水面自动任务。H7 不接入时 `under-control.service` 常驻等待，接入后自动发现并停止握手，重连不恢复旧运动。2026-11-12 已在 Nano 启用新服务并禁用旧 H7 桥，当时 H7 缺席，实机动作尚未验收，见[部署记录](docs/UNDER_CONTROL_NANO_DEPLOYMENT.md)。

App 新建时选择室内或室外。室内依靠激光雷达与 WT102。室外从岸边完成配准，单天线 RTK 只接收固定解位置，雷达匹配和 WT102 共同维持航向。健康扫描中的连续无回波在限定距离内计为推定空闲，位于独立水域层。加载已建地图后手工指定船中心和船头方向。湖心只需巡游定位就绪，沿墙清洗仍须雷达匹配就绪。建图与固定地图定位应择一运行，避免重复发布地图和 TF。

| 任务 | 启动入口 | 任务接口 | 示例地图 |
|---|---|---|---|
| 矩形四边 | `f1_pool_cleaning pool_bringup.launch.py` | `/pool_cleaning/*` | `lidar_20261021_145054.pbstream` |
| 开放多段直墙 | `f1_l_cleaning l_bringup.launch.py` | `/l_cleaning/*` | `lidar_20261026_170703.pbstream` |

**使用默认配置时，换地图只需换地图路径。** 两个入口的地图输入统一为 `map:=`（`.pbstream`，或同目录同名 `.yaml`），并需配齐同名 `.pbstream/.yaml/.pgm`：

- 池尺寸、朝向、四边边界和开放多段路线由地图自动推导，不再写进 YAML；
- 定位门限使用地图实际空闲水域的范围，不再使用手写矩形；
- 推导失败、地图不是单一封闭池（矩形任务）或不含有效开放直墙链（开放任务）时启动即报错，不会退回旧地图的数值。

用 `ros2 run f1_pool_cleaning map_profile <地图> --json` 查看各段和转角；开放任务默认选择最长连续墙链，其他独立墙链可通过 `route_chain_index` 配置选择，不自动转场。船体尺寸、刷盘几何和清洗策略（目标墙距、停车距离、边距）仍按船配置，不随地图变化。

控制器会将推导结果作为参数默认值；现场 YAML 中显式填写的几何参数仍可覆盖它们。因此更换地图时应检查自定义配置是否残留旧 `boundary_xy`、`route_xy` 或池尺寸。地图推导在读取这些覆盖参数前执行，手工填路线不能绕过不支持的地图校验。

矩形任务包含四条边；开放任务采用多段墙链，不构造首尾闭合墙。示例地图默认提取阶梯三条短边加原大 L，共五条边。默认用船体左侧射线选择墙，锁定最近投影点，以旋转、前后移动和侧移进入合理起始范围，再复用旧版沿墙控制。靠近不做路径搜索或环境碰撞检查。矩形绕行后只补齐起始边前段；开放任务从选中位置到链尾停，不返回、不补洗；要清洗整条链，应从首边入口附近启动。路线完成与覆盖记录分别报告。两种任务都保持墙在船左侧，共享 `/f1/*` 硬件接口；同一机器人仅运行一套 bridge 和定位，网关只允许一个清洗任务活动。组合入口可以让当前地图支持的控制器同时待命。

App 的受管入口支持无地图待机、雷达与 GNSS 辅助建图、命名保存、地图列表/预览/加载/卸载/删除；地图保存到 Nano 工作空间 `maps/`，空名称使用时间戳。App 支持“开放多边清洗”／“矩形清洗”／“水域弓字形巡游”选择、地图初始位姿发布、启动条件和完成结果显示。推荐使用[网关组合入口](src/f1_operator_gateway/README.md)启动一套共享定位和当前地图支持的任务；独立开放任务 bringup 使用网关 `localization_prefix:=/l_cleaning`，不再重映射任务接口。App 的 `manual_stop`、断线和输入超时只停止网关持有的手动会话；自动任务应使用自己的 `pause` / `resume` / `cancel` 服务。

受管模式下，`rectangle_config` / `l_config` 留空会加载各清洗包的默认 YAML。标准配置中两个控制器都使用 `map → base_link` TF 并要求定位就绪；App 的共享定位正常不代表每个控制器已取得有效位姿。2026-11-09 已修复空参数导致 YAML 被跳过的问题并在 Nano 验证，操作者随后反馈“目前测试正常”。参数核对与排查见[定位正常但开放任务不能启动](DEPLOY_NANO.md#定位正常但开放任务不能启动)，具体证据范围见[修复验证记录](src/f1_operator_gateway/README.md#控制器配置加载修复验证2026-11-09)。

当前沿墙默认中心墙距为 **32–36 cm**、目标 **33 cm**，滚刷与第五路侧推幅度均为 **50%**。默认沿墙前进依靠滚刷，四主电机作航向纠偏。Windows App 的“清洗速度”滑条在任务开始前选择 **0–100**，Nano 控制器按 **`(value + 1) // 2`** 映射为 **0–50** 挡：50 对应原提速输出 25，100 对应输出 50，默认 0 关闭辅助。稳定沿墙且船中心沿墙方向距当前墙端大于 **80 cm** 时，四电推以所选映射值、BOTH 辅助前进；进入 80 cm 内（含边界）后本墙段不再提速，纠偏仍保留。运行中及暂停时不能调整，控制器重启/重新加载地图后恢复 0。纠偏、靠近和换边仍使用原有 25 输出，滑条数值不表示实测船速。本次 Windows 更新使用源码命令行启动，不打包 exe，见 [App 启动说明](operator_app/README.md#命令行启动)。船中心距当前墙端 **40 cm** 时关刷并进入换边，末段结束任务。沿墙任务画面只绘制实际轨迹，显示精简不改变这些控制参数。具体规则见[清洗控制说明](src/f1_pool_cleaning/README.md)。

App 的[诊断日志](operator_app/README.md#诊断日志)保留最近 2000 条记录并支持导出，网关暂存最近 50 条停止/桥状态事件供重连补读。开机服务先等待校时，允许稳定的离线本地时间回退；运行中时钟故障触发停机、重启至无地图待机，不恢复旧任务，详见[服务部署](DEPLOY_NANO.md#app-建图选图与开机服务)。

固定地图定位现在由独立的 [`f1_localization`](src/f1_localization/README.md) 提供。可单独构建 `--packages-up-to f1_localization`，并使用 `ros2 launch f1_localization localization.launch.py map:=...` 启动；矩形和大 L 的原 bringup 命令保持不变。旧 `f1_pool_cleaning/pool_localization.launch.py` 保留为转发入口。首次升级需按[定位拆包升级](DEPLOY_NANO.md#定位拆包升级)清理旧安装残留。

## 构建

以下为 PC 开发工作空间的 ROS 符号链接构建示例，在工作空间根目录执行。Nano 已使用复制安装，应按[完整部署指南](DEPLOY_NANO.md#5-nano编译)构建，不直接套用下面的 `--symlink-install`。`under_control` 不由 colcon 构建或测试，使用独立的 Python 依赖与 systemd 启动流程，见[水下服务说明](under_control/README.md)。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
colcon list --names-only
```

按需构建可使用 `--packages-up-to f1_l_cleaning f1_operator_gateway`，当前依赖关系下会覆盖十一个包。网关为完整部署声明了雷达驱动、bridge、定位及清洗包的运行依赖，`--packages-up-to f1_operator_gateway` 会一并构建这些依赖。独立 RTK 采集使用 `--packages-up-to f1_rtk_driver` 构建统一接口与驱动两个包。

## 启动入口

Nano 执行以下 ROS 命令的终端先加载同一环境；水下独立服务无需加载 ROS：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/surface_ws/install/local_setup.bash
export ROS_DOMAIN_ID=33
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

雷达由独立服务常驻运行；迁移后的服务使用本仓库 `f1_lidar_driver`，切换说明见[驱动部署](src/f1_lidar_driver/README.md#nano-由操作者切换现有开机服务)。没有服务实例时可单独执行 `ros2 launch f1_lidar_driver lidar.launch.py`，不要重复启动。

Nano 通过 `pavo2-scan.service` 和 `f1-rtk.service` 开机采集，App 受管建图与固定地图定位默认接收有效 GNSS 约束。所有地图通过 App 或 RViz 设置初始位姿。[Nano 服务与串口检查](DEPLOY_NANO.md#独立-rtk-部署) · [融合与录包验收](src/f1_mapping_bringup/README.md#rtk-位置融合)

确认驱动已发布 `/pavo2_scan` 后建图：

```bash
ros2 run f1_mapping_bringup scan_check --samples 100
ros2 launch f1_mapping_bringup lidar_mapping.launch.py
```

已有匹配地图时，选择一种清洗任务启动。下面均为预览模式，不启用串口和硬件输出；`start_rviz:=true` 需要图形桌面。

```bash
# 矩形任务；map:= 指向本次要用的地图，其余参数由地图推导。
ros2 launch f1_pool_cleaning pool_bringup.launch.py \
  map:=/home/nvidia/surface_ws/maps/lidar_20261021_145054.pbstream \
  start_rviz:=true
```

```bash
# 大 L 任务；与上面的矩形入口择一运行。
ros2 launch f1_l_cleaning l_bringup.launch.py \
  map:=/home/nvidia/surface_ws/maps/lidar_20261026_170703.pbstream \
  start_rviz:=true
```

定位就绪后，在另一个已加载环境的终端手动启动；大 L 将下列 `/pool_cleaning/` 换成 `/l_cleaning/`：

```bash
ros2 topic echo /pool_cleaning/localization_status --once
ros2 service call /pool_cleaning/start std_srvs/srv/Trigger '{}'
ros2 topic echo /pool_cleaning/status --once --full-length
ros2 service call /pool_cleaning/pause std_srvs/srv/Trigger '{}'
ros2 service call /pool_cleaning/cancel std_srvs/srv/Trigger '{}'
```

需要实际输出时，核对现场硬件配置后，在所选 bringup 命令加入 `output_enabled:=true`。若复用已有 bridge，加 `start_bridge:=false` 并在该 bridge 自身配置硬件许可。`pool_nano` 快捷脚本和仓库的 `f1-operator.service` 模板默认开启输出许可，与上述 launch 的默认预览行为不同；允许输出不等于自动开始任务。

日常由 App 建图和选图，使用新的无地图受管入口（与其他完整 bringup 择一运行）：

```bash
ros2 launch f1_operator_gateway operator_system.launch.py \
  workspace_root:=/home/nvidia/surface_ws bind_address:=0.0.0.0
```

该入口常驻 bridge 和网关，按 App 操作互斥切换建图与固定地图定位/清洗；默认硬件输出关闭，雷达复用现有常驻驱动。开机服务模板及部署见 [App 建图选图与开机服务](DEPLOY_NANO.md#app-建图选图与开机服务)。

已有节点只需单独连接 App 时，在另一终端运行网关：

```bash
ros2 launch f1_operator_gateway operator_gateway.launch.py bind_address:=0.0.0.0
```

默认监听 `127.0.0.1:8765`；跨机时监听 `0.0.0.0`，App 连接 Nano 的实际 IP。入口当前无认证，使用可信局域网。上述单独网关入口不启动其他节点；新增 `operator_bringup.launch.py map:=...` 可启动一套共享定位、bridge 和当前地图支持的清洗任务（雷达仍需另行启动）。Windows 安装与启动见 [App 文档](operator_app/README.md)。

## 离线验证

构建完成后，在单独测试终端加载 ROS 和工作空间环境：

```bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=173
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PWD/src/f1_operator_gateway/test/cyclonedds_localhost.xml"
colcon test --executor sequential --return-code-on-test-failure
colcon test-result --verbose
```

上述完整测试命令在 PC 工作空间根目录执行；Nano 精简部署请使用[排除固件依赖的测试命令](DEPLOY_NANO.md#7-nano离线测试)。固件测试默认使用 `under/F103firmware` 的真实 C 源码，`F1_FIRMWARE_DIR` 可覆盖目录。DDS 配置只用于本机测试，避免本地大消息分片接收问题；不要用于实机跨主机通信。完整环境见[部署指南](DEPLOY_NANO.md#7-nano离线测试)。Qt App 测试另见 [App 开发验证](operator_app/README.md#开发验证)，不在 colcon 测试中。测试后关闭隔离测试终端；实机终端使用前述运行环境。

本地测试与预览不能证明实船清洗效果。带地图自动任务在本次路线执行结束后进入 `COMPLETE`；`coverage_complete` 单独表示要求接触区间的缺口是否满足容差，存在缺口也不追加补洗；覆盖记录统计左刷接触中心线轨迹，不能直接当作池底面积覆盖率。

## 文档导航

| 目的 | 文档 |
|---|---|
| 代码职责、入口选择、参数与状态流 | [项目架构与代码导读](docs/ARCHITECTURE.md) |
| Nano 首次部署、依赖和故障处理 | [DEPLOY_NANO.md](DEPLOY_NANO.md) |
| 清洗速度映射、当前 Nano 部署和验证结果 | [2026-11-16 部署记录](docs/pool_cleaning/DEVELOPMENT_AND_ACCEPTANCE.md#2026-11-16-nano-部署验证) |
| 水下 H7 协议、双机按键、可缺席自启动 | [under_control README](under_control/README.md) |
| 水下 Nano 部署状态、验证边界与旧桥回退 | [2026-11-12 部署记录](docs/UNDER_CONTROL_NANO_DEPLOYMENT.md) |
| 日常建图、扫描检查、保存地图 | [START_LIDAR.md](START_LIDAR.md) |
| 矩形清洗部署与实船验收 | [DEPLOY_TEST_NANO.md](src/f1_pool_cleaning/DEPLOY_TEST_NANO.md) |
| 大 L 路线、参数与操作 | [f1_l_cleaning README](src/f1_l_cleaning/README.md) |
| 清洗状态机、开发阶段和验收标准 | [流程图](docs/pool_cleaning/WALL_CLEANING_FLOW.md)、[开发与验收](docs/pool_cleaning/DEVELOPMENT_AND_ACCEPTANCE.md) |
| 历史工作空间与清洗包升级 | [工作空间迁移](WORKSPACE_MIGRATION.md)、[清洗包迁移](src/f1_pool_cleaning/MIGRATION.md) |
| 历史设计和单边试验 | [长墙设计](docs/long_wall_plan/DESIGN.md)、[2026-10-23 验证](docs/single_side_trial/VALIDATION_20261023.md) |

历史记录保留当时参数与结论；当前启动以各包 README、launch 和 YAML 为准。`tools/preview_long_wall_route.py` 是历史矩形长墙方案的离线示意工具，不生成当前大 L 控制路线。
