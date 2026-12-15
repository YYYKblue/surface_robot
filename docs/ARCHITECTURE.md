# 项目架构与代码导读

人工暂停续跑、取消及地图删除／卸载的接口和使用边界见[功能说明](TASK_PAUSE_AND_MAP_MANAGEMENT.md)。

水域建图、定位和巡游更新于 2026-12-15。[现场操作与观测规则](WATER_MAPPING_AND_PATROL.md) · [根 README](../README.md) · [部署指南](../DEPLOY_NANO.md)。其余历史验证记录仅说明当时的软件和现场状态。

## 1. 项目组成与依赖

项目包含 ROS 2 Humble 水面清洗系统与独立 H7 水下手动控制：同一 Nano 执行两条控制链，Windows Qt App 通过两个 WebSocket 连接同时操作两台，不需要 ROS。底层固件本地位于 `under/F103firmware`、`under/black/H7_under`、`under/blue/H7_under_blue`；`under/` 与 `maps/` 不纳入 Git，克隆后需另行准备。

| 包或目录 | 主要代码 | 职责 |
|---|---|---|
| `f1_lidar_driver` | [pavo2_scan_node.cpp](../src/f1_lidar_driver/src/pavo2_scan_node.cpp)、`vendor/pavo2_sdk/` | 连接雷达、发布扫描，不发布安装 TF |
| `f1_rtk_driver` | [串口节点](../src/f1_rtk_driver/wit_rtk/node.py) | WTRTK-982 独立采集，发布主天线位置和质量 |
| `f1_wt102_driver` | [uart.py](../src/f1_wt102_driver/f1_wt102_driver/uart.py) | 板载串口采集 WT102 角速度和相对角度 |
| `f1_mapping_bringup` | [lidar_mapping.launch.py](../src/f1_mapping_bringup/launch/lidar_mapping.launch.py)、[water_survey.cpp](../src/f1_mapping_bringup/src/water_survey.cpp) | 室内雷达与陀螺，室外固定解、雷达与陀螺，独立水域栅格和快照 |
| `f1_localization` | [localization_node.py](../src/f1_localization/f1_localization/localization_node.py)、`localization.py`、`map_io.py` | 冻结地图、初始位姿、轨迹生命周期、定位门控和栅格读取 |
| `f1_pool_cleaning` | [controller_node.py](../src/f1_pool_cleaning/f1_pool_cleaning/controller_node.py)、`autonomous.py`、`mission.py`、`map_profile.py`、`open_route.py` | 矩形任务及两类任务共用的简单靠近、沿墙、覆盖、感知实现 |
| `f1_l_cleaning` | [controller_node.py](../src/f1_l_cleaning/f1_l_cleaning/controller_node.py)、`route.py`、`topics.py` | 继承共享控制器，提供开放多段路线及 `/l_cleaning/*` 接口 |
| `f1_nano_bridge` | [node.py](../src/f1_nano_bridge/nano_ros_bridge/node.py)、`session.py`、`protocol.py`、`transport.py` | 控制租约、协议编解码、串口、CTRL/ACK、IMU 遥测 |
| `f1_interfaces` | `msg/`、`srv/` | 公共消息与服务定义；修改后需要重建使用方 |
| `f1_area_patrol` | [planner.py](../src/f1_area_patrol/f1_area_patrol/planner.py)、`mission.py`、`controller.py` | 固定弓字形航线、最近航点向较长一侧执行、位姿闭环执行和实走覆盖估计 |
| `f1_operator_gateway` | [node.py](../src/f1_operator_gateway/operator_gateway/node.py)、`task_control.py`、`runtime.py`、`map_store.py`、`tracks.py`、`diagnostics.py` | 手动会话、任务操作、受管进程、地图保存、轨迹遥测与诊断历史 |
| `operator_app` | [window.py](../operator_app/window.py)、`transport.py`、`map_canvas.py`、`mapping_panel.py`、`diagnostics.py` | Qt 界面、WebSocket、地图交互、建图选图与诊断日志；不持有硬件 token |
| `operator_app/underwater.py` | [underwater.py](../operator_app/underwater.py) | 独立水下连接、箭头面板、控制代次和新鲜度门控 |
| `under_control` | [server.py](../under_control/server.py)、`session.py`、`serial_worker.py`、`protocol.py` | H7 网络网关、会话与串口请求/回包；独立 Python 服务，不是 ROS 包 |

`--packages-up-to f1_localization` 构建六个仓库包，`--packages-up-to f1_operator_gateway` 构建十一个。`--packages-up-to f1_rtk_driver` 构建 `f1_interfaces` 和 RTK 驱动。雷达、RTK 各自独立启动，WT102 默认由新建图和定位会话管理。

## 2. 数据与控制流

```mermaid
flowchart LR
    RTK[WTRTK-982] -->|GGA| R[f1_rtk_driver]
    R -->|raw GGA| GNSS[ANT1 平面位置约束]
    GNSS --> SLAM
    IMU[WT102 机体 Z 角速度] --> SLAM
    L -->|/pavo2_scan/water| W[室外水域图]
    SLAM -->|配准位姿与岸线| W
    W -->|/f1/water_map| G
    W -->|保存的可巡游栅格| PTRL[弓字巡游]
    LOC -->|patrol_ready| PTRL
    PTRL -->|任务租约与命令| B
    R --> REC[ROS 订阅与录包]
    L[PAVO2 驱动] -->|/pavo2_scan| SLAM[Cartographer 建图或固定地图定位]
    L --> P[墙线感知]
    SLAM -->|位姿| N[简单动作靠近]
    SLAM -->|地图与 TF| LOC[定位管理器]
    LOC -->|定位状态| C[清洗控制器]
    P -->|WallObservation| C
    C -->|EdgeTarget| P
    N --> C
    APP[Qt App] <-->|WebSocket 8765| G[水面操作员网关]
    APP <-->|WebSocket 8766| U[under_control]
    U <-->|USB 转 RS485| H7[水下 H7 V4]
    G -->|任务服务| C
    G -->|初始位姿服务| LOC
    G -->|手动租约与命令| B[串口桥]
    C -->|任务租约与命令| B
    B <-->|CTRL / ACK / IMU| MCU[F103]
```

RTK 的 `fix` 给出主天线的 WGS84 经纬度。融合读取 `/f1/rtk/raw` 中的 GGA，限定质量码 4。前端最高 10 Hz，用位置与锚定的 WT102 航向推算湖心船位。后端通过 `FixedFramePoseData` 添加 ANT1 平移约束。建图保存地理原点和地图配准，重载后仍需手工初始化。[RTK 坐标和话题](../src/f1_rtk_driver/README.md#数据约定)

Nano 的雷达和 RTK 分别由 `pavo2-scan.service`、`f1-rtk.service` 开机采集。App 网关在待机时等待建图或选图请求，再启动对应的 Cartographer 进程。GGA 为 20 Hz 时，后端默认最多接收 2 Hz 的合格位置。所有地图均由操作者提供初始位姿。[Nano 部署与检查](../DEPLOY_NANO.md#gnss-辅助建图与定位)

桥接 IMU 遥测与 WT102 采集相互独立。当前只融合 WT102 机体 Z 角速度，使用匹配航向或人工初始航向作为参考。TF 链为 `map → odom → base_link → pavo2s_frame`，雷达静态参数来自 `f1_mapping_bringup/config/lidar_planar.yaml`。室内使用 `base_link` 跟踪，RTK 融合使用 `gnss_ant1`，历史纯雷达建图使用 `pavo2s_frame`。对外船体位姿都使用 `map → base_link`。

水下仅需要前后与转向手动控制，网关和串口桥合并在 `under_control` 进程中，无须接入 ROS 话题、地图或任务租约。`server.py` 处理 `under-operator-v1`，`session.py` 负责控制权、代次和停止握手，`serial_worker.py` 独立检查输入期限并串行完成半双工请求/回包，`protocol.py` 对接 H7 V4。App 两个 worker 独立运行；水面自动任务锁、某一连接断线或过期仅影响对应设备。全局手动停止、窗口失焦和进入文本/数值编辑会清除两台手动意图，不能取消自动任务或覆盖 H7 遥控优先权。

水下 GUI 意图、服务输入与串口反馈的新鲜度门限分别为 250 ms、250 ms 和 400 ms。H7 约每 160 ms 发出 05 单机轮询，Nano 在 75 ms 时隙内回复 06，固件主机命令看门狗为 400 ms。水面 App 的 800 ms 遥测门控不能套用于水下。各局部期限不等于任意端到端故障的统一停车时限，详细协议及验收边界见[水下服务说明](../under_control/README.md)。

2026-11-11 起桥接使用 F103 v3，主电机输出为整数 0–100，固件按方向和电机组混控，CH06=`1050+9*p`、PWM 偏移=`4*p` μs。网关/Windows 通过 `continuous_drive_percent_v1` 与动态 `drive_output.available` 表示连续输出能力；实际使能还需新鲜且兼容的 CTRL、ACK、中性握手和租约。版本不匹配进入 `INCOMPATIBLE`，恢复后重新申请，旧动作不会恢复。RC v2 原始14通道独立进入诊断，不作为 Nano 控制输入；CTRL 保留目标 PWM 与接受 ACK 的语义。新 25% 输出比旧 25 档的 PWM 偏移小。纠偏、接近和换边保持新 25% 输出；沿墙前进辅助单独使用清洗速度映射值 0–50，复用既有 F103 v3 协议。

## 3. 入口选择与进程归属

| 入口 | 启动内容 | 使用前提 |
|---|---|---|
| `f1_rtk_driver rtk.launch.py` | RTK 串口、主天线位置 | 自动识别持续输出 GGA 的 CH340，可换 USB 插口 |
| `f1_lidar_driver lidar.launch.py` | 仅雷达驱动 | 没有同一设备的常驻驱动实例 |
| `f1_mapping_bringup lidar_mapping.launch.py` | 建图、地图发布、可选安装 TF/RViz | 已有扫描，未运行固定地图定位 |
| `f1_localization localization.launch.py` | 冻结地图定位和门控 | 主地图三件套，室外还需配套水域图 |
| `f1_pool_cleaning pool_bringup.launch.py` | 定位、bridge、矩形感知与控制器 | 传入适配矩形任务的 `map:=` |
| `f1_l_cleaning l_bringup.launch.py` | 定位、bridge、L 感知与控制器 | 传入含有效开放直墙链的 `map:=` |
| `f1_operator_gateway operator_gateway.launch.py` | 仅网关 | 复用已运行的 ROS 节点 |
| `f1_operator_gateway operator_bringup.launch.py` | 共享定位、bridge、可用任务及网关 | 指定已有地图，任务能力按几何校验决定 |
| `f1_operator_gateway operator_system.launch.py` | 常驻 bridge/网关，按 App 操作启动模式子进程 | 指定绝对 `workspace_root:=`，可无地图待机 |
| `under-control.service` / `python3 -m under_control` | 独立水下网关及 H7 串口线程 | 配置独立 RS485 设备；设备可缺席，不依赖 ROS launch |

`under-control.service` 与 `f1-operator.service`、雷达服务独立。H7 缺席时服务仍监听 8766，每秒检查设备且仅在状态变化时记录日志；插入后发现并停止握手，拔插撤销旧操作。进程异常退出才由 systemd 按 `Restart=on-failure` 恢复（2 秒间隔，60 秒内最多启动 5 次）；设备缺席由进程内部等待，不依靠反复重启。安装配置与回退见[部署指南](../DEPLOY_NANO.md#水下-h7独立服务与可选设备自启动)。

清洗包的 `pool_cleaning.launch.py` / `l_cleaning.launch.py` 仅启动感知与控制器，默认配置仍需 `map:=`，并复用外部定位和 bridge。单独矩形定位前缀为 `/pool_cleaning`，单独 L 为 `/l_cleaning`，网关组合与受管入口为 `/f1_localization`。

受管入口通过 `runtime.py`、`managed_process.py` 和 `operator_mode.launch.py` 管理“待机／建图／固定地图定位与清洗”。建图和定位互斥，加载地图后重新发布初始位姿。地图导出由 `map_store.py` 保存同名 `.pbstream/.yaml/.pgm`，临时快照和日志的恢复规则见[网关说明](../src/f1_operator_gateway/README.md#地图文件与恢复)。

机器人 A 的受管网关先读取保存的地图并进入 `MAP_LOADED`。操作者点击“开始定位”后，`operator_mode.launch.py` 启动固定地图定位，等待初始位姿。定位稳定后在后台检查地图与任务参数。操作者启用某项功能时，网关单独拉起对应控制器进程组，准备就绪后可独立发起任务。bridge 和网关跨阶段常驻。

同一机器人仅启动一套 bridge 和地图/定位发布链。默认 launch 的 `output_enabled=false`；`pool_nano` 快捷脚本默认传 `true`，仓库 `f1-operator.service` 模板也设置 `F1_OUTPUT_ENABLED=true`。预览时要在使用的入口明确核对该值。所有入口均等待操作请求，不会仅因启动就自动清洗。

服务模板通过 `wait-operator-clock.py --offline-after 20` 先等 NTP；未同步时再要求合理本地日期和新的 5 秒稳定窗口。运行中桥接检测时钟故障后撤销租约、尽力发中性帧并以 75 退出；受管 launch 关闭，systemd 重新检查时间后启动至无地图待机。该恢复不沿用旧命令或任务，直接 launch 没有 systemd 自动恢复。完整条件与限流见[服务部署](../DEPLOY_NANO.md#app-建图选图与开机服务)。

## 4. 地图和参数如何进入控制器

1. `map_io.py` 解析地图文件、读取栅格和最大空闲连通域；定位由这些数据计算范围门控。
2. `map_profile.py` 推导矩形四边或开放直墙链（`open_route.py` 分段拟合与连接，默认最长链）；`map_profile <地图>` 可离线查看结果。
3. `PoolController._map_geometry()` 先要求对应任务的地图推导成功，再把几何值作为 ROS 参数默认值。
4. 参数 YAML 的显式几何值可以覆盖这些默认值，但不能绕过第 3 步的失败。启动文件传入的同名显式参数又会覆盖 YAML，例如 `output_enabled`、`start_policy` 和 `default_edge_id`。
5. `edge_task_enabled=true` 且传入地图时使用 `AutonomousMission`；无地图的旧任务/测试模式使用 `Mission`，必须自行提供完整几何，不能照搬默认 launch 省略地图。

默认配置不保存历史地图尺寸或 L 坐标。更换地图时更新路径并核对现场 YAML 是否残留旧覆盖；地图几何与船体、刷盘、墙距策略是不同配置来源。控制器主要参数为只读，修改后需要重启对应节点。

`operator_bringup.launch.py` 对将要启动的控制器显式解析配置：`rectangle_config` / `l_config` 为空时，分别使用已安装包中的 `config/pool_cleaning.yaml` / `config/l_cleaning.yaml`；非空路径必须是现存文件，目录或不存在的路径直接报错。此规则适用于 App 受管链和直接启动 `operator_bringup`；`localization_config` 的空值规则未变。2026-11-09 修复了受管父入口的空参数被子 launch 继承、抑制默认路径而跳过控制器 YAML 的问题，不再依赖内层 `DeclareLaunchArgument` 对空值补默认值。

标准两份控制器 YAML 均设置 `use_map_tf=true`、`require_localization_ready=true`，从 `map → base_link` 获取位姿并等待定位就绪。共享定位状态通过不等于两个控制器均可启动：各自还要求位姿源时间戳有效、不在未来，源数据年龄和距最近一次接收新位姿的时间均小于默认 `pose_max_age_sec=0.25` 秒，以及任务阶段、时钟、控制权等条件满足。因此两个任务的 `can_start` 可以不同。定位显示正常但某一任务被禁用时，应查该任务的 `start_blockers` 和实际运行参数，见[定位正常但开放任务不能启动](../DEPLOY_NANO.md#定位正常但开放任务不能启动)。此修复只纠正配置加载，不改变选墙与运动逻辑。

## 5. 自动任务和停止语义

`AutonomousMission` 负责左侧射线选墙、锁定最近投影点、关刷简单动作靠近和矩形起始边补齐；`Mission` 负责沿墙纠偏和原有相邻边后退右推/右转，以及新增前行出墙端、左移至新墙入口、左转。详细状态流见[清洗流程图](pool_cleaning/WALL_CLEANING_FLOW.md)。

默认 `left_ray` 沿船体 +y 选择第一面命中的有限墙段；公共角点按清洗方向与船头夹角选墙。无交点拒绝启动，不延长墙或回退最近墙。显式 `set_edge` 或 `start_policy=specified` 可覆盖。开始前检查定位和位姿，锁定墙及最近投影点，取得控制权后旋转、前后移动和侧移进入旧版合理起始范围，再确认墙面。没有路径搜索、足迹或雷达环境碰撞检查；控制租约、定位与通信期限仍生效。

当前墙距目标为 0.33 m，控制区间 0.32–0.36 m；刷盘与侧推默认幅度为 50%。滚刷在墙距合格且航向在 ±10° 内时推进，主电机在航向偏差超过 ±3° 时纠偏。默认清洗速度为 0；启动前可经 `set_cleaning_speed` 设置整数 0–100，控制器按 `(value + 1) // 2` 映射为四电推 0–50 的前进辅助输出，运行中及暂停时锁定。只有 `FOLLOW` 且船中心距当前墙端沿程距离大于 0.80 m 才可提速，纠偏优先，进入近端后本墙段锁定关闭，矩形补洗也检查实际结束位置。原始设置和映射输出由共享 `Mission` 持有，App 经网关调用 `SetCleaningSpeed` 服务，等待服务成功及原始值、映射值匹配的新鲜状态确认；重连按原始值还原滑条，控制器重启/换图恢复 0。旧 SetBool 接口保留 true→原始值 50、false→0 的兼容映射。`transfer_side_percent` 控制右转换边侧推，`side_percent` 用于沿墙、初始侧移及左转换边侧移。

覆盖由 `coverage.py` 和 `AutonomousMission` 统计左刷接触中心线区间，默认缺口容差 0.05 m。矩形顺时针绕行后只补齐首次有效开刷位置之前的起始边，并重叠 0.10 m；不再规划其他缺口的补洗。开放任务只执行选中位置之后到墙链末端的路线，不返回、不补洗。`COMPLETE` 表示本次路线执行结束，`coverage_complete` 和剩余缺口单独报告。

| 操作或状态 | 行为 |
|---|---|
| `pause` | `PAUSED`，关闭输出并释放任务租约；人工暂停可显式 resume，故障停机需 cancel 后重新 start |
| `stop` | 取消任务的兼容别名，进入 `CANCELLED` |
| `cancel` | `CANCELLED`，关闭输出并释放任务租约，另清除边关联与指定起始边 |
| 新的自动任务 `start` | 重新检查条件、重置进度并生成新 `run_id`，人工暂停使用 resume 延续原任务 |
| App `manual_stop` 或断线 | 停止网关手动会话；不会主动取消已运行的自动任务 |

原路径规划模块 `navigation.py` 已删除。简单靠近不执行栅格、船体/刷盘包络或扫描碰撞检查，也不检查所选墙的路径可达性；定位管理器仍检查扫描新鲜度与地图一致性，沿墙阶段仍要求有效墙观测。40 cm 停车阈值和 `STOPPED` 均不表示通过速度测量确认船体已经静止。

Windows App 仅绘制底图、实时船体位姿和实际任务轨迹。网关不再转换或上报雷达显示点，也裁剪 expected_track；控制器内部的目标计算、33 cm 目标墙距、32–36 cm 开刷范围、40 cm 停车参数及覆盖统计保持原有语义。核心遥测默认 10 Hz，实际轨迹独立最多 2 Hz 更新；受管定位底图首次加载后冻结，建图底图默认最多每 2 秒后台压缩更新一次。收发两端按类型保留最新快照，App 后台解码地图，遥测过期时隐藏实时位姿并保留历史实走轨迹。

## 6. 诊断数据的保存范围

网关 `diagnostics.py` 在内存中保留最近 50 条桥状态变化及手动停止事件，以独立 diagnostics 消息发送新增事件，hello 补发历史；App 按 `session/id` 去重并最多保留 2000 条，支持复制和导出。网关重启会清空网关历史，App 退出会丢失未导出的本地日志。受管模式子进程的持久日志另存于 `workspace_root/log/operator_runtime/<session_id>.log`，与这两类诊断历史不同。详见[App 日志说明](../operator_app/README.md#诊断日志)。

## 7. 验证和维护入口

ROS 包通过 `CMakeLists.txt` 注册 pytest/GoogleTest，使用 `colcon test` 执行；Qt 与 `under_control` 测试分别运行，不由 colcon 收集。仓库现有测试包含纯逻辑、模拟 ROS 服务、localhost DDS、WebSocket 以及合成扫描的 Cartographer 集成。水面固件测试默认读取 `under/F103firmware`，可用 `F1_FIRMWARE_DIR` 指定同版本源码，见[部署测试说明](../DEPLOY_NANO.md#7-nano离线测试)。水下测试包含 H7 C 源码离线联测和 PTY 模拟拔插，依赖本地 `under/black/H7_under`、`under/blue/H7_under_blue` 与 gcc；测试命令、跳过条件及分阶段结果见[水下验证](../under_control/README.md#验证)。

以下为可按需执行的几何与任务逻辑检查命令；本次文档更新未重新运行它们：

```bash
# 工作空间根目录，已完成构建
source /opt/ros/humble/setup.bash
source install/local_setup.bash
/usr/bin/python3 -m pytest -q --import-mode=importlib \
  src/f1_pool_cleaning/test/test_map_profile.py \
  src/f1_pool_cleaning/test/test_autonomous.py \
  src/f1_l_cleaning/test/test_route.py \
  src/f1_l_cleaning/test/test_mission.py
```

2026-11-16 清洗速度版本已在 Nano 构建接口、矩形/共享清洗、开放清洗和网关四个包，完成 267 项无硬件验证；重启后的运行网关提供 `cleaning_speed_v1`，连续 20 帧遥测为无地图、无任务、无运动授权的待机状态。当时 F103 串口缺失且雷达无新鲜数据，因此不代表实船输出验收，见[部署记录](pool_cleaning/DEVELOPMENT_AND_ACCEPTANCE.md#2026-11-16-nano-部署验证)。本地对应验证为清洗 466 项、开放任务 28 项、App 131 项通过；网关 254 项通过、1 项建图集成测试超时，修改前网关也复现该失败。

仓库保留简化接近逻辑、开放墙链扩展等不同版本的软件回归和现场反馈，见[验证记录](pool_cleaning/DEVELOPMENT_AND_ACCEPTANCE.md#7-测试和证据要求)。2026-11-08 的 489 项提速测试属于当时的布尔开关版本，不代表当前数值接口或部署状态。后续改动接口时检查消息生成与调用方；改动入口时检查参数转发、节点重复和输出默认值；改动地图/任务规则时同步更新包 README、部署步骤与验收流程。
