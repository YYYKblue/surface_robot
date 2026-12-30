# f1_localization：固定地图定位

从 `f1_pool_cleaning` 拆出的独立定位包。负责加载 Cartographer 冻结地图、发布栅格地图、处理初始位姿、管理纯定位轨迹，以及检查定位是否可供任务使用。本包不依赖清洗包或 bridge，不发布执行器命令，也不申请控制租约。

## 在 App 中重定位

1. 选择同名主地图，点“使用此地图”，再到“自动任务”点“开始定位”。在已建水域内给出船体中心和船头方向并发布。室内尽量在可辨认的拐角附近初始化。
2. 室外可以在已经覆盖的湖心初始化。固定解能修正大致的平移误差，船头尽量指准。单天线只测位置，WT102 只能累计转角，静止或横漂时无法从位置恢复真实船头。若起始朝向偏差过大，重新给位姿或到可靠岸线重新匹配。
3. 观察位置与朝向是否随实船连续变化。室外“可巡游”可以先于清洗就绪。室内巡游和沿墙清洗都需要可靠扫描。仅有卫星位置和角速度时不开放沿墙清洗。

## 独立构建与启动

下面为 PC 开发工作空间的符号链接安装示例。Nano 沿用复制安装，构建方式见 [Nano 编译步骤](../../DEPLOY_NANO.md#5-nano编译)；两种方式不要在同一已有构建目录中直接混用。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to f1_localization \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/local_setup.bash
ros2 launch f1_localization localization.launch.py \
  map:=/path/to/reference.pbstream start_rviz:=true
```

本包构建依赖包括接口、雷达驱动、RTK 驱动、WT102 驱动和建图配置包。定位入口不会重复启动 PAVO2，默认输入 `/pavo2_scan`。

`map:=` 接受主 `.pbstream` 或配套 `.yaml` 路径，也支持 `load_state_filename:=`。请一起同步同名 `.pbstream`、`.yaml`、`.pgm`。室外图还需全部 `.water.*` 文件。重载校验文件几何、地理原点和冻结状态内的配准变换。参见[水域地图保存](../f1_mapping_bringup/README.md#保存与重载)和[巡游规划](../f1_area_patrol/README.md)。

加载地图后，通过 App 或 RViz 的 `2D Pose Estimate` 给出船中心和船头朝向。定位管理器将初始位姿换算到活动轨迹的跟踪原点。雷达扫描与冻结地图匹配，任务从 `map → base_link` 取得船体位姿。

新室内图自动使用雷达与 WT102，关闭 RTK。新室外图自动启用 WT102 和 RTK，仅融合 GGA 质量码 4 的位置。室外栅格显示沿用保存时的分辨率。旧图按启动参数工作，无地理参考时可在人工初始化后沿岸移动配准。清洗仍需通过轨迹、TF、扫描、范围、跳变、扫描与地图重合和稳定性检查。旧图纯雷达对照可传 `use_rtk:=false`。[GNSS 输入和保存步骤](../f1_mapping_bringup/README.md#rtk-位置融合)

在有地理参考的湖区地图上，可执行下列命令，启动后在 App 或 RViz 给出船体中心与船首方向。

```bash
ros2 launch f1_localization localization.launch.py map:=/绝对路径/湖区.pbstream use_wt102_heading:=true
ros2 topic echo /f1/survey/status
```

室外在全无回波的位置也可从人工指定的船头方向开始推算。`localization_status` 的 `patrol_ready`、`patrol_state`、`patrol_reason` 独立表示巡游就绪度。先确认当前轨迹和位姿有效、稳定且处于水域空闲格，再要求有配准固定解与连续航向或可靠的雷达匹配。仅有 RTK + IMU 时，清洗 `ready` 和 `localization_ready` 仍为假。重连陀螺后如无岸线可重新发布初始位姿。已有独立串口驱动时加 `start_wt102_driver:=false`。

可在加载前检查地理参考。第一行 `reference` 是参考轨迹首节点，第二行是原点经纬度及其地图变换。支持新地图的 `f1_gga_v2:` 和旧地图的 `f1_enu_v1:` 标记。

```bash
ros2 run f1_localization read_gnss_reference /path/to/reference.pbstream 0
```

## 接口与清洗任务接入

本轮保持原有节点名称 `pool_localization`、`pool_localization_manager`，以兼容现有参数文件和监控脚本。接口默认也保持不变：

| 接口 | 用途 |
|---|---|
| `/initialpose` | RViz 初始位姿输入 |
| `/pool_cleaning/set_initial_pose` | `f1_interfaces/SetInitialPose`，服务方式设置初始位姿 |
| `/pool_cleaning/relocalize` | `std_srvs/Trigger`，结束当前定位轨迹并等待新的初始位姿 |
| `/pool_cleaning/localization_status` | `std_msgs/String`，JSON 定位状态及诊断 |
| `/pool_cleaning/localization_ready` | `std_msgs/Bool`，定位就绪；保留 transient-local QoS |
| `/map`、TF | 栅格地图和 `map → odom → base_link`，供任务与显示使用 |
| `/f1/water_map` | 室外图的独立水域栅格，Transient Local，供显示与巡游使用 |

为大 L 独立启动定位时加 `cleaning_prefix:=l_cleaning`，会将上表中四个 `/pool_cleaning/*` 接口重映射到 `/l_cleaning/*`；`/initialpose`、`/map` 和 TF 不变。这个参数仅控制接口映射，不决定定位算法或任务路线。

```bash
ros2 launch f1_localization localization.launch.py \
  map:=/path/to/reference.pbstream cleaning_prefix:=l_cleaning
# 另一终端加载同一环境后复用定位：
ros2 launch f1_l_cleaning l_bringup.launch.py \
  map:=/path/to/reference.pbstream start_localization:=false
```

矩形与大 L 的 bringup 已直接 include 本包，无需改变原任务启动命令。新增网关 `operator_bringup.launch.py` 将共享定位接口统一映射至 `/f1_localization/*`，两个任务通过 `localization_status_topic` 消费同一状态；定位状态包含规范化地图路径标识 `map_id`，用于核对任务地图。定位与任务必须使用同一张地图；同一机器人只运行一套 Cartographer/定位管理器。建图与固定地图定位择一运行。

常用参数：`scan_topic`、`reference_trajectory_id`、`localization_config`、`publish_lidar_tf`、`lidar_extrinsics_file`、`start_rviz`、`rviz_config`。已有雷达静态 TF 时设置 `publish_lidar_tf:=false`。`localization_config` 中的节点选择器仍使用 `pool_localization_manager`。雷达外参复用 `f1_mapping_bringup` 的配置，不会启动建图。

清洗控制器仍负责检查定位状态的新鲜度和就绪条件，并在定位失效时关闭运动、暂停任务；定位包不负责停止执行器。

## 静止初始化调优

`config/localization.lua` 缩短静止时的节点生成间隔和后端优化间隔，改善发布初始位姿后激光迟迟不与参考地图贴合的问题：

| 参数 | 调整前 | 当前试验起点 |
|---|---|---|
| `TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds` | 继承本机 Cartographer 默认的 5.0 秒 | 0.3 秒 |
| `POSE_GRAPH.optimize_every_n_nodes` | 20 | 5 |

运动过滤限制的是子图插入和后端节点生成，不是所有前端扫描匹配。静止且扫描持续有效时，上述组合将积累节点的等待缩短到约秒级；这不是定位成功时限。匹配约束是否成功、初始位姿误差和计算积压仍会影响实际对齐时间。这两个参数在整条定位轨迹中持续生效，不会在初始化后自动恢复。

本次保留运动过滤的距离/角度阈值、扫描采样率、约束采样率及就绪门槛，便于对照效果。更频繁的节点插入和优化会增加计算负担，需在 Nano 上实测。调优不需要机器人自动转动。

在已有依赖已安装的 Nano 更新定位包时，先确认无任务和手动控制并停止拥有该定位进程的 operator 服务，再从新终端构建；这里只加载系统 ROS：

```bash
cd /home/nvidia/surface_ws
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 \
  colcon build --base-paths src --executor sequential --packages-select f1_localization \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
source install/local_setup.bash
```

验证通过后恢复 operator 服务，重新加载地图和初始位姿；独立启动的定位则重新运行原 launch。这里只说明定位包更新流程，本次清洗速度部署没有修改或重启单独的雷达服务。

launch 使用安装目录中的 Lua 配置；`localization_config:=...yaml` 只覆盖定位管理器参数，不能覆盖上述 Cartographer 参数。已有定位进程不会自动重载配置。

用同一地图、同一静止船位和相近初始位姿重复比较调整前后：记录初始位姿发布至 RViz2 激光与多个方向的地图轮廓持续贴合的耗时，同时观察 CPU、TF/扫描新鲜度和 Cartographer 队列积压。`LOCALIZATION_READY` 不能替代实际对齐检查。若负载持续过高，可逐项放宽时间阈值或优化节点间隔；恢复原行为则删除新增的时间阈值覆盖，并将优化节点间隔恢复为 20。

## 代码归属

- `localization.py`：定位门控、初始位姿校验、扫描/地图重合与地图范围参数转换。
- `localization_node.py`：ROS 接口、TF/扫描输入、Cartographer 轨迹生命周期。
- `map_io.py`：共用地图文件解析、栅格读取、最大空闲连通域及范围计算。
- `gnss_reference.py`、`src/read_gnss_reference.cpp` 读取地图的 ENU 地理参考。
- 建图包的 `src/gnss_cartographer.cpp` 把有效 ANT1 平面位置交给活动定位轨迹的后端。
- `config/localization.lua`、`localization.rviz`：纯雷达定位和显示配置。

矩形四边、大 L 路线推导继续保留在 `f1_pool_cleaning/map_profile.py`，其底层地图读取来自本包。旧 `map_profile` 的公共地图辅助函数保留导入兼容；定位包不会反向导入清洗包。

## 验证

```bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=173
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
colcon test --executor sequential --packages-select f1_localization \
  --return-code-on-test-failure
colcon test-result --test-result-base build/f1_localization --verbose
```

测试包括定位门控、地图读取、launch 组装和使用模拟服务的定位管理器。另有 `gnss_slam` 使用合成扫描和 GNSS 观测驱动真实 Cartographer，验证写入地理参考、重载后人工初始化、后端产生位置约束、传感器数据中断、人工重定位和正常退出。测试在隔离 ROS 域使用临时地图，实船定位精度需现场确认。
