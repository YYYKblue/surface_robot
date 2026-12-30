# F1 激光雷达与 GNSS 建图

## 选择建图模式

App 新图默认室内。直接运行 `lidar_mapping.launch.py` 且省略模式时使用 `legacy`，默认启用 RTK，关闭 WT102。室内外模式会覆盖这两个开关。

| App 新建地图 | 位置与航向 | 巡游地图 | 起始参数 |
|---|---|---|---|
| 室内封闭水域 | PAVO2 匹配墙面，WT102 辅助角度预测，关闭 RTK 融合 | 原始激光栅格的已知空闲区 | 栅格 0.05 m，主线间距 0.80 m |
| 室外开阔水域 | 岸边配准后使用千寻 RTK 固定解估计位置，用雷达匹配和 WT102 估计船头方向 | 水域栅格中的实测和推定空闲区 | 栅格 0.20 m，无回波半径 3 m，主线间距 4 m |

### 在 App 中建图

1. 在“建图与选图”选择环境。室外先检查千寻差分和 GGA 固定解，确认雷达有真实岸线回波，选择栅格和推定半径，再点“开始建图”。从有拐角、立柱或相邻两段岸线的地方开始，避开只有一条漫长直线的位置。
2. 船尽量静止 3–5 秒，让 WT102 估计剩余零偏。室外查看“陀螺已校准”，随后沿岸缓慢移动约 5–10 m。以“地理参考已建立”、固定解有效、连续航向有效、水域图已写入为准。未配准时继续沿有稳定回波的岸线移动。**不要直接驶入湖心。**
3. 室内直接沿池壁和拐角缓慢探索。室内无卫星信号不影响启动，若雷达也失去可匹配的结构，单独的陀螺无法维持位置。
4. 室外沿岸记录已知边界，再手动平行往返补齐湖心，检查各条带之间是否相连。App 中蓝灰色表示实测空闲，青色表示推定空闲，深色为未知。初到另一段岸线时放慢速度，给激光图足够的重复观测。水域图画出障碍时，普通激光图可能还没有积累到占用阈值。定期回到有稳定特征的岸边，检查地图有无重影、航向是否一致，再继续下一片区域。
5. “保存快照”后可继续探索，“保存并结束”成功后退出。两者都支持在湖心已取得有效位姿并已有水域观测时保存。先预览再决定是否补图。断流期间走过的路径可能留下缺口，需重新经过。

建图时的手动航线间距与之后的巡游间距分别设置。推定半径为 3 m 时，可先按约 4 m 间距补图，检查条带是否相连。推定空闲区仍可能存在细绳、低矮物、遮挡或水下障碍。巡游按地图规划，没有实时避障和净空检查。

### 命令行调试

加载[实机环境](../../DEPLOY_NANO.md#6-nano检查安装结果)，确认雷达驱动已运行，避免与 App 建图会话或已运行的定位进程冲突。检查扫描频率、时间戳、帧名与有效回波，再从以下三个入口中任选一个。

```bash
ros2 run f1_mapping_bringup scan_check --samples 100
# 室内
ros2 launch f1_mapping_bringup lidar_mapping.launch.py water_mode:=indoor
# 室外，先确认 RTK 和差分服务
ros2 launch f1_mapping_bringup lidar_mapping.launch.py water_mode:=outdoor resolution:=0.20 no_echo_radius_m:=3
# 纯雷达对照，可加 use_rviz:=true
ros2 launch f1_mapping_bringup lidar_mapping.launch.py use_rtk:=false
```

入口启动 Cartographer、栅格地图节点及雷达平面安装 TF；雷达驱动由项目内 [`f1_lidar_driver`](../f1_lidar_driver/README.md) 独立运行，默认由 `pavo2-scan.service` 管理。构建依赖会包含驱动，建图入口不会重复启动它。
默认输出 `map -> odom -> base_link -> pavo2s_frame`，默认栅格分辨率为 0.05 m。
安装参数由 `config/lidar_planar.yaml` 提供；z/roll/pitch=0 是二维建模约定，
实际雷达须基本水平，机器人运动须基本位于平面内。

## 参数

| 参数 | 默认值 / 作用 |
| --- | --- |
| `scan_topic` | `/pavo2_scan` |
| `configuration_directory` | 本包的 `config/` |
| `water_mode` | `indoor` 启用雷达和 WT102，`outdoor` 再启用固定解和独立水域图。默认 `legacy` 沿用原有开关 |
| `no_echo_radius_m` | 室外默认 3 m，范围 0.1–30 m，至少一个栅格 |
| `use_rtk` | 旧模式默认 `true`，设为 `false` 可做纯雷达对照 |
| `configuration_basename` | 自动选择 `indoor_mapping.lua`、`rtk_mapping.lua` 或 `pavo2_2d.lua`，也可指定自定义配置 |
| `lidar_extrinsics_file` | 本包的 `config/lidar_planar.yaml` |
| `publish_lidar_tf` | `true`；已有安装 TF 时设为 `false` |
| `resolution` | `0.05`，输出栅格的米/格 |
| `use_sim_time` | `false`；重放录包且提供 `/clock` 时设为 `true` |
| `use_rviz` | `false` |
| `rviz_config` | 本包的 `rviz/mapping.rviz` |

```bash
ros2 launch f1_mapping_bringup lidar_mapping.launch.py --show-args
```

## 无回波区域

普通扫描 `/pavo2_scan` 中无效束不进入 Cartographer，原始 `/map` 保留真实岸线。仅 `water_mode:=outdoor` 另订阅 `/pavo2_scan/water`。完成岸边配准、固定解和航向有效时，连续两帧同方向原始无回波在指定半径内推定空闲。失效束、扫描缺失和已知占用背后不补画。真实回波从雷达安装位置沿射线更新实测空闲，重复接触记录为占用。独立 `/f1/water_map` 支持室外巡游。已保存的旧图保持原样。

## 保存与重载

室内外模式使用 App “保存快照”或“保存并结束”，确保写入模式和配套文件。

同名文件必须一起保留。主地图为 `.pbstream`、`.yaml`、`.pgm`。室外额外保存 `.water.yaml`、`.water.pgm`、`.water.meta.json`，可另有 `.track.json` 记录实时航迹。主 YAML 记录模式。水域层使用同一次快照优化后的地理变换，单独记录原点、尺寸和观测参数。重载时检查几何、像素和地理参考。勿将不同快照拼成同一组。任务、定位和预览传入原地图路径。

室外在 `/f1/water_map` 上区分未知、实测空闲、推定空闲、占用，栅格值依次为 -1、0、10、100，对应 PGM 像素 205、254、230、0。出现容量告警时先保存可用快照，再按更粗分辨率或分区重建。重新使用地图时按[定位步骤](../f1_localization/README.md#在-app-中重定位)初始化，然后[预览巡游](../f1_area_patrol/README.md)。

### 纯雷达快照

保持纯雷达建图运行，在 Nano 另一个加载相同环境的终端依次执行。下列手动导出只生成普通图，不能生成室外水域配套文件。

```bash
mkdir -p /home/nvidia/surface_ws/maps
mapping_snapshot="/home/nvidia/surface_ws/maps/lidar_$(date +%Y%m%d_%H%M%S)"
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '${mapping_snapshot}.pbstream', include_unfinished_submaps: true}"
ls -lh "${mapping_snapshot}.pbstream"
```

确认响应中的 `status.code` 为 `0`，且 `.pbstream` 文件存在、大小非零，再继续。
保存路径由 Nano 上的 Cartographer 写入，因此这里使用 Nano 的绝对路径。
此操作包含当前未完成的子图，不结束轨迹，保存后仍可继续建图。

```bash
ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
  -pbstream_filename "${mapping_snapshot}.pbstream" \
  -map_filestem "${mapping_snapshot}" \
  -resolution 0.05
ls -lh "${mapping_snapshot}.pbstream" "${mapping_snapshot}.pgm" "${mapping_snapshot}.yaml"
```

## RTK 位置融合

驱动在 `/f1/rtk/fix` 发布 ANT1 的 WGS84 位置。建图和定位读取 `/f1/rtk/raw` 中的 GGA，仅接收质量码 4 的固定解。至少 5 颗卫星，HDOP 在 (0, 3]。过滤超过 0.5 秒、历元重复和跳变观测。连续三个合格位置后，`/f1/rtk/position_constraint` 最高 10 Hz，后端位姿图最高 2 Hz。失去固定解时发送 `/f1/rtk/position_lost`，中断则依靠时效判断。

`base_link → gnss_ant1` 的平移为 x = −0.191 m、y = +0.213 m。Cartographer 以 ANT1 为跟踪原点，船体姿态来自雷达扫描匹配。后端平移权重默认 0.5，旋转权重为零。千寻差分可提高 GGA 定位质量。硬件配置和质量判定见 [RTK 驱动](../f1_rtk_driver/README.md)。

新地图用首个采纳的 GGA 定义局部东、北坐标原点，再用同一时刻的天线雷达轨迹和 GGA 轨迹配准坐标系。默认两条轨迹均需达到 1 m 均方根展布，配准残差不超过 0.45 m。原地静止通常只有雷达建图，移动并满足条件后才开始写位置约束。配准得到的是场地坐标变换。船转向时仍由雷达估计船头方向。[融合参数](config/gnss_fusion.yaml)

```bash
ros2 topic echo --once /f1/rtk/position_constraint
ros2 topic echo --once /landmark_poses_list
ros2 bag record -o lidar_gga /pavo2_scan /f1/rtk/raw /f1/rtk/fix /f1/rtk/status /f1/rtk/corrections
```

第一条命令检查已筛选的位置，第二条可查看完成配准的地理原点标记。正常保存地图会将地理参考和轨迹存入同一份 `.pbstream`，栅格由子图导出。重放时播放扫描和原始 GGA，使用 `use_sim_time:=true` 和 rosbag 的 `--clock`。纯雷达对照可传 `use_rtk:=false`。[固定地图定位](../f1_localization/README.md)

## WT102 航向辅助

先加载工作空间，确保 PAVO2 雷达和 RTK 驱动运行。启用后默认打开板载 UART 并接收 WT102 的 Z 轴角速度。GGA 仍只约束天线水平位置。下列命令用于独立建图和录制输入，分两个终端执行。

```bash
ros2 launch f1_mapping_bringup lidar_mapping.launch.py water_mode:=outdoor resolution:=0.20 no_echo_radius_m:=3.0
ros2 bag record -o wt102_survey /pavo2_scan /pavo2_scan/water /f1/rtk/raw /f1/wt102/sample /tf_static
```

新模式均自动使用 WT102。旧模式可选 `use_wt102_heading:=true`，默认关闭。已有独立采集节点时加 `start_wt102_driver:=false`，串口默认 `wt102_port:=/dev/ttyTHS1`。固定地图定位按已保存的模式自动恢复，默认等待操作者设置初始位姿。

**从岸边驶向开阔水面**

1. 在有稳定回波的位置静置约 3–5 秒，观察 `gyro_calibrated` 校准状态，再沿岸缓慢移动数米。等 App 显示“地理参考已建立”，检查 `/f1/survey/status` 的 `registered`、`position_fresh`、`heading_valid` 和 `water_updating`。未配准时仍可积累岸边扫描。
2. 弱匹配或超过 0.15 s 没有新的可靠匹配时，`source=gnss_imu` 表示固定解提供位置，最近一次航向参考和连续 WT102 Z 角速度积分提供朝向。位置最多沿用 0.5 s，速度预测最多 0.2 s。室外水域图依据实际扫描继续更新，App 单独绘制航迹。
3. 回波恢复时，前端用同一船位和航向投影真实回波。有附近岸线时进行扫描匹配，新岸线从估计位置开始写入。首次落点带有 GNSS 和积分误差。相隔较远的岸段会切换局部子图，以限制 Nano 上单个子图的尺寸。
4. GGA 过期或航向积分不可用且无回波时，状态为 `unavailable`，航迹在这里分段。GGA 恢复且航向连续时可接着定位。WT102 重连、样本时间倒退或间隔超过 50 ms 会切断积分。丢失航向后，需要有可识别的岸线重新匹配，固定地图也可重新给定初始位姿。WT102 不能独立确定真北，船有横漂时仍按船体转动更新航向。

WT102 对扫描间的短时外推使用 2 s 样本缓存，末端最多外推 20 ms。湖心保留同一连续数据流内的累计角与岸边参考，航段可以超过缓存长度。水平安装时，船体横摇、纵摇和陀螺零偏会影响航向。可把静置测得的 Z 角速度均值填入 `gnss_fusion.yaml` 的 `wt102_bias_rad_s`，单位 rad/s。只启用 WT102、关闭 RTK 时，仅使用短时角度预测。

本包在 ROS 2 Cartographer 2.0.9004 的静态库上编译匹配版本的外推器、二维前端和子图插入代码。对应上游文件和内部头文件保留 Apache 2.0 许可证。其他 Cartographer 版本可运行标准模式。[上游源码](https://github.com/ros2/cartographer/tree/1489fc933b6e0b1da936ca08af462abe559dd02e/cartographer/mapping)

复现室外模式时播放四个输入话题。使用仿真时钟不会启动串口驱动。安装 TF 由建图入口发布。

```bash
ros2 launch f1_mapping_bringup lidar_mapping.launch.py use_sim_time:=true water_mode:=outdoor resolution:=0.20
ros2 bag play wt102_survey --clock 100 --topics /pavo2_scan /pavo2_scan/water /f1/rtk/raw /f1/wt102/sample
```

对比同一已知转角、回到起点时的朝向，以及往返岸线的重影宽度。现场接线、单独串口采集和测量类型见[WT102 驱动](../f1_wt102_driver/README.md)。

## 验证边界

本机可进行配置包构建、启动参数检查和现有离线测试。
`f1_localization/test/test_lake_crossing.py` 使用合成 GGA、WT102 与雷达扫描运行完整建图、导出和固定地图重载。实船精度须用现场实测航向与岸线验证。
