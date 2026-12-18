# 机器人 A 水域建图、重定位与长边弓字巡游

## 选哪种模式

| App 新建地图 | 位置与航向 | 巡游地图 | 起始参数 |
|---|---|---|---|
| 室内封闭水域 | PAVO2 匹配墙面，WT102 辅助角度预测，关闭 RTK 融合 | 原始激光栅格的已知空闲区 | 栅格 0.05 m，主线间距 0.80 m |
| 室外开阔水域 | 岸边配准后使用千寻 RTK 固定解估计位置，用雷达匹配和 WT102 估计船头方向 | 水域栅格中的实测和推定空闲区 | 栅格 0.20 m，无回波半径 3 m，主线间距 4 m |

新版 App 默认选择室内。已有地图自动恢复保存的模式。旧图不补画湖心，仍执行旧图的定位和规划流程。未指定 `water_mode` 的命令行和旧客户端保持 `legacy` 行为，位置融合默认只接收固定解。

**完整覆盖需要走过水面。** 岸边走一圈无法凭空知道湖心的情况。用户指定的无回波即附近空闲是一项作业假设。低矮物、细绳、水下物体、反光或低反射目标、雷达遮挡仍可能导致漏检。推定区可以规划，不能据此保证通航安全。巡游按已有地图规划，没有新增实时避障或船体净空检查。

## 操作顺序

### 1. 开始建图

1. 在“建图与选图”选择环境。室外先检查千寻差分和 GGA 固定解，确认雷达有真实岸线回波，选择栅格和推定半径，再点“开始建图”。从有拐角、立柱或相邻两段岸线的地方开始，避开只有一条漫长直线的位置。
2. 船尽量静止 3–5 秒，让 WT102 估计剩余零偏。室外查看“陀螺已校准”，随后沿岸缓慢移动约 5–10 m。以“地理参考已建立”、固定解有效、连续航向有效、水域图已写入为准。未配准时继续沿有稳定回波的岸线移动。**不要直接驶入湖心。**
3. 室内直接沿池壁和拐角缓慢探索。室内无卫星信号不影响启动，若雷达也失去可匹配的结构，单独的陀螺无法维持位置。
4. 室外沿岸记录已知边界，再手动平行往返补齐湖心，检查各条带之间是否相连。App 中蓝灰色表示实测空闲，青色表示推定空闲，深色为未知。初到另一段岸线时放慢速度，给激光图足够的重复观测。水域图画出障碍时，普通激光图可能还没有积累到占用阈值。定期回到有稳定特征的岸边，检查地图有无重影、航向是否一致，再继续下一片区域。
5. “保存快照”后可继续探索，“保存并结束”成功后退出。两者都支持在湖心已取得有效位姿并已有水域观测时保存。先预览再决定是否补图。断流期间走过的路径可能留下缺口，需重新经过。

| 推定半径 | 建图航线间距建议 | 理由 |
|---|---|---|
| 3 m | 约 4 m | 全圆扫描直行时理论覆盖宽 6 m，留约 2 m 重叠 |
| 5 m | 约 7–8 m | 理论覆盖宽 10 m，先现场确认该距离可接受 |

建议间距适用于全圆无遮挡、无回波稳定的区域。转弯、局部无效束和横漂会缩小重叠量。**建图行距由操作者控制**，与重载后巡游设置的主线间距互相独立。半径只影响新观测，改大半径不能修补已保存地图。

### 2. 重载和发布初始位姿

1. 选择同名主地图，点“使用此地图”，再到“自动任务”点“开始定位”。在已建水域内给出船体中心和船头方向并发布。室内尽量在可辨认的拐角附近初始化。
2. 室外可以在已经覆盖的湖心初始化。固定解能修正大致的平移误差，船头尽量指准。单天线只测位置，WT102 只能累计转角，静止或横漂时无法从位置恢复真实船头。若起始朝向偏差过大，重新给位姿或到可靠岸线重新匹配。
3. 观察位置与朝向是否随实船连续变化。室外“可巡游”可以先于清洗就绪。室内巡游和沿墙清洗都需要可靠扫描。仅有卫星位置和角速度时不开放沿墙清洗。

### 3. 预览并执行巡游

选择“水域弓字形巡游”并“启用所选功能”。调整间距后点击“更新航线”。核对蓝色虚线的长边方向、换行、岛屿绕行和接入位置，确认后才点击“开始巡游”。

- 自动比较多个候选方向。覆盖面积达到最优候选 99% 的方向中，优先平均主线长、换行少、接驳短。可在 [巡游配置](../src/f1_area_patrol/config/area_patrol.yaml) 用 `heading_deg` 手工指定方向。
- 启动时取最新船位，先找最近的规划航点，再选该点两侧剩余航程较长的一侧。要尽量执行完整弓字，请从预览的一端附近开始。在中段开始可能只走预览的一部分。
- 只在选定的连通水域内规划。未知、占用和断开的水域均不可跨越。人工暂停可继续，丢定位、失去控制权或离开区域后先检查故障，再取消并重新启动。
- 室内外巡游均使用四轮驱动。默认直行 25%，接近航段终点时减至 15%，左转和右转均为 15%。前进和转向分开执行。
- 室外到点容差最多 0.8 m，前视 1.5 m。若短段实际位移显示船正向水域外漂移，控制器提前纠偏。实际偏差由水流、风、横漂和转向能力决定。[规划与控制细节](../src/f1_area_patrol/README.md)

## 观测、地图和故障处理

| 观测 | 行为 |
|---|---|
| 有效岸边扫描 | Cartographer 产生真实岸线。足够的扫描匹配能校正航向。固定解中断时可靠匹配可接管位姿 |
| 弱回波 | 少于 12 个滤波点、少于 3 个 30° 扇区或局部支持不足时，放弃用这帧校正船位。可用的测距仍进入水域层 |
| 健康扫描中的原始无回波 | 同一角度连续两帧无回波且相隔不超过 0.10 s，按实际视场和半径推定。实测障碍及其阴影受保护 |
| 扫描停止、无效、越界、时间不匹配 | 不从缺失数据推定空闲。固定解和连续航向仍有效时可继续定位 |
| GGA 变为浮点、单点、无解或超时 | 撤销卫星位置。湖心无可靠雷达时停写水域图，巡游失去定位许可。固定解恢复后需重新满足连续样本检查 |
| WT102 重连、时间回退或样本间隔超过 50 ms | 原积分段失效。无匹配岸线时停止推算。回到可识别岸线或在固定地图重新给位姿 |
| 保存快照时回调暂时排队 | 在最多 2048 条消息、5 秒的限制内，按原始时间戳补算连续角速度。未追上当前时间时不会把滞后数据当成新位姿 |
| 地图容量告警 | 已有区域仍可尝试保存。导出范围也超限时保存会失败。先保留可用快照，改用更粗栅格或分区重建 |

GGA 仅使用 ANT1 质量码 4，同一报文还检查 UTC、至少 5 颗卫星、HDOP 在 (0, 3]、时间和跳变。连续 3 个合格样本后前端最高 10 Hz，图优化最高 2 Hz，位置有效期 0.5 s。后端不添加卫星航向约束。按实测天线偏移换算船中心。陀螺未静置校准时仍可能有连续航向，长时间无岸线时漂移风险更高。

普通 `/pavo2_scan` 保留原行为。室外新增 `/pavo2_scan/water`，原始无回波为正无穷，其他无效束为 NaN。原始 `/map` 只用于真实激光地图和匹配检查。室外 App 和巡游使用 `/f1/water_map`，RViz 可添加该主题并选择 Transient Local。水域层最多每秒发布一次，App 还会限制地图刷新频率。

| 语义 | 水域 OccupancyGrid | 水域 PGM |
|---|---:|---:|
| 未知 | -1 | 205 |
| 实测空闲 | 0 | 254 |
| 推定空闲 | 10 | 230 |
| 占用 | 100 | 0 |

同名文件必须一起保留。主地图为 `.pbstream`、`.yaml`、`.pgm`。室外额外保存 `.water.yaml`、`.water.pgm`、`.water.meta.json`，可另有 `.track.json` 记录实时航迹。主 YAML 记录模式。水域层使用同一次快照优化后的地理变换，单独记录原点、尺寸和观测参数。重载时检查几何、像素和地理参考。勿将不同快照拼成同一组。任务、定位和预览传入原地图路径。

单张水域栅格最多 16,777,216 格，单轴最多 16,384 格。0.20 m 下，500 × 240 m 的轴对齐矩形约 300 万格。要给岸线、旋转后的外接矩形和 128 格扩展块留余量。0.05 m 下同一矩形需约 4800 万格，已超限。对更大水面可选 0.25 或 0.50 m，代价是窄通道、细小岸线分辨率降低。容量上限不代表 Nano 在该尺寸能实时运行。

## 部署和离线验证

在工作空间根目录使用 ROS 2 Humble、Cartographer 2.0.9004 和 OpenCV。Nano 使用复制安装，保持与现有安装方式一致。需同步更新接口、雷达驱动、建图、定位、巡游、网关和 Windows 机器人 A 的 App 源码。保留原地图和设备配置。按[部署说明](../DEPLOY_NANO.md)确认停船、待机、无控制租约，再停服务、构建并重新启动 `pavo2-scan.service` 和 `f1-operator.service`。旧版常驻 PAVO2 驱动不会产生原始无回波话题。回退时同步恢复整套程序和 App，使用升级前地图。旧程序无法解释新水域层。

```bash
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --base-paths src --packages-up-to f1_operator_gateway --executor sequential \
  --cmake-args -DAMENT_CMAKE_SYMLINK_INSTALL=OFF -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 interface show f1_interfaces/msg/SurveyStatus
```

正常操作使用 [App 受管入口](../src/f1_operator_gateway/README.md)。仅独立调试时选择下面一条启动命令。PAVO2 和室外 RTK 驱动各自独立运行。WT102 由会话启动，已有采集程序时添加 `start_wt102_driver:=false`。

```bash
ros2 launch f1_mapping_bringup lidar_mapping.launch.py water_mode:=indoor
ros2 launch f1_mapping_bringup lidar_mapping.launch.py water_mode:=outdoor no_echo_radius_m:=3.0 resolution:=0.20
```

另一个终端检查室外观测。录制时需要保留专用水域扫描，普通扫描已把多类无效值合并为零。

```bash
ros2 topic hz /pavo2_scan/water --window 100
ros2 topic echo --once /f1/survey/status
ros2 bag record -o water_survey /pavo2_scan /pavo2_scan/water /f1/rtk/raw /f1/wt102/sample
```

命令行独立建图时，以下为一次室外快照示例。先确认写入响应成功，再导出。室内将 `mode` 改为 `indoor`、`pitch` 改为 `0.05`。选择与建图相同的栅格尺寸。App 受管保存自动处理这些步骤。

```bash
mode=outdoor
pitch=0.20
mkdir -p maps
stem="$PWD/maps/$(date +%Y%m%d_%H%M%S)"
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '${stem}.pbstream', include_unfinished_submaps: true}"
```

```bash
ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
  -pbstream_filename "$stem.pbstream" -map_filestem "$stem" -resolution "$pitch" &&
  printf '\nwater_mode: %s\n' "$mode" >> "$stem.yaml"
# 预览时把 0 0 换成图内实际起步位置的 X Y 坐标，单位为米
ros2 run f1_area_patrol patrol_preview "$stem.yaml" --start 0 0 --png /tmp/patrol.png
```

结束独立建图后，可用同名主地图启动定位，再通过 RViz 的 2D Pose Estimate 给初始位姿。

```bash
ros2 launch f1_localization localization.launch.py map:="$stem.pbstream" start_rviz:=true
```

### 开发机离线回归

图中 A、B 取自[穿湖回放](../src/f1_localization/test/test_lake_crossing.py)的同一次快照，按地图坐标对齐并重新配色。测试验证两岸都留下实测墙体，湖心 (18, 0) 在普通图仍未知，在水域图连通两岸，半径外的 (18, 4) 仍不可规划。测试使用 0.05 m 栅格以检查边界细节。[受管会话测试](../src/f1_operator_gateway/test/test_water_runtime_ros.py)另行验证 App 默认的 0.20 m 室外栅格、室内无卫星输入、地图重载和巡游启停。

下方轨迹来自[巡游控制测试](../src/f1_area_patrol/test/test_water.py)中的独立矩形水域。使用 10 Hz 位姿反馈、简化速度和转向响应以及恒定横流，未模拟风浪、陀螺零偏、实际船体尺寸或传感器误差。

![同一份穿湖快照中的激光图、水域图，以及另一块矩形水域中的十趟长边弓字仿真](water_mapping_replay.png)

构建并加载工作空间后，可在已安装测试依赖的开发机使用下面的命令。测试使用本机通信，勿把此处的 DDS 配置写入实船服务。App 测试需要 Qt 绑定和 WebSocket 依赖，见 [App 安装说明](../operator_app/README.md)。

```bash
(
  export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI="file://$PWD/src/f1_lidar_driver/test/cyclonedds_localhost.xml"
  export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
  colcon test --base-paths src --executor sequential --return-code-on-test-failure \
    --ctest-args --output-on-failure -j1
  colcon test-result --verbose
)
QT_QPA_PLATFORM=offscreen python3 -m pytest -q operator_app/test
```

### 实船验收顺序

1. 停船检查 WT102 机体 +Z 符号、静止漂移、ANT1 和雷达外参。转船时检查地图箭头方向，核对固定解、岸线匹配和静止校准。
2. 室内关闭卫星输入完成建图、保存、重载、粗略初始化和短程弓字。室外先在小范围试验靠岸、离岸、无回波、再靠岸，记录漂移和边界重影。
3. 对照实际岸线、浮标和空水面检查推定半径。用离线录包验证浮点解、角速度中断、扫描失效和位姿跳变的停止行为。确认地图未把异常数据画成空闲。
4. 检查 Nano 的峰值内存、地图发布时延、保存快照后航向连续性、重载图形和预览。由短到长逐步扩大巡游范围。开发机合成回放不提供实船精度或性能保证。
