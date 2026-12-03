# 水域弓字形巡游

机器人 A 使用自己的 Cartographer 地图定位和 F103 控制桥，按机器人 B 的 `h7_surface_coverage` 生成并跟随水面弓字形航线。受管模式下，加载地图、完成定位并启用巡游功能后可预览完整路线。启动时，控制器取得控制权，读取最新船位，选取最近的规划航点，向剩余累计航程较长的一端执行。航程包含作业段和连接段，等长时选规划正向。船位与选中航点的距离超过到点容差时，先直线接入该航点。

## 构建与离线预览

从工作空间根目录执行。`--start` 是模拟启动时的地图坐标，单位为米。预览图绘制完整路线和起步位置，终端同时给出起步航点（从 1 编号）、是否反向和本趟段数。

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-up-to f1_operator_gateway
source install/setup.bash
ros2 run f1_area_patrol patrol_preview maps/lidar_20261021_145054.yaml \
  --start 0.062026 0.377296 --spacing 0.80 --png /tmp/patrol.png
```

## 地图与航线

控制器读取定位用的 `.yaml` / `.pgm` 栅格。建图轨迹优先取同名 `.track.json` 中的 `map` 坐标，旧地图从同名 `.pbstream` 读取 Cartographer 优化后的轨迹节点。封闭水域按轨迹所在的内部水域规划，开放投影按建图轨迹凸包裁切已知空闲栅格。可用 `work_polygon_xy` 指定实际水域的地图坐标多边形。单独使用没有轨迹文件、也没有 `.pbstream` 的栅格地图时，按显式多边形或最大已知空闲连通区规划。

作业方向由建图参考点附近的实测岸线和对岸确定，亦可在 YAML 中用 `heading_deg` 或在离线预览中用 `--heading-deg` 指定作业线方向，地图 +X 为 0°。主线在水域中居中排布，端点沿线内收最多 0.35 m，短线每端最多内收原跨度的四分之一。优先保留内收后至少 0.45 m 的作业线，小水域至少保留最长候选线。凹口和岛屿可将同一行分成多段，规划器通过已知水域内的连接段串联作业线。

## 巡游控制

| 动作或阈值 | 默认设置 |
|---|---|
| 主线间距 | 0.80 m，任务开始前可在 App 调整 |
| 直行 | 前轮 `FRONT`，18%，距目标不足 0.35 m 时降到 14% |
| 转向 | 后轮 `BACK`，15%。进入新段先对准至 10° 内，直行中误差超过 20° 时再次转向 |
| 纠偏 | 跟踪当前段前方 0.45 m 的目标点。连接段同样转向后前进 |
| 到点容差 | 0.20 m 与当前段长度的 40% 中取较小者 |
| 越过作业段终点 | 横偏不超过半个航线间距可换段，默认 0.40 m。超出则取消、停车并释放租约 |
| 滚刷和第五侧推 | 全程关闭，输出为零 |

百分比是发送给 F103 的主电机 PWM 档位。地图用于规划。执行时按实时船位和前视点跟踪，船位或航向暂时不变时持续跟随当前段。A 的地图定位有效性、位姿时效、定位轨迹身份、人工暂停及控制租约仍由原有接口管理。任务完成后停车并释放租约。[默认配置](config/area_patrol.yaml)

## ROS 和 App

在 App 中加载地图，选择“自动任务 → 水域弓字形巡游”。需要调整间距时点击“更新航线”。定位和控制权交接就绪后点击“开始巡游”。蓝色虚线显示整条固定计划，绿色实线显示本趟实际轨迹。人工暂停可从当前位置继续跟踪未完成航段。

| ROS 接口 | 用途 |
|---|---|
| `/area_patrol/path`、`/area_patrol/region` | RViz 选择 `map` 和 Transient Local。区域值 0 为规划水域，25 为水域裁切时排除的空闲区，50 为其他连通水域，-1 为占用或未知 |
| `/area_patrol/actual_track` | Marker，最近 2000 段实际轨迹，暂停期间断线 |
| `/area_patrol/plan` | 供 App 显示的完整折线，具有地图和计划标识 |
| `/area_patrol/set_lane_spacing` | `f1_interfaces/srv/SetLaneSpacing`，允许 0.10–10 m 且至少一个地图栅格，修改后重新规划 |
| `/area_patrol/start`、`pause`、`resume`、`cancel`、`stop` | `std_srvs/srv/Trigger`，故障暂停后需取消再开始 |
| `/area_patrol/status` | `reason` 包含起步航点和方向。`preview_lane_count` 为完整预览作业段数，执行时 `lanes_done/lane_count` 仅统计选中的作业段。`area_coverage` 按实际行驶作业段的带宽覆盖面积除以整个规划水域面积，执行完成时可低于 100% |
| `/area_patrol/command_preview` | 推进指令预览。实际输出需开启 `output_enabled` 且持有控制租约 |
