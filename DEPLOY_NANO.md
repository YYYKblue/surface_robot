# 机器人 A 的 Nano 部署与维护

适用于 Ubuntu 22.04、ROS 2 Humble 和 Bash。命令中的用户名、IP、工作空间与 unit 中的路径须一致。PC 与 Nano 分别编译。Windows 操作台见 [App 说明](operator_app/README.md)。仅部署水下服务可直接跳到[水下 H7](#水下-h7独立服务与可选设备自启动)。

**已有设备升级**。先结束任务、确认船体停稳，记录当前版本、服务启用状态和本机覆盖配置。保留可回退的源码、unit、环境文件及现场 YAML。停止本次升级涉及的服务后再同步。依赖未变时从第 3 节开始。构建失败时保持停机，恢复配套版本并重新构建后再启动。不要混用新旧 ROS 消息。

| 项目 | 统一约定 |
| --- | --- |
| PC 工作空间 | `/home/bboss/new-nano/surface_ws` |
| Nano 工作空间 | `/home/nvidia/surface_ws` |
| Nano 登录 | `nvidia@192.168.1.188`，地址变化时替换 |
| 系统 ROS | `/opt/ros/humble` |

## 1. Nano：检查系统与 ROS

在 Nano 本机终端执行：

```bash
cat /etc/os-release
uname -m
ls /opt/ros/humble/setup.bash
```

确认 Humble 已安装。检查终端启动脚本，构建前只加载系统 ROS，避免旧工作空间路径影响依赖查找。

## 2. Nano：安装工具和基础依赖

在 Nano 新终端执行：

```bash
source /opt/ros/humble/setup.bash
sudo apt-get update
sudo apt-get install -y \
  openssh-server rsync build-essential cmake \
  python3-colcon-common-extensions python3-rosdep python3-pytest \
  python3-pip python3-serial python3-websockets python3-yaml \
  python3-opencv python3-numpy \
  ros-humble-cartographer-ros ros-humble-rmw-cyclonedds-cpp \
  ros-humble-ros2bag ros-humble-rosbag2-storage-default-plugins
sudo systemctl enable --now ssh
mkdir -p /home/nvidia/surface_ws/src
```

## 3. PC：把源码和文档传到 Nano

在 **PC 终端**执行。PC 如缺少 rsync，先执行 `sudo apt-get install rsync`。

```bash
cd /home/bboss/new-nano/surface_ws
ssh nvidia@192.168.1.188 'mkdir -p /home/nvidia/surface_ws/src'

rsync -av --progress \
  --exclude='__pycache__/' --exclude='.pytest_cache/' --exclude='*.pyc' \
  src under_control README.md DEPLOY_NANO.md \
  nvidia@192.168.1.188:/home/nvidia/surface_ws/
```

该命令保留 Nano 独有文件，不传 Windows App、固件、编译目录和地图。只更新水面时可省略 `under_control`。若上游删除了包或启动文件，核对远端残留后单独移走废弃项。不要对工作空间根目录做镜像删除。

日常代码同步不覆盖 Nano 地图。只有本地已有完整地图且需要更新远端时，才另行执行：

```bash
rsync -av --progress /home/bboss/new-nano/surface_ws/maps/ \
  nvidia@192.168.1.188:/home/nvidia/surface_ws/maps/
```

地图不随 Git 分发。同步地图前核对同名文件，避免覆盖现场数据。室外图必须包含同一次快照的主图和水域文件，见[建图说明](src/f1_mapping_bringup/README.md)。

## 4. Nano：安装源码声明的依赖

从 PC 登录 Nano，或使用 Nano 本机的新终端：

```bash
ssh nvidia@192.168.1.188
```

以下命令都在 **Nano** 执行：

```bash
(
  set -e
  source /opt/ros/humble/setup.bash
  cd /home/nvidia/surface_ws
  if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
  fi
  rosdep update --rosdistro humble
  rosdep install --from-paths src --ignore-src --rosdistro humble -y
  rosdep check --from-paths src --ignore-src --rosdistro humble
  colcon list --base-paths src --names-only
)
```

应发现 [11 个 ROS 包](README.md#项目结构)，包括 `f1_area_patrol` 和 `f1_wt102_driver`。若缺包，先检查源码路径、重复包及 rosdep 的网络和缓存错误。

## 5. Nano：编译

在 Nano 新构建终端执行，只加载系统 ROS，尚不要 source 本工作空间的 install。已有 operator 服务时，先确认无任务、无手动控制，再执行 `sudo systemctl stop f1-operator.service`，避免运行期间替换消息接口。

```bash
source /opt/ros/humble/setup.bash
cd /home/nvidia/surface_ws
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 \
  colcon build --base-paths src --executor sequential \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DAMENT_CMAKE_SYMLINK_INSTALL=OFF -DCMAKE_BUILD_TYPE=Release
```

使用复制安装和 Release 构建，限制并行度以降低内存占用。检查 `build/f1_mapping_bringup/CMakeCache.txt` 的 `CMAKE_BUILD_TYPE`。切换安装模式或工作空间路径时，先移走对应旧构建和安装产物再重建。

## 6. Nano：检查安装结果

另开一个 Nano 终端，执行：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/surface_ws/install/local_setup.bash
export ROS_DOMAIN_ID=33
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

ros2 pkg prefix f1_nano_bridge
ros2 pkg executables f1_nano_bridge
ros2 interface show f1_interfaces/msg/ActuatorCommand
ros2 pkg executables cartographer_ros
ros2 pkg executables f1_lidar_driver
ros2 pkg executables f1_rtk_driver
ros2 launch f1_rtk_driver rtk.launch.py --show-args
ros2 launch f1_lidar_driver lidar.launch.py --show-args
ros2 launch f1_nano_bridge bridge.launch.py --show-args
ros2 pkg executables f1_operator_gateway
ros2 launch f1_operator_gateway operator_gateway.launch.py --show-args
ros2 launch f1_mapping_bringup lidar_mapping.launch.py --show-args
ros2 pkg executables f1_l_cleaning
ros2 launch f1_pool_cleaning pool_bringup.launch.py --show-args
ros2 launch f1_l_cleaning l_bringup.launch.py --show-args
```

检查包前缀是否来自本工作空间，确认接口和 launch 参数可以正常加载。后续实机终端均按本节加载环境。先做离线测试，再恢复本次停止的服务。

## 7. Nano：离线测试

Nano 的精简部署不携带固件源码。在单独测试终端运行 ROS 离线用例，排除需要 F103 C 源码的两组测试，以及 `transport` 组内同样依赖固件 C 库的 PTY 集成用例：

```bash
source /opt/ros/humble/setup.bash
source /home/nvidia/surface_ws/install/local_setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=173
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd /home/nvidia/surface_ws
export CYCLONEDDS_URI="file://$PWD/src/f1_operator_gateway/test/cyclonedds_localhost.xml"
PYTEST_ADDOPTS="-k 'not test_real_serial_pty_deadline_stop_and_imu'" \
  colcon test --base-paths src --executor sequential --return-code-on-test-failure \
  --ctest-args -E '^firmware(_imu)?$'
colcon test-result --verbose
```

离线测试使用本机隔离域。测试结束后关闭该终端。固件测试需另备同版本 F103 工程，详见[本地测试](README.md#离线验证)。

## 8. 实机雷达与串口

按[雷达服务配置](src/f1_lidar_driver/README.md#nano-由操作者切换现有开机服务)核对网卡和驱动。示例雷达为 `10.10.10.121:2368`，本机有线网卡为 `10.10.10.100/24`。驱动参数不会配置网卡地址。一个雷达只运行一套驱动。

```bash
systemctl show pavo2-scan.service -p UnitFileState -p ActiveState -p ExecStart --no-pager
ros2 topic info /pavo2_scan --verbose
ros2 run f1_mapping_bringup scan_check --samples 100
```

使用 `python3 -m serial.tools.list_ports -v` 检查串口及访问权限。按协议区分 RTK、H7 与水质总线的 CH340，避免用枚举顺序分配设备。核对 [WT102 板载 UART](src/f1_wt102_driver/README.md) 和 [F103 桥](src/f1_nano_bridge/README.md)配置。

## 独立 RTK 部署

在 Nano 工作空间根目录执行。已有前台驱动或临时服务时先释放串口。

```bash
sudo install -m 0644 install/f1_rtk_driver/share/f1_rtk_driver/deploy/f1-rtk.service /etc/systemd/system/f1-rtk.service
sudo systemctl daemon-reload
sudo systemctl enable --now f1-rtk.service
systemctl is-enabled f1-rtk.service
systemctl is-active f1-rtk.service
sudo journalctl -u f1-rtk.service -b -n 20 --no-pager
ros2 topic echo --once /f1/rtk/status
```

服务使用 `port: auto`。串口缺席时状态为 `connected=false`，节点会自动重试。收到有效 GGA 后，`/f1/rtk/fix` 给出 ANT1 位置。手动调试时先暂停服务，结束后恢复服务。[RTK 话题和安装参数](src/f1_rtk_driver/README.md#数据约定)

RTK 默认 `port: auto`，可插在任一可用 USB 数据口。驱动在候选 CH340 上被动监听，收到两条结构与校验均有效的 GGA 后连接，拔插后重新识别。现场 H7 同为通用 CH340 时，设置 `/etc/under-control.env` 的 `UNDER_SERIAL_PORT=auto_ch340`。H7 被动监听空闲候选，收到完整且 CRC 正确的水下 V4 单机轮询（05）才回复（06），并按报告中的机型编号识别黑色或蓝色板。若使用其他型号的 H7 适配器，可指定其唯一 by-id。现场更新 H7 环境后只需重启 `under-control.service`。

差分凭据、启动参数和固定解验收见 [RTK 驱动](src/f1_rtk_driver/README.md)。差分数据到达与取得固定解分别核对。

## App 建图选图与开机服务

**先核对硬件输出许可。** 手动 launch 默认预览，仓库的 [systemd 模板](src/f1_operator_gateway/deploy/f1-operator.service)设置 `F1_OUTPUT_ENABLED=true`。仅预览时在安装前将该值设为 `false` 或配置相应 systemd 覆盖项。检查现场串口、方向、停止反馈和输出权限后再启用实际控制。网关只对可信局域网开放。

网关复用 `pavo2-scan.service` 和 `f1-rtk.service`，两路驱动独立于 App 地图会话。一个机器人只运行一套网关和 Cartographer。确认现场串口、方向等配置后才指定 `output_enabled:=true`。

以下为目标机的一次性安装步骤；执行前关闭已占用同端口/同硬件的手工入口：

```bash
sudo install -m 644 /home/nvidia/surface_ws/src/f1_operator_gateway/deploy/f1-operator.service /etc/systemd/system/f1-operator.service
sudo systemctl daemon-reload
sudo systemctl enable --now f1-operator.service
systemctl status f1-operator.service --no-pager
journalctl -u f1-operator.service -n 80 --no-pager
```

`ExecStartPre` 运行 `deploy/wait-operator-clock.py --offline-after 20`，采用以下三层恢复策略：

1. **启动**：优先等待 `NTPSynchronized=yes` 和连续 5 秒稳定时间；20 秒后仍未同步则进入离线模式，重新观察完整的 5 秒稳定窗口。离线模式要求系统日期处于 2024-01-01 至 2038-01-19 03:14:08 UTC（不含）之间，但这只是合理范围检查，不证明日期准确。时间偏移相对窗口起点变化超过 20 ms、采样延迟或中断会重新计时。日期无效或时间持续不稳定时仍保持 `activating (start-pre)`，每 30 秒记录原因。NTP 查询最多可能额外占用 3 秒。
2. **运行**：保留桥接相对启动基准的 50 ms 时间偏移保护和 IMU 时间跳变检测。时间故障先锁定输出、撤销租约，再由串口线程尽力发送中性帧并关闭串口；桥接主循环不依赖 ROS 定时器，发现恢复请求后清理退出，退出码为 75。中性帧不能保证设备收到或覆盖 RC，固件看门狗仍是兜底。其他故障不因这条时间恢复路径自动解锁。
3. **恢复**：受管 `operator_system.launch.py` 在桥接退出后关闭网关及受管地图/任务进程；systemd 等待 5 秒，重新执行启动检查并拉起整个 operator 服务。恢复为无地图待机，旧租约、运动指令及任务不恢复。App 自动重连并清空旧手动输入，操作者需要重新选图、定位，再开始任务。未保存的建图进度可能丢失，已经保存的地图保留。

离线模式使用操作系统已经建立的时间，不会运行 `date`/`hwclock`、伪造同步标志或写入 RTC。目标机应通过有后备电源的 RTC，或系统已有的持久化时间恢复机制建立合理日期；没有 RTC 时，上次保存时间只是粗略下界，长时间断电后日志和地图日期可能不准确。部署时必须验证断电后的 `date -Is`，不能仅凭检查通过认定时间准确。日志中的 `offline local time (unverified date)` 表示离线启动。

更新 unit 后执行 `sudo systemctl daemon-reload`。若服务已在运行，`enable --now` 不会重启它，维护时应在停机确认后显式重启。

开机健康检查的受管副本位于同一 `deploy/` 目录中的 `usv-boot-health.service` 与 `usv_boot_health.sh`。更新 Nano 现有服务：

```bash
sudo install -m 755 /home/nvidia/surface_ws/src/f1_operator_gateway/deploy/usv_boot_health.sh /usr/local/sbin/usv_boot_health.sh
sudo install -m 644 /home/nvidia/surface_ws/src/f1_operator_gateway/deploy/usv-boot-health.service /etc/systemd/system/usv-boot-health.service
sudo systemctl daemon-reload
sudo systemctl enable usv-boot-health.service
sudo systemctl start usv-boot-health.service
cat /var/log/usv_boot_health.log
```

该服务在雷达和 App 服务启动后采集一次快照，记录系统时间、网络、服务状态、8765 端口、地图文件、配置中的雷达地址与串口设备，以及 8 秒 ROS 扫描/控制状态。它只订阅状态，不申请控制权、不打开串口、不发送运动命令。日志保留最新快照；`inactive (dead)` 表示一次性脚本已退出，检查 `Result` 与日志确认执行情况。

### 可选设备

- [水质采集](src/f1_operator_gateway/README.md#水质采集)独占 RS-485 转换器，独立于地图会话。
- [USB 摄像头](src/f1_operator_gateway/README.md#robot-a-usb-摄像头-rtsp)使用独立的 RTSP 服务。

## 水下 H7：独立服务与可选设备自启动

先在 PC 同步服务；工作目录固定为 `/home/nvidia/surface_ws`，不同用户名或路径需同步修改 unit：

```bash
cd /home/bboss/new-nano/surface_ws
ssh nvidia@192.168.1.188 'mkdir -p /home/nvidia/surface_ws'
rsync -av --exclude='__pycache__/' --exclude='.pytest_cache/' --exclude='*.pyc' --exclude='test/' \
  under_control nvidia@192.168.1.188:/home/nvidia/surface_ws/
```

以下在 Nano 以 `nvidia` 用户执行。依赖必须能被 unit 使用的 `/usr/bin/python3` 导入；无需安装 Qt 或传输固件源码。若缺少 pip，先 `sudo apt-get install python3-pip`。首次安装依赖使用：

```bash
cd /home/nvidia/surface_ws
/usr/bin/python3 -m pip install --user -r under_control/requirements.txt
/usr/bin/python3 -c 'import serial, websockets; print(serial.__version__, websockets.__version__)'
if [ ! -e /etc/under-control.env ]; then
  sudo install -m 0644 under_control/deploy/under-control.env.example /etc/under-control.env
fi
sudoedit /etc/under-control.env
sudo install -m 0644 under_control/deploy/under-control.service /etc/systemd/system/under-control.service
```

CH340 使用 `UNDER_SERIAL_PORT=auto_ch340`。模板默认 `UNDER_MOTION_ENABLED=false`，仍可完成停止握手。保留现场配置并核对板端反馈，按[水下说明](under_control/README.md)检查协议和方向。

核对已有服务和端口占用后释放同一 H7 串口。如果确认旧服务确实是被替换的独立 H7 桥，先 `sudo systemctl disable --now nano-h7-bridge.service`；不停止水面 `f1-operator.service` 或雷达服务。然后执行：

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now under-control.service
systemctl is-enabled under-control.service
systemctl status under-control.service --no-pager
journalctl -u under-control.service -n 80 --no-pager
```

### 缺席、接入与故障处理

- H7 可不随 Nano 开机连接。服务保持运行并监听 8766；缺席时每秒检查路径，日志仅在状态变化时记录。App 水下区显示 OFFLINE/不可控制，水面链路独立运行。
- 插入设备后自动发现并完成停止握手；掉线清除旧输入，重连后必须重新按方向。USB 适配器仍在但 H7 未上电、接线异常或无有效回包时，也不能控制。
- 不给 unit 增加设备 `Requires`、`BindsTo` 或 `ConditionPathExists`。设备等待由程序处理；进程异常才由 systemd 每隔 2 秒尝试恢复，60 秒内最多启动 5 次。
- `active` 仅表示进程在运行，不代表 H7 已就绪。结合日志与 App 的串口连接、协议、控制源、armed、停止确认和新鲜反馈核验。设备仍缺席时不能验收运动。
- 同一适配器再次插入无需重启服务。更换适配器后核对身份，修改 `/etc/under-control.env` 并 `sudo systemctl restart under-control.service`。因配置错误达到启动限额时，修正后执行 `sudo systemctl reset-failed under-control.service`，再 start。

## 故障与恢复

- **构建失败**。用 `colcon list --base-paths src` 检查重复包。若 CMake 缓存引用旧路径，移走对应包的 build 和 install 目录，再在新终端执行第 5 节。
- **服务运行但不能控制**。查看 `systemctl cat f1-operator.service`、`journalctl -u f1-operator.service -b -n 80` 和监听端口。核对 CTRL/ACK 新鲜度、协议兼容性、控制权和输出许可。水下另查 8766 与停止握手。
- **定位正常但任务不可用**。先核对地图支持的任务和定位许可，再检查网关加载的 YAML、`pose_source` 及控制器状态，见[开放路线预检](src/f1_l_cleaning/README.md#配置加载与启动条件)。
- **回退**。结束操作并停止受影响服务，恢复原源码、配置和服务文件，按第 5、6 节重建并核验。执行 `sudo systemctl daemon-reload` 后按原启用状态恢复服务。水下仅更新 Python 服务时无需重建 ROS，切换旧桥前先确认协议兼容且串口已释放。

### 定位正常但开放任务不能启动

1. 查看网关的 `runtime.available_tasks` 和 `feature_errors`，确认地图能提取开放墙链。在 App 启用该任务后再检查 `task_kinds` 和控制器节点。尚未启用时可能没有对应节点。
2. 在已加载第 6 节环境的 Nano 终端检查开放任务。矩形任务使用 `/pool_controller` 和 `/pool_cleaning/status`。

```bash
ros2 param get /l_controller use_map_tf
ros2 param get /l_controller require_localization_ready
ros2 topic echo /l_cleaning/status --once
```

3. 标准配置两项均为 `true`，状态为 `pose_source=tf`。若为 `map_pose`，核对实际加载的 YAML。查看 `can_start` 和 `start_blockers`。两种任务分别检查位姿缓存，定位就绪时仍可能因 TF 过期被拒绝。

| 阻断原因 | 检查方向 |
|---|---|
| `pose receive stream stopped` | 位姿时间戳是否持续前进，接收是否中断 |
| `fresh fixed-map base_link pose required` | 控制器是否已收到位姿 |
| `pose stale or future stamped` | 源时间戳是否有效、过旧或超前 |
