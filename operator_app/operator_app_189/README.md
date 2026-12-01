# H7 Windows 操作台

界面和 WebSocket 消息基于 [surface_robot 的 feature/RTK 分支](https://github.com/YYYKblue/surface_robot/tree/8792f19937bfab7319ee3de4350d51d06236f46b/operator_app)。水面使用 WASD，水下使用方向键，两侧独立显示状态和网络往返延迟。空格释放两台设备的手动输出。弓字形覆盖可在自动任务页取消。

## Windows 启动

日常从外层 `operator_app` 目录运行 `python main.py`，选择机器人B并确认 Nano IP（默认 `192.168.1.189`）。启动器会打开本目录的 H7 控制台。也可在 `operator_app_189` 目录独立安装依赖并启动：

```powershell
python -m pip install -r requirements.txt
python main.py --url ws://192.168.1.189:8765
```

水下连接默认使用同一主机的 8766 端口，可用 `--under-url` 指定独立地址。`--surface-only` 仅打开水面界面。在未连接设备时，可用以下命令启动双机模拟界面。客户端可独立于 ROS 运行。

```powershell
python main.py --mock
```

## H7 操作

- 在“建图与选图”开始建图，手动探索后选择“保存并结束”。FAST-LIO 按时间戳在 Nano 的 `map/` 下创建地图。保存结束后刷新列表，可预览、定位、卸载和删除地图。
- 在“建图与选图”点击“使用此地图”，再打开“自动任务”并点击“预览规划路径”。蓝色虚线显示水面弓字形规划。定位有效且规划对应当前地图时，可点击“开始弓字形覆盖”。启动时从最近的蓝色规划航点接入，沿到路线两端累计航程较长的一侧巡游，等长时正向走。段号按本趟选中的航段计数，界面显示当前航段和最近 2000 个实走采样点（绿色实线）。点击“取消任务”停止覆盖并释放水面控制权。
- 双机模式下，先把水面船与水下机放在同一水平位置、朝向一致。预览弓字形路径并等水下就绪后，点“开始双机巡游（水下跟随）”。水面每沿航段前进 10 厘米，水下以 20% 档位累计前进 1 秒。水面直行时持续巡游，转角等水下积累的直行时间走完，再同时发起转向。末段完成后自动收尾，取消任务同时撤销两机输出。
- 手动控制提供 0–100% 主驱动、前轮／后轮／四轮选择、滚刷和第五电推。切换遥控控制源、断线或输入过期后，重新按方向键才能驱动。
- 在右侧“水下机型”选择普通黑色或蓝色。首次收到有效回报时自动选中接入的船。两款共用总线地址 2，一次连接一台。切换选择会释放水下手动输出；板端机型匹配并就绪后，可重新按方向键控制。使用 `--mock` 可切换两款模拟机型试操作。
- “水下网关已连接”表示桌面端已连到 Nano。若同时显示“尚无水下 H7 板回报”，请检查水下板供电及 RS485 支路。鼠标停在控制状态上可查看网关上报的原因。“水下手动请求”显示当前请求的方向和幅度，板端确认的目标显示在“H7 回报”。
- 在地图左下方点击“连接 USB 摄像头”。收到首帧后，此处只显示完整视频画面，轨迹信息在画面右侧。右键点击画面可断开，断流后可点击按钮重新连接。视频地址取自所选机器人 IP，例如 `rtsp://192.168.1.189:8554/usb`。USB 摄像头与右侧 G11 可同时播放。
- 在“前向摄像头”输入 G11 的 IP 或完整 RTSP 地址，点击“连接视频”。当前默认地址为 `rtsp://192.168.1.84:8554/stream=0`。客户端通过 PyAV 调用 FFmpeg，以 RTSP/TCP 解码 H.265。首次使用或更新旧版本时，在运行 UI 的 Python 环境中安装 `requirements.txt`。显示首帧后面板会标出分辨率，超时或断流后可重新连接。

## WebSocket 接口

水面默认 `ws://Nano:8765`，协议名为 `f1-operator-v1`。水下默认 `ws://Nano:8766`，协议名为 `under-operator-v1`。Nano 启动参数为 `ui_bind`、`ui_port`、`under_ui_port`。两条连接分别执行 `hello`、接收 `telemetry`，通过 WebSocket Ping/Pong 测量延迟。

水面握手与手动消息示例如下。将 `connection_id` 替换为遥测中的 `state.connection_id`。

```json
{"op":"hello","client":"f1-operator-qt","version":1}
{"op":"manual_input","seq":1,"connection_id":"当前板端会话","direction":"FORWARD","mode":"BOTH","speed_percent":20,"brush_enabled":false,"brush_percent":0,"thrust_enabled":false,"thrust_percent":0}
{"op":"manual_stop","reason":"button"}
```

网关在 `hello.capabilities` 声明 `h7_rs485`，并报告实际支持的固件协议版本。水下使用 `protocol` 和 `device` 标志，H7 网关返回 `device=h7_under_rs485`；后续请求携带该标志，手动输入还需带当前 `state.control_generation`。`manual_input` 在各连接内按 `seq` 单调递增，客户端以 20 Hz 刷新，Nano 在 250 ms 后撤销过期意图。收到 `manual_stop` 仅释放对应连接拥有的手动输出。

地图和任务请求携带 `request_id`，网关以 `type=reply` 回传同一编号。`mapping.action` 支持 `list/preview/start/save_end/load/unload/delete`，删除需 `confirm=true`。诊断页显示最近 200 条网关事件。地图使用 `indexed8_zlib` 编码，`type=map` 与核心遥测独立发送。

Nano 的 `h7_robot_bringup` 提供桌面网关，`h7_rs485_bridge` 收发板端指令与状态，`h7_surface_coverage` 规划和执行水面弓字形路线。`h7_underwater_motion` 提供水下单动作协议与执行器。桌面端使用 WebSocket 连接 Nano，Windows 机器无需安装这些 ROS 包。

网关通过 `h7_task_plans_v1` 声明规划功能。任务请求在水面连接上发送，包含 `op=task`、`task_type=h7_bow`、`map_name`、`request_id`，动作是 `preview`、单机 `start`、双机 `start_paired` 或 `cancel`。`tracks.h7_plans.bow` 是当前地图的规划，`survey` 是分段实走轨迹。`h7_bow.phase` 和 `h7_active` 反映任务的执行状态。

## 测试

从桌面仓库根目录运行独立测试。Windows 上测试本机 WebSocket 联调时，将路径替换为机器人工作空间的实际位置。

```powershell
python -m pip install -r operator_app/operator_app_189/requirements.txt
python -m pip install pytest "websockets>=10,<14"
$env:PYTHONPATH = "C:\实际H7工作空间\src\h7_robot_bringup"
python -m pytest -q operator_app/operator_app_189/test
```

Linux 上的 Qt → WebSocket → ROS 覆盖任务用例会创建临时测试地图。加载机器人工作空间的 `install/setup.bash` 后，在桌面仓库根目录运行：

```bash
QT_QPA_PLATFORM=offscreen ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187 USV_TEST_ROS=1 \
  python3 -m pytest -q operator_app/operator_app_189/test/test_h7_tasks_ros.py
```
