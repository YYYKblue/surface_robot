# H7 Windows 操作台

界面和 WebSocket 消息基于 [surface_robot 的 feature/RTK 分支](https://github.com/YYYKblue/surface_robot/tree/8792f19937bfab7319ee3de4350d51d06236f46b/operator_app)。水面使用 WASD，水下使用方向键，两侧独立显示状态和网络往返延迟。空格释放两台设备的手动输出。自动任务的暂停和取消在任务页执行。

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
- 在“建图与选图”点击“使用此地图”，再打开“自动任务”。三个任务从上到下排列，点选后可在列表下方预览路径或启动任务。蓝色虚线为选中模式的规划，绿色实线为水面取得控制权后的实际轨迹（最近 2000 个采样点）。沿边与跟随共用水面规划中心线，转角连线为示意。水下跟随显示当前边和剩余前进时间。
- **寻边与沿边清洗**点击“开始寻边与沿边清洗”，水面独立作业。**双机跟随**可以直接点击“启动双机跟随”，也可以在水面任务的第一边内点击“接入当前清洗任务”。启动双机前两船同向摆放，两板在线并完成中位确认，水下 IMU 有效。“结束跟随”取消本次双机任务，水面和水下一起停止。
- **弓字形覆盖**先点击“预览规划路径”，看到路线并收到新鲜定位后，再点击“开始弓字形覆盖”。从实时船位对应的航段接入，界面显示当前段和总段数。“取消任务”释放水面控制权。三种模式共用同一水面船，一次运行一种任务。
- 手动控制提供 0–100% 主驱动、前轮／后轮／四轮选择、滚刷和第五电推。切换遥控控制源、断线或输入过期后，重新按方向键才能驱动。
- 在右侧“水下机型”选择普通黑色、蓝色或黑色 DVL。首次收到有效回报时自动选中接入的船。三款共用总线地址 2，一次连接一台。切换选择会释放水下手动输出；板端机型匹配并就绪后，可重新按方向键控制。黑色 DVL 另提供速度显示、启动、停止、校正和原点清零。使用 `--mock` 可切换三款模拟机型试操作。
- “水下网关已连接”表示桌面端已连到 Nano。若同时显示“尚无水下 H7 板回报”，请检查水下板供电及 RS485 支路。鼠标停在控制状态上可查看网关上报的原因。“水下手动请求”显示当前请求的方向和幅度，板端确认的目标显示在“H7 回报”。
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

H7 网关通过 `h7_task_plans_v1` 声明三个任务入口。任务通过水面连接发送 `op=task`、当前 `map_name` 和以下操作。同步更新 Nano 网关及 ROS 包后重启，再连接新版桌面端。

| task_type | action | 功能 |
| --- | --- | --- |
| `h7_edge` | `preview / start / pause / cancel` | 预览水面沿边路线、启动寻边沿边、暂停或取消 |
| `h7_edge` | `follow / attach / end_follow` | V4 双机启动、接入第一边、结束双机任务 |
| `h7_bow` | `preview / start / cancel` | 生成覆盖路线、启动或取消独立水面覆盖 |

`tracks.h7_plans` 按 `edge` 和 `bow` 返回当前地图的路径点，`survey` 为分段的水面实走轨迹。重连后按地图会话恢复路径与当前任务状态。操作回复表示受理，实际执行阶段和停止确认以控制器回传为准。

## 测试

安装客户端依赖后，在合并后的仓库根目录运行 B 的独立测试。要运行 H7 网关集成用例，将下方路径改为 H7 工作空间的实际位置。Linux 的 ROS 集成用例另需加载 H7 工作空间，并将 `H7_WORKSPACE` 指向包含录制地图的工作空间；离屏测试时设置 `QT_QPA_PLATFORM=offscreen`。

```powershell
python -m pip install pytest websockets
$env:PYTHONPATH = "C:\实际H7工作空间\src\H7_pool_cleaning"
python -m pytest -q operator_app/operator_app_189/test
```
