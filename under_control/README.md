# H7 水下手动控制服务

Windows App 同时连接水面 `:8765` 与水下 `:8766`。本服务在同一台 Nano 上运行，集成水下网络网关、控制会话和 RS485 桥接，不依赖 ROS，也不占用 F103 串口。

2026-11-12 已部署至 `192.168.1.188`，新服务开机启用，旧 `nano-h7-bridge.service` 已停止并禁用。H7 适配器缺席时稳定待机，详细状态、验证范围及备份路径见[部署记录](../docs/UNDER_CONTROL_NANO_DEPLOYMENT.md)。新增缺席启动/模拟拔插测试后，水下服务测试为 35 项通过。

机器人 A 的水面控制板为 F103。直连 Nano 的黑色和蓝色水下板使用同一套共享 RS485 V4 协议（版本字节 `0x42`）。两套固件分别在 [黑色 H7](../under/black/H7_under/README.md) 与 [蓝色 H7](../under/blue/H7_under_blue/README.md)。上述 2026-11-12 记录对应当时的 V6 服务。

## 启动与部署

水下板 UART8 的板载 RS485 接 USB 转换器，115200、8N1。可在 `/etc/under-control.env` 选择 `UNDER_SERIAL_PORT=auto_ch340`。服务对空闲的 `1a86:7523` 候选只接收，识别到带有效 CRC、机型和板端身份的 V4 单机轮询后才应答。水质和 RTK 可共用这种型号的转换器；连续输出非 H7 数据的候选会被释放并暂缓重试，让扫描继续到其他候选。显式串口路径也使用同一协议识别逻辑。设备缺席时服务继续监听 8766 并重试。

在 Nano 工作空间根目录安装依赖并启动无串口服务（此时 App 始终禁止水下运动）：

```bash
python3 -m pip install -r under_control/requirements.txt
python3 -m under_control --bind 0.0.0.0
```

核对实际设备身份、已有 H7 服务和进程占用后使用稳定设备路径。只指定串口时，服务识别到水下板轮询后回复中位命令，运动保持禁用。以下设备路径需替换：

```bash
python3 -m under_control --bind 0.0.0.0 --serial-port /dev/serial/by-id/实际H7适配器
# 允许新的人工操作；启动或重连不会自动运动。
python3 -m under_control --bind 0.0.0.0 --serial-port /dev/serial/by-id/实际H7适配器 --motion-enabled
```

开机服务模板使用 `nvidia` 和 `/home/nvidia/surface_ws`；现场不同需修改 unit。编辑 `deploy/under-control.env.example` 的设备路径，将它安装为 `/etc/under-control.env`，将 `deploy/under-control.service` 安装到 `/etc/systemd/system/`。确认旧进程已释放同一串口后执行：

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now under-control.service
journalctl -u under-control.service -n 100 --no-pager
```

模板默认 `UNDER_MOTION_ENABLED=false`。核验停止握手与板端反馈后，设置为 `true` 并重启此服务才允许运动。2026-11-12 实际部署的配置已为 `true`，但当时 H7 缺席，尚未完成实机握手与运动验收；不要用模板覆盖现有配置。首次安装、升级和排查命令见 [Nano 部署指南](../DEPLOY_NANO.md#水下-h7独立服务与可选设备自启动)。停止并禁用 `under-control.service` 即可撤销部署，水面 `f1-operator.service` 不依赖它；恢复旧 H7 服务前先核对串口已释放。网络用于现有可信局域网，未增加登录或 TLS。

## App 操作

```powershell
python operator_app/main.py --url ws://Nano地址:8765
# 水下默认同一地址的 8766，也可指定：
python operator_app/main.py --url ws://Nano地址:8765 --under-url ws://Nano地址:8766
python operator_app/main.py --mock
python operator_app/main.py --url ws://Nano地址:8765 --surface-only
```

- 水面 W/A/S/D；水下 ↑/↓/←/→ 和箭头按钮，按住运动、松开停止。←/→ 是转向。同台同时按多个方向键输出 STOP；两台按键独立。
- 两台各有百分比和停止按钮。驾驶时按空格、顶部“两台手动停止”、窗口失焦、输入框获得焦点、触摸取消、日志导出或退出均撤销两台手动意图。编辑文本或数值时，方向键和空格交给输入控件，不触发驾驶；进入编辑前已清除两台意图。
- 水面自动任务仅锁定水面手动控制；水下仍可操作。一台断线、过期或控制源变化只清除该台旧操作。
- “两台手动停止”不取消水面自动任务，需使用任务暂停/取消；也不能覆盖 H7 遥控接管，需遥控器回中停车。
- 蓝色板和黑色板的电机混控由各自固件实现。面板显示识别的机型、控制源、处理结果，以及匹配到 ACK 的方向和输出幅度。0% 或松键恢复中位。

## 会话与时序

在本机 F103 水面船的独立水下链路上，黑色（机型 1）和蓝色（机型 2）水下 H7 均使用地址 2。水下板进入备用主站模式后约每 160 ms 发出一次 `05` 轮询。整帧 62 字节，其中 40 字节为节点报告。Nano 使用地址 3，仅在当前授权时隙内回复一次 `06`。应答回显轮询序号，包含 4 字节板端启动编号、20 字节命令和 24 个零字节，整帧 70 字节。下位机从轮询开始计时，75 ms 内才接受应答。

首次应答登记主机身份。后续命令绑定板端 boot、epoch 和递增的命令序号。水下板完成上电准备并连续接受至少 300 ms 的中位命令后置 armed。服务只有在下一次状态报告确认本控制代次的中位命令、控制源为 Nano、板端就绪且结果为 OK 时，才向操作台开放运动。V4 回传确认序号；界面的已确认目标来自对应的本机已发命令。

App 与服务的输入有效期为 250 ms。串口回报超过 400 ms 失效，固件对有效主机命令也有 400 ms 看门狗。超时、换机、启动编号或 epoch 改变、丢失 ACK 和遥控接管都会撤销旧运动。常规停止在下一次授权时隙回复中位，保留遥控优先权。

WebSocket 首包使用 `{"op":"hello","version":1,"protocol":"under-operator-v1","device":"h7_under_v4"}`，服务返回 `firmware_protocol_version=66`。手动操作使用已有的 `manual_input` / `manual_stop` 接口。10 Hz 遥测包含机型、板端启动编号、控制代次、来源、armed/result、回报年龄、确认序号、已确认目标和 IMU 状态。板卡固件、Nano 服务和机器人 A 操作台需使用相配版本。

## 验证

```bash
python3 -m pytest under_control/test -q
QT_QPA_PLATFORM=offscreen python3 -m pytest operator_app/test -q
```

测试覆盖现场原始 V4 帧、错误 CRC、分包、ACK 和控制代次。黑、蓝两个本地固件分别使用 gcc 编译通信、控制和电机源码，与串口伪终端、WebSocket 和 Qt 操作台离线联测。缺少相应固件源目录时，pytest 会报告跳过。

2026-11-12 分阶段验证记录：

- 初始双机版本：服务相关 34 项与 App 110 项在 Linux 合计 144 项通过、无跳过；真实 Windows 的 App 110 项通过。exe 完成原生 mock 启动和正常退出，此阶段尚未部署 Nano。
- 增加 H7 缺席启动与模拟拔插处理后：单独重跑水下服务测试，35 项通过；此阶段未重跑 App 联合测试。
- 随后已完成 Nano 部署及约 12 秒、123 条无 H7 遥测检查，旧 H7 桥已停用，详见[部署记录](../docs/UNDER_CONTROL_NANO_DEPLOYMENT.md)。没有连接实际 H7 串口或驱动电机，也未通过重启 Nano 验证开机过程。

受限沙箱无法正常完成本机 asyncio/socket 测试，上述网络与 PTY 测试在允许本机套接字的执行环境完成。Windows 分发包中的构建信息是打包时的快照，不表示后续 Nano 部署状态。

实机验收项目包括两种机型的识别与停止握手、方向、松键停车、拔插与重新握手，以及水质和 RTK 同时在线时的端口发现。

2026-12-01，针对新版固件完成离线联测。黑色、蓝色 H7 的实际 C 源码分别编译后，通过授权轮询、停止握手、四方向、ACK、超时及虚拟串口/WebSocket/Qt 链路测试。加载 ROS 工作区与本机 Qt 后，`under_control/test` 和 `operator_app/test` 共 191 项通过，无跳过，其中包含对静默水质适配器和持续输出 GNSS 的模拟检查。联测使用 Nano 直连线的被动抓包帧作协议样本。

当日 16:55 已将 V4 服务部署到 `192.168.1.188`。Nano 本机通过 31 项协议及无串口服务测试。更新后 `under-control.service` 已启用自启动并监听 8766，自动识别等待 H7 接入。部署时两只 CH340 分别由 RTK 和水质进程占用，实际 H7 双向握手与动作仍待接回板卡验证。Windows 端使用本次更新的机器人 A 操作台。
