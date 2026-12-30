# F1 统一接口包

`f1_interfaces` 提供水面控制、清洗与定位共用的消息和服务。RTK 驱动通过本包发布接收机状态和串口原文，通过标准 `sensor_msgs/msg/NavSatFix` 发布位置。[RTK 话题](../f1_rtk_driver/README.md#数据约定)

| 类型 | 接口 | 用途 |
|---|---|---|
| msg | `ActuatorCommand` | 执行器指令与租约期限 |
| msg | `ControlState` | 硬件桥控制状态 |
| msg | `WallObservation` | 墙面与周边空间观测 |
| msg | `EdgeTarget` | 固定地图位姿生成的目标边/左墙上下文 |
| msg | `SurveyStatus` | `/f1/survey/status` 的轨迹、配准、固定解和航向有效性、位姿来源、陀螺校准、水域图更新状态、观测数和容量告警。见[水域建图](../f1_mapping_bringup/README.md) |
| msg | `WaterQualityReading` | 单支水质探头的读数、时间和状态，见[水质采集](../f1_operator_gateway/README.md#水质采集) |
| msg | `Wt102Sample` | WT102 串口接收时间、数据流编号、测量类型和 SI 值 |
| msg | `Heading` | 供历史航向录包解码 |
| msg | `RtkStatus` | 接收机串口状态、定位质量、有效性和观测年龄，保留历史航向字段 |
| msg | `RawSentence` | 带 ROS 接收时间的单行串口原文 |
| msg | `EffortPreview` | 旧脉冲控制预览接口；保留类型兼容，当前清洗包不发布 |
| msg | `CleaningStatus` | 旧脉冲控制状态接口；保留类型兼容，当前清洗包不发布 |
| srv | `AcquireControl` | 申请控制租约 |
| srv | `ReleaseControl` | 释放控制租约 |
| srv | `SetInitialPose` | 向泳池定位管理器提交 RViz2 使用的 `map` 坐标初始位姿 |
| srv | `SetLaneSpacing` | 设置下次弓字形巡游的航线间距（米） |
| srv | `SetEdge` | 在任务空闲时为下一次矩形或大 L 任务指定地图起始边 |
| srv | `SetCleaningSpeed` | 启动前设置清洗速度原始整数值 0–100，由控制器映射为前进辅助输出 0–50 |

Python 使用 `from f1_interfaces.msg import ActuatorCommand` 或 `from f1_interfaces.srv import AcquireControl`；依赖包在 `package.xml` 中声明 `f1_interfaces`。

## 接口兼容

`SetCleaningSpeed` 请求字段为 `int32 value`，控制器接受 0–100，响应为 `bool success` 和 `string message`。沿墙前进辅助输出为 `(value + 1) // 2`。

`ActuatorCommand.speed_percent` 为主电机输出百分比，0 仅停止主电机。滚刷和第五路独立。检查 `ControlState` 中的协议版本、兼容性、第五路许可、撤权原因和遥控通道。详见[桥接协议](../f1_nano_bridge/README.md)。

消息或服务定义变化后需一起构建并重启所有依赖节点。历史录包的 RTK 类型见[驱动说明](../f1_rtk_driver/README.md#从驱动内置消息升级)。
