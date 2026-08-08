# ESP32-S3 药柜门控制器

本项目使用 ESP-IDF 5.4.2，实现单门药柜电机、NC 常闭限位开关、
ADC 电流保护、急停状态检测、OLED、Wi-Fi STA 和单端口 TCP 长连接通信。
当前现场方案由机器人电脑开启热点并运行 TCP 服务端，不需要互联网或 MQTT Broker。
这项方案替代需求说明书 V1.0 中的 MQTT 3.1.1 通信章节；正式验收前应同步修订
需求书和机器人端接口文档，门控及电气安全要求不变。

## 安全规则

- 上电立即关闭当前电机输出，只读取限位，不自动开门或关门。
- 当前固件只初始化 GPIO1/2/3 单路 BTS7960 输出。
- 初始位置为 `unknown` 时只允许关门归位、停止或查询状态。
- A/B 换向前至少停止 200 ms。
- 目标限位连续有效 50 ms 后停止；同一门两个限位同时有效会锁存故障。
- 开关门不再按固定运行时间停止，正常动作只在目标限位连续有效后停止。
- 开门持续过流会立即停止并锁存 `OVERCURRENT`。
- 关门持续过流会停止、等待换向保护时间、短时反向释放并锁存 `ANTI_PINCH`。
- 急停辅助触点有效时停止输出并锁存 `ESTOP_ACTIVE`，解除后不会自动恢复动作。
- 门动作执行期间由任务看门狗监控；控制任务卡死会触发复位，复位后不续跑旧动作。
- `stop` 立即关闭当前 PWM 和方向输出。
- 右门命令和同时开关两扇门的旧命令已经禁用。

## 文件职责

| 文件 | 职责 |
| --- | --- |
| `main/main.c` | 初始化顺序和串口输入 |
| `main/app_config.c` | menuconfig 默认配置和 NVS 覆盖 |
| `main/command_router.c` | 串口/TCP 命令统一路由和重复命令过滤 |
| `main/door_controller.c` | 单任务动作状态机、互锁、限位和停止 |
| `main/door_safety.c` | 急停输入、ADC 零点采样和电流检测 |
| `main/door_status.c` | 线程安全的门状态和故障快照 |
| `main/door_command.c` | 命令名称和结果码定义 |
| `main/door_common.c` | GPIO、LEDC PWM 和紧急停止底层驱动 |
| `main/left_door.c` | 当前单门固定引脚和运行参数适配 |
| `main/right_door.c` | 右门历史适配，当前未加入编译，保留给后续恢复双门 |
| `main/wifi_sta.c` | Wi-Fi STA 自动连接和持续重连 |
| `main/tcp_comm.c` | TCP 连接、JSON 分帧、收发队列、重连和定时状态上报 |
| `main/oled_display.c` | OLED 中文状态显示 |
| `tools/door_tcp_server.py` | 机器人电脑端的单端口联调服务器 |

## GPIO 分配

| 功能 | GPIO |
| --- | --- |
| 单门 PWM / A / B | `1 / 2 / 3` |
| 右门预留 PWM / A / B | `4 / 5 / 6`，当前不初始化 |
| 共享电流检测 ADC1 | `7` |
| 单门开 / 关限位 | `8 / 9` |
| 右门预留开 / 关限位 | `10 / 11`，当前不读取 |
| OLED SDA / SCL | `12 / 13` |
| 急停辅助触点 | `14` |

## 串口命令

```text
status       查询当前状态
netstatus    查询 Wi-Fi、TCP 和服务器配置状态
safety       查询急停和 ADC 电流零点/当前偏差
open         打开单门
close        关闭单门
lopen        打开单门，兼容旧左门命令
lclose       关闭单门，兼容旧左门命令
stop         立即停止当前电机
reset        清除已经消失的故障，不启动电机
oledtest     OLED 显示自检
```

也支持与机器人 TCP 协议相同的完整名称：

```text
open
close
open_left
close_left
query_status
reset_fault
```

## 机器人单端口 TCP 协议

机器人电脑同时承担热点和 TCP 服务端，ESP32 连接热点后主动连接电脑热点网卡
IP 的 `5000` 端口。一个连接同时传输命令、回执、状态和故障，不使用第二端口，
也不使用 MQTT Broker。设备 ID 默认是 `medicine_cabinet_01`。

```text
机器人电脑：TCP 服务端，监听 0.0.0.0:5000
ESP32：TCP 客户端，连接 <电脑热点网卡 IP>:5000
```

每个消息都是一行 UTF-8 JSON，以 `\n` 结束。TCP 可能粘包或拆包，双方必须按
换行符分帧，不能把一次 `recv()` 当成一条完整消息。ESP32 接收的单条命令最多
256 字节。`cmd_id` 长度为 1 至 32，只允许英文字母、数字、`-`、`_` 和 `.`。
机器人命令格式：

```json
{"type":"command","protocol_version":1,"cmd_id":"0001","command":"open"}
```

为兼容原命令格式，ESP32 当前也接受省略 `type` 和 `protocol_version` 的命令；
新机器人软件应始终发送这两个字段。

正式命令只有：

```text
open
close
stop
reset_fault
query_status
```

`open_left` 和 `close_left` 当前仍作为旧机器人软件兼容别名，作用等同于
`open` 和 `close`；`open_right` 和 `close_right` 已禁用。

应答分为接收和最终结果。最近 32 条 `cmd_id` 和结果持久化在 NVS；
相同 `cmd_id` 不会再次执行，只会重发已缓存结果：

```json
{"type":"reply","protocol_version":1,"device_id":"medicine_cabinet_01","cmd_id":"0001","stage":"accepted","code":"OK"}
{"type":"reply","protocol_version":1,"device_id":"medicine_cabinet_01","cmd_id":"0001","stage":"completed","code":"OK"}
```

失败或拒绝示例：

```json
{"type":"reply","protocol_version":1,"device_id":"medicine_cabinet_01","cmd_id":"0002","stage":"rejected","code":"INTERLOCK_BLOCKED"}
{"type":"reply","protocol_version":1,"device_id":"medicine_cabinet_01","cmd_id":"0003","stage":"failed","code":"OVERCURRENT"}
```

状态在变化时立即上报，并默认每 5 秒上报一次：

```json
{"type":"status","protocol_version":1,"device_id":"medicine_cabinet_01","left":"closed","right":"unknown","motor":"stopped","fault":[]}
```

TCP 建立后 ESP32 首先发送 online 消息，随后立即发送状态：

```json
{"type":"online","protocol_version":1,"device_id":"medicine_cabinet_01","online":true}
```

TCP 没有 MQTT 遗嘱。机器人电脑应在 socket 断开时立即标记设备离线；若连续
15 秒没有收到有效消息，也应主动关闭该连接并标记离线。ESP32 启用了 TCP
keepalive，并会自动重连。通信断开不会继续执行或重放网络命令，也不会绕过
本地限位、互锁、急停和电流保护。

机器人发送命令后应等待 `accepted`/`rejected`。超时或断线后如果需要确认结果，
必须用原来的 `cmd_id` 重发，不能换新 ID；ESP32 会返回持久化结果而不重复动作。
机器人不得在重连后自动重放没有人工或业务逻辑确认的旧命令。

电脑端联调服务器：

```powershell
python tools\door_tcp_server.py --port 5000
```

它监听所有本机 IPv4 网卡，并提供 `open`、`close`、`lo`、`lc`、`stop`、
`reset` 和 `status` 命令。Windows 第一次运行时应允许 Python 在专用网络通信，并确认入站
TCP 5000 端口未被防火墙阻止。实际热点网卡 IP 用 `ipconfig` 查询后写入 ESP32
配置，不能固定假设为 `192.168.137.1`。

为防止掉电后丢失命令幂等记录，程序不会在 NVS 初始化异常时自动擦除分区；
此时电机保持关闭，需要维护人员确认数据备份和机器人停机状态后再执行 NVS 维护。

## 配置、编译和烧录

每次打开普通 PowerShell 终端后先执行：

```powershell
cd C:\Users\Godwin\Desktop\esp32_s3_gpio_io_demo
. C:\Espressif\tools\Microsoft.v5.4.2.PowerShell_profile.ps1
```

配置 Wi-Fi、机器人电脑 TCP 地址、端口和设备 ID：

```powershell
idf.py menuconfig
```

进入：

```text
Door Controller Network and Safety Configuration
```

其中 `Robot computer TCP server address` 当前保持为空，收到实际电脑热点网卡 IP
后再填写；端口默认 `5000`。地址为空时只禁用机器人远程通道，本地串口、门状态
检测和全部硬件安全保护仍然运行。

编译、烧录和查看日志：

```powershell
idf.py build
idf.py -p COM14 flash
idf.py -p COM14 monitor
```

退出日志监视器按 `Ctrl+]`。COM 号变化时，只修改命令中的 `COM14`。

## 门控和安全配置

所有运行参数在 `idf.py menuconfig` 的
`Door Controller Network and Safety Configuration` 中修改，也可由 NVS 的
`door_cfg` 命名空间覆盖。当前单门固件使用左门方向、左门 PWM、限位电平与
消抖、换向等待、急停和电流保护参数。开关门正常停止由目标限位决定。
右门方向、PWM 和运行时间配置暂时保留在配置结构中，但当前不参与初始化和动作。
启动时会校验 NVS 覆盖值，并把最终采用的完整有效配置同步回 `door_cfg`。
空的 TCP 服务器地址不会保存为 NVS 覆盖值，便于之后写入实际热点网卡 IP。
设备已有 `door_cfg` 时以 NVS 为准；因此正式烧录前应一次性确认网络、方向和
安全参数，后续调整应更新对应 NVS 键，不应擦除包含 `cmd_history` 的整个 NVS。
若发现越界、类型错误或阈值关系错误，本次启动会返回
`SAFETY_UNAVAILABLE` 并拒绝电机动作；TCP 状态查询和停止仍可用，修复值
写回后需重新上电复核。

默认安全接线：共享电流传感器输出接 `GPIO7`（ADC1），急停 NC 辅助触点接
`GPIO14`，使用内部上拉且高电平表示急停。急停未接线会按急停有效处理；
ADC 初始化或上电零点采样失败会拒绝动作并返回 `SAFETY_UNAVAILABLE`。
该状态也会锁存到故障上报中，不能以空故障列表继续运行。

急停主触点必须在硬件上直接切断两路驱动使能或电机电源，`GPIO14` 仅用于
状态检测，不能替代硬切断。电机控制输入也应配置外部下拉，保证复位和
Bootloader 阶段软件尚未启动时驱动保持关闭。

电流阈值单位是相对上电零点的 12 位 ADC 计数差。默认值只用于安全联调，
必须根据实际传感器、电机和门体标定后才能进行正式验收。修改参数后重新执行
`idf.py build` 和 `idf.py -p COM号 flash`。
