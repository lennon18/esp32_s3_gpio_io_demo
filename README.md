# ESP32-S3 药柜门控制器

本项目使用 ESP-IDF 5.4.2，实现左右双门药柜电机、NC 常闭限位开关、
ADC 电流保护、急停状态检测、OLED、Wi-Fi STA 和单端口 TCP 长连接通信。
当前现场方案由药店路由器提供 2.4 GHz Wi-Fi，机器人电脑和 ESP32-S3 连接同一
局域网。机器人电脑运行 UDP 发现和 TCP 服务，不需要固定电脑 IP、互联网或 MQTT Broker。
这项方案替代需求说明书 V1.0 中的 MQTT 3.1.1 通信章节；正式验收前应同步修订
需求书和机器人端接口文档，门控及电气安全要求不变。

## 安全规则

- 上电立即关闭当前电机输出，只读取限位，不自动开门或关门。
- 当前固件初始化左右两路 BTS7960；右门硬件默认锁定，只控制左门。
- 初始位置为 `unknown` 时只允许关门归位、停止或查询状态。
- 右门电机和右门限位安装完成后，把 `DOOR_RIGHT_ENABLED` 设为 `1` 即可启用右门。
- A/B 换向前至少停止 200 ms。
- 运动中目标限位连续有效 20 ms 后立即停机，再在断电状态下稳定确认 50 ms；同一门两个限位同时有效会锁存故障。
- 开关门不再按固定运行时间停止，正常动作只在目标限位连续有效后停止。
- 开门持续过流会立即停止并锁存 `OVERCURRENT`。
- 关门持续过流会停止、等待换向保护时间、短时反向释放并锁存 `ANTI_PINCH`。
- 急停辅助触点有效时停止输出并锁存 `ESTOP_ACTIVE`，解除后不会自动恢复动作。
- 门动作执行期间由任务看门狗监控；控制任务卡死会触发复位，复位后不续跑旧动作。
- `stop` 立即关闭左右两路 PWM 和方向输出。
- 左右门独立命令和 `open_all` / `close_all` 批量命令已经启用；右门锁定时，批量命令只控制左门，单独右门命令会被拒绝。

## 文件职责

| 文件 | 职责 |
| --- | --- |
| `main/main.c` | 初始化顺序和串口输入 |
| `main/app_config.c` | menuconfig 默认配置和 NVS 覆盖 |
| `main/comm_auth.c` | 通信 PSK 校验、随机数和 HMAC-SHA256 证明 |
| `main/command_router.c` | 串口/TCP 命令统一路由和重复命令过滤 |
| `main/door_controller.c` | 左右门单任务动作状态机、互锁、限位和停止 |
| `main/door_safety.c` | 急停输入、ADC 零点采样和电流检测 |
| `main/door_status.c` | 线程安全的门状态和故障快照 |
| `main/door_command.c` | 命令名称和结果码定义 |
| `main/door_common.c` | GPIO、LEDC PWM 和紧急停止底层驱动 |
| `main/left_door.c` | 左门固定引脚、方向和运行参数适配 |
| `main/right_door.c` | 右门固定引脚、方向和运行参数适配 |
| `main/wifi_sta.c` | Wi-Fi STA 自动连接和持续重连 |
| `main/tcp_comm.c` | TCP 连接、JSON 分帧、收发队列、重连和定时状态上报 |
| `main/oled_display.c` | OLED 中文状态显示 |
| `tools/door_tcp_server.py` | 机器人电脑端的单端口联调服务器 |

根目录 `CMakeLists.txt` 只构建 `main/` 下的 ESP-IDF 固件。`src/` 是早期 Arduino
Framework 通信草稿，不参与当前固件编译，也不应与 `main/tcp_comm.c` 混用。

## GPIO 分配

| 功能 | GPIO |
| --- | --- |
| 左门 PWM / A / B | `1 / 2 / 3` |
| 右门 PWM / A / B | `4 / 5 / 6` |
| 共享电流检测 ADC1 | `7` |
| 左门开 / 关限位 | `8 / 9` |
| 右门开 / 关限位 | `10 / 11` |
| OLED SDA / SCL | `12 / 13` |
| 急停辅助触点 | `14` |

## 串口命令

```text
status       查询当前状态
netstatus    查询 Wi-Fi、TCP 和服务器配置状态
netcfg show  查询当前路由器配置，不显示密码
netcfg set {"ssid":"Router24G","password":"12345678"}  更新路由器配置并重启
netcfg reset 清除网络 NVS 覆盖，恢复 menuconfig 默认值并重启
netcfg auth {"psk":"64位十六进制密钥"}  写入通信密钥并重启
netcfg auth-reset  清除通信密钥并重启；网络开关门随即禁用
safety       查询急停和 ADC 电流零点/当前偏差
open_left    打开左门
close_left   关闭左门
open_right   打开右门
close_right  关闭右门
open_all     同时打开左右门；右门锁定时只打开左门
close_all    同时关闭左右门；右门锁定时只关闭左门
open         打开左门，兼容旧单门命令
close        关闭左门，兼容旧单门命令
lo / lopen   打开左门的短命令
lc / lclose  关闭左门的短命令
ro / ropen   打开右门的短命令
rc / rclose  关闭右门的短命令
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
open_right
close_right
open_all
close_all
query_status
reset_fault
```

## UDP 发现和 TCP 协议

机器人电脑和 ESP32 连接同一个药店路由器。电脑承担 UDP 发现服务和 TCP 服务，
ESP32 通过 DHCP 获得地址后向 UDP `5000` 端口广播 `DISCOVER_ROBOT`。电脑回复：

```json
{"type":"robot_master","tcp_port":8888}
```

ESP32 使用回复报文的源 IP 和 `tcp_port` 建立 TCP 长连接，因此不需要固定电脑
IP、固定 MAC 或特定网段。发现超时后按退避和随机抖动重新广播；TCP 连接或鉴权
失败后也重新执行发现。UDP 回复本身不可信，只有完成下述双向鉴权后才能接收门命令。
协议不包含 `device_id` 或 `robot_id`，也不使用 MQTT/Broker。

```text
机器人电脑：UDP 服务端监听 0.0.0.0:5000，TCP 服务端监听 0.0.0.0:8888
ESP32：UDP 广播发现后，作为 TCP 客户端连接机器人电脑
```

每个消息都是一行 UTF-8 JSON，以 `\n` 结束。TCP 可能粘包或拆包，双方必须按
换行符分帧，不能把一次 `recv()` 当成一条完整消息。ESP32 接收的单条命令最多
256 字节。`cmd_id` 长度为 1 至 32，只允许英文字母、数字、`-`、`_` 和 `.`。

### TCP 双向鉴权

TCP 建立后先使用每台设备独立的 256 位预共享密钥执行 HMAC-SHA256 挑战应答：

```text
ESP32 -> PC  auth_hello(client_nonce)
PC -> ESP32  auth_challenge(client_nonce, server_nonce, server_proof)
ESP32 -> PC  auth_response(client_proof)
PC -> ESP32  auth_ok
```

双方证明内容分别是 `server|client_nonce|server_nonce` 和
`client|client_nonce|server_nonce`。随机数每次连接重新生成，密钥不在网络上传输。
任一证明错误或 5 秒内未完成鉴权都会关闭连接。ESP32 未配置密钥时保持
`auth_required`，串口门控仍可用，但网络门命令完全禁用。

### 命令和状态

机器人命令固定为：

```json
{"cmd_id":"1001","command":"open_left"}
```

支持的命令包括：

```text
open_left
close_left
open_right
close_right
stop
reset_fault
query_status
open_all
close_all
```

兼容旧单门软件时，`open` 和 `close` 分别等同于 `open_left` 和
`close_left`。当前右门硬件未安装，`CONFIG_DOOR_RIGHT_ENABLED=0`，因此
`open_right` 和 `close_right` 会返回 `fault`；`open_all` 和
`close_all` 会自动按左门命令执行。右门硬件和限位安装完成后，将
`CONFIG_DOOR_RIGHT_ENABLED` 改为 `1` 并重新烧录即可启用真实双门动作。

ESP32 对运动命令先返回执行中状态，触发目标限位或失败后再返回最终状态：

```json
{"cmd_id":"1001","state":"opening"}
{"cmd_id":"1001","state":"opened"}
```

`state` 只使用 `opening`、`opened`、`closing`、`closed`、`stopped`、`fault`。
失败或拒绝统一返回：

```json
{"cmd_id":"1002","state":"fault"}
```

最近 32 条 `cmd_id` 和结果持久化在 NVS。电脑在未收到结果、发送失败或断线重连后，
必须重发完全相同的 `cmd_id`；ESP32 只返回缓存状态，不会重复驱动电机。电脑程序
对同一时刻的运动命令做串行化，并在状态未确认时阻止新的运动命令；`stop` 和
`query_status` 仍可用于恢复确认。

状态在变化时立即上报，并默认每 5 秒上报一次：

```json
{"type":"status","left":"closed","right":"stopped","right_enabled":false,"motor":"stopped","fault":[]}
```

鉴权成功后 ESP32 首先发送 online 消息，随后立即发送状态：

```json
{"type":"online","online":true}
```

ESP32 每 10 秒发送 `{"type":"heartbeat"}`，电脑回复 `{"type":"alive"}`。
30 秒未收到 `alive`，或 TCP keepalive/Socket 检测到断线时，ESP32 关闭连接并重新
执行 UDP 发现和鉴权。通信任务与门控制任务分离；通信异常不会停掉限位检测、
OLED 或门状态机，也不会绕过本地互锁、急停和电流保护。

完整联调必须运行独立目录中的 `Robot_Control.exe`。仓库中的
`tools/door_tcp_server.py` 是未带双向鉴权的早期 TCP 调试工具，不适用于当前协议。
Windows 防火墙需要允许专用网络上的 UDP `5000` 和 TCP `8888` 入站通信。

为防止掉电后丢失命令幂等记录，程序不会在 NVS 初始化异常时自动擦除分区；
此时电机保持关闭，需要维护人员确认数据备份和机器人停机状态后再执行 NVS 维护。

## 配置、编译和烧录

每次打开普通 PowerShell 终端后先执行：

```powershell
cd C:\Users\Godwin\Desktop\esp32_s3_gpio_io_demo
. C:\Espressif\tools\Microsoft.v5.4.2.PowerShell_profile.ps1
```

配置门方向、速度和安全参数：

```powershell
idf.py menuconfig
```

Wi-Fi 凭据和通信密钥不得提交到 Git。设备通过 USB 串口写入 NVS，门停止时依次执行：

```text
netcfg set {"ssid":"Pharmacy_Door_24G","password":"路由器密码"}
netcfg auth {"psk":"与电脑端相同的64位十六进制密钥"}
```

每条设置成功后控制器都会自动重启，因此第二条命令要在第一次重启完成后发送。
命令只更新网络或鉴权键，不会擦除门参数或 `cmd_history`。串口日志会隐藏密码和
PSK 内容。已写入 NVS 的设备以 NVS 为准，不应依赖本机 `sdkconfig` 中的明文配置。

进入：

```text
Door Controller Network and Safety Configuration
```

机器人电脑地址由 UDP 自动发现，不需要在 ESP32 中固定电脑热点 IP。UDP 发现
端口为 `5000`，电脑回复的 TCP 端口通常为 `8888`。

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
`door_cfg` 命名空间覆盖。当前固件使用左右门各自的方向、PWM 和限位参数，
共享限位消抖、换向等待、急停和电流保护参数。开关门正常停止只由对应目标限位
决定；配置结构中的运行时间字段不参与电机停止判断。
现场右门电机暂未安装，默认 `CONFIG_DOOR_RIGHT_ENABLED=0`，因此右门输出和
右门限位检测被锁定；安装右门后再改为 `1`。
启动时会校验 NVS 覆盖值，并把最终采用的完整有效配置同步回 `door_cfg`。
设备已有 `door_cfg` 时以 NVS 为准；因此正式烧录前应一次性确认网络、方向和
安全参数，后续调整应更新对应 NVS 键，不应擦除包含 `cmd_history` 的整个 NVS。
若发现越界、类型错误或阈值关系错误，本次启动会返回
`SAFETY_UNAVAILABLE` 并拒绝电机动作；TCP 状态查询和停止仍可用，修复值
写回后需重新上电复核。

当前限位联调配置默认关闭 GPIO14 急停检测和 GPIO7 电流检测，左右门限位保护
始终启用。接好急停辅助触点和电流传感器并完成阈值标定后，应在 menuconfig
重新启用这两项保护。启用后，急停未接线会按急停有效处理；ADC 初始化或上电
零点采样失败会拒绝动作并返回 `SAFETY_UNAVAILABLE`。

急停主触点必须在硬件上直接切断两路驱动使能或电机电源，`GPIO14` 仅用于
状态检测，不能替代硬切断。电机控制输入也应配置外部下拉，保证复位和
Bootloader 阶段软件尚未启动时驱动保持关闭。

电流阈值单位是相对上电零点的 12 位 ADC 计数差。默认值只用于安全联调，
必须根据实际传感器、电机和门体标定后才能进行正式验收。修改参数后重新执行
`idf.py build` 和 `idf.py -p COM号 flash`。
