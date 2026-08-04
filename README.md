# ESP32-S3 药柜门控制器

本项目使用 ESP-IDF 5.4.2，实现左右药柜门电机、NC 常闭限位开关、
OLED、Wi-Fi STA 和 MQTT 3.1.1 通信。

## 安全规则

- 上电立即关闭两路电机输出，只读取限位，不自动开门或关门。
- 任意时刻只允许一个电机运行。
- 开左门前，右门必须由关门限位确认处于 `closed`。
- 开右门前，左门必须由关门限位确认处于 `closed`。
- 初始位置为 `unknown` 时只允许关门归位、停止或查询状态。
- A/B 换向前至少停止 200 ms。
- 目标限位连续有效 50 ms 后停止；同一门两个限位同时有效会锁存故障。
- 开关门超过配置时间仍未到限位会停止并锁存超时故障。
- `stop` 立即关闭两路 PWM 和全部方向输出。
- 同时开关两扇门的旧命令已经禁用。

## 文件职责

| 文件 | 职责 |
| --- | --- |
| `main/main.c` | 初始化顺序和串口输入 |
| `main/app_config.c` | menuconfig 默认配置和 NVS 覆盖 |
| `main/command_router.c` | 串口/MQTT 命令统一路由和重复命令过滤 |
| `main/door_controller.c` | 单任务动作状态机、互锁、限位、超时和停止 |
| `main/door_status.c` | 线程安全的门状态和故障快照 |
| `main/door_command.c` | 命令名称和结果码定义 |
| `main/door_common.c` | GPIO、LEDC PWM 和紧急停止底层驱动 |
| `main/left_door.c` | 左门引脚、方向、速度和超时 |
| `main/right_door.c` | 右门引脚、方向、速度和超时 |
| `main/wifi_sta.c` | Wi-Fi STA 自动连接和持续重连 |
| `main/mqtt_comm.c` | MQTT 主题、收发、遗嘱和定时状态上报 |
| `main/oled_display.c` | OLED 中文状态显示 |

## 串口命令

```text
status       查询当前状态
lopen        打开左门
lclose       关闭左门
ropen        打开右门
rclose       关闭右门
stop         立即停止两路电机
reset        清除已经消失的故障，不启动电机
oledtest     OLED 显示自检
```

也支持与 MQTT 相同的完整名称：

```text
open_left
close_left
open_right
close_right
query_status
reset_fault
```

## MQTT 协议

设备 ID 默认是 `medicine_cabinet_01`。

```text
订阅  cabinet/{device_id}/command
发布  cabinet/{device_id}/reply
发布  cabinet/{device_id}/status
发布  cabinet/{device_id}/fault
发布  cabinet/{device_id}/online
```

机器人端命令必须使用 QoS 1、Retain=false 和 UTF-8 JSON：

```json
{"cmd_id":"0001","command":"open_left"}
```

正式命令只有：

```text
open_left
open_right
close_left
close_right
stop
reset_fault
query_status
```

应答分为接收和最终结果。相同 `cmd_id` 不会再次执行，只会重发已缓存结果：

```json
{"cmd_id":"0001","stage":"accepted","code":"OK"}
{"cmd_id":"0001","stage":"completed","code":"OK"}
```

失败或拒绝示例：

```json
{"cmd_id":"0002","stage":"rejected","code":"INTERLOCK_BLOCKED"}
{"cmd_id":"0003","stage":"failed","code":"OPEN_TIMEOUT"}
```

状态在变化时立即上报，并默认每 5 秒上报一次：

```json
{"left":"closed","right":"closed","motor":"stopped","fault":[]}
```

`online` 使用 QoS 1 和保留消息。正常连接发布 `{"online":true}`，
异常掉线由 MQTT 遗嘱发布 `{"online":false}`。

## 配置、编译和烧录

每次打开普通 PowerShell 终端后先执行：

```powershell
cd C:\Users\Godwin\Desktop\esp32_s3_gpio_io_demo
. C:\Espressif\tools\Microsoft.v5.4.2.PowerShell_profile.ps1
```

配置 Wi-Fi、MQTT Broker 和设备 ID：

```powershell
idf.py menuconfig
```

进入：

```text
Door Controller Network and Safety Configuration
```

编译、烧录和查看日志：

```powershell
idf.py build
idf.py -p COM14 flash
idf.py -p COM14 monitor
```

退出日志监视器按 `Ctrl+]`。COM 号变化时，只修改命令中的 `COM14`。

## 速度和超时

左门在 `main/left_door.c` 修改：

```c
#define LEFT_OPEN_SPEED_PERCENT 100
#define LEFT_CLOSE_SPEED_PERCENT 100
#define LEFT_OPEN_RUN_MS 8000
#define LEFT_CLOSE_RUN_MS 8000
```

右门在 `main/right_door.c` 修改：

```c
#define RIGHT_OPEN_SPEED_PERCENT 100
#define RIGHT_CLOSE_SPEED_PERCENT 100
#define RIGHT_OPEN_RUN_MS 8000
#define RIGHT_CLOSE_RUN_MS 8000
```

速度范围是 0 到 100，超时单位是毫秒。修改后必须重新执行 `idf.py build`
和 `idf.py -p COM号 flash`。
