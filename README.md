# Robot_Control

Windows 机器人电脑端程序。机器人电脑与 ESP32-S3 连接同一个药店路由器后，
程序监听 UDP `5000` 和 TCP `8888`。ESP32 通过 UDP 自动发现电脑，再建立经过
HMAC-SHA256 双向鉴权的 TCP 长连接。协议不使用 MQTT、Broker、固定电脑 IP、
`device_id` 或多设备管理。

## 网络条件

- ESP32-S3 只支持 2.4 GHz Wi-Fi；电脑和 ESP32 必须位于同一子网。
- 路由器应关闭 AP Isolation、客户端隔离和访客网络隔离。
- Windows 防火墙应允许专用网络上的 UDP `5000` 和 TCP `8888` 入站通信。
- 电脑和 ESP32 均可使用 DHCP，电脑 IP 改变后 ESP32 会重新发现。

## 通信密钥

每套机器人生成一个独立的 256 位随机密钥。示例 PowerShell 生成命令：

```powershell
$bytes = New-Object byte[] 32
[Security.Cryptography.RandomNumberGenerator]::Fill($bytes)
$psk = [Convert]::ToHexString($bytes).ToLowerInvariant()
$env:ROBOT_CONTROL_PSK = $psk
```

通过 ESP32 USB 串口写入同一个值：

```text
netcfg auth {"psk":"这里填写$psk的64位十六进制值"}
```

ESP32 将密钥保存到 NVS，电脑端从 `ROBOT_CONTROL_PSK` 环境变量读取。程序不打印
密钥；环境变量缺失或格式错误时拒绝启动。正式部署应由机器人服务的安全配置注入
该环境变量，不要把真实密钥写入源码、CMake、命令行参数或 Git。

## 协议

UDP 请求和回复：

```text
DISCOVER_ROBOT
```

```json
{"type":"robot_master","tcp_port":8888}
```

TCP 每条消息是一行 JSON，以 `\n` 结尾。鉴权成功后电脑发送：

```json
{"cmd_id":"1001","command":"open_left"}
```

ESP32 返回执行中状态和最终状态：

```json
{"cmd_id":"1001","state":"opening"}
{"cmd_id":"1001","state":"opened"}
```

状态值为 `opening`、`opened`、`closing`、`closed`、`stopped` 或 `fault`。ESP32
每 10 秒发送 `{"type":"heartbeat"}`，电脑回复 `{"type":"alive"}`。

电脑端对运动命令串行化。未收到最终状态或连接中断时保留原 `cmd_id`，重连并完成
鉴权后使用同一 `cmd_id` 重发；ESP32 的 NVS 幂等记录会返回已有结果而不重复动作。
运动结果不确定时，新的运动命令会被阻止，直到收到 `motor=stopped` 的状态。

## 编译和测试

```powershell
$env:PATH = "C:\msys64\ucrt64\bin;C:\msys64\usr\bin;$env:PATH"
cmake -S . -B build_mingw -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build_mingw -j 4
ctest --test-dir build_mingw --output-on-failure
```

生成的独立程序位于：

```text
build_mingw\Robot_Control.exe
```

## 手动控制

先设置 `ROBOT_CONTROL_PSK`，再运行：

```powershell
.\build_mingw\Robot_Control.exe
```

可用命令：

```text
open_left / lo       打开左门
close_left / lc      关闭左门
open_right / ro      打开右门
close_right / rc     关闭右门
open_all / oa        同时打开左右门
close_all / ca       同时关闭左右门
stop / s             立即停止
status / st          查询状态
reset                清除已经消失的故障
clients              查看连接和鉴权状态
pending              查看等待结果的命令
last                 查看最近一条 ESP32 消息
quit                 退出
```

右门硬件未启用时，单独的右门命令由 ESP32 门控逻辑拒绝；电脑端不会绕过该限制。

## 机器人程序调用

网络模块构建为 `robot_control_core` 静态库。机器人业务流程可以调用异步接口：

```cpp
auto resultFuture = manager.sendCommandAsync("open_left");
robot_control::CommandResult result = resultFuture.get();
if (!result.succeeded() || result.state != "opened") {
    // 中止本次取药流程并进入故障处理。
}
```

只有收到 ESP32 的最终 `opened` 或 `closed` 状态才能判定门动作成功，Socket 发送
成功不等于门已经动作。后台运行可使用 `Robot_Control.exe --headless`；该模式继续
执行 UDP/TCP、鉴权、心跳和自动重连，但不读取键盘命令。

`json_protocol_tests` 覆盖协议边界；`robot_manager_tests` 使用真实 Windows UDP/TCP
Socket 模拟 ESP32，覆盖未鉴权拒绝、双向鉴权、心跳、命令完成、断线重连、同 ID
重发和超时恢复。
