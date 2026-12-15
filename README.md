# AirFlash — ESP32-S3 无线串口 Bridge / 无线烧录器

Laptop (Wi-Fi/TCP) ↔ ESP32-S3-USB-Bridge ↔ 目标 ESP32 (UART + EN/IO0)

- `3335`：**RFC2217**（推荐），esptool / monitor / PlatformIO 直接连，自带复位与改波特率
- `3333`：纯二进制双向透传（TCP ↔ UART1），不解析任何内容
- `3334`：行文本控制命令，控制目标 EN/IO0 与 Bridge 的 UART 波特率

## 1. 硬件接线（官方 12-pin 扩展口）

| 扩展口 Pin | Bridge GPIO | 接到目标 | 说明 |
|---|---|---|---|
| 1 | GND | GND | **必须共地** |
| 8 | IO8 | EN / RST | 低 = 复位（板上 Reset 键同一条线）|
| 9 | IO9 | IO0 / BOOT | 低 = 下载模式（板上 Boot 键同一条线）|
| 12 | IO40 | 目标 TX | Bridge 的 RX |
| 13 | IO41 | 目标 RX | Bridge 的 TX |
| 2 | 3V3 | — | 目标已独立供电时**不要**接，避免两路电源对推 |

注意：

- Pin 3 的 `IO0` 是**模组自己**的 Boot 脚，不是目标的；目标 Boot 是 **IO9**。
- IO8/IO9 配成**开漏**输出：高电平 = 释放（靠目标板 EN/IO0 上的上拉），
  所以板上物理按键被按下时不会和 S3 输出对推。若你的目标板 EN/IO0 没有上拉，
  固件已打开 S3 内部上拉（约 45 kΩ），一般也能工作。
- 烧录过程中不要按板上的 Reset / Boot 键。
- IO40/IO41 不要和目标板上其他外设复用。

## 2. 编译与烧录 Bridge 板

```bash
. ~/Work/esp-idf/export.sh
# 目标已在 sdkconfig.defaults 固定为 esp32s3, set-target 可跳过
idf.py set-target esp32s3
idf.py menuconfig      # AirFlash Configuration: 填 Wi-Fi SSID / 密码
idf.py build
idf.py -p /dev/tty.usbmodemXXXX flash monitor
```

Bridge 板通过 USB 直连模组，默认控制台走 USB-Serial-JTAG（`sdkconfig.defaults` 已设置）。
启动后日志里会打印：

```
I (xxxx) airflash: got ip 192.168.1.50
I (xxxx) airflash: ready: data=192.168.1.50:3333 ctrl=192.168.1.50:3334 rfc2217=192.168.1.50:3335
```

## 3. 控制协议（端口 3334，一行一条，`\n` 结尾）

| 命令 | 作用 | 回复 |
|---|---|---|
| `PING` | 探活 | `OK PONG` |
| `ENTER_BOOT` / `FLASH` / `FLASH_MODE_ON` | 目标进下载模式（EN/IO0 时序）| `OK BOOT` |
| `RESET` / `FLASH_MODE_OFF` | 硬复位目标，运行 APP | `OK RESET` |
| `BAUD <n>` | 改 Bridge 的 UART 波特率 | `OK BAUD <n>` |
| `INFO` | 状态 | `OK INFO ip=… baud=… flash=… client=…` |

为什么控制不放数据口：烧录时数据流是 esptool 的二进制 SLIP 协议，在数据流里
做关键字匹配既可能误判，也会把控制字节写进目标。独立端口是唯一干净的做法。

## 4. 电脑端（macOS / Linux）

Bridge 会把主机名广播成 `airflash.local`（`menuconfig` 里可关、可改名）。macOS 开箱即用；
Linux 需要 `avahi-daemon` + `libnss-mdns`；AP 禁组播时把下面的 `airflash.local` 换成 IP 即可。

### 4.1 看日志（RFC2217）

```bash
# 终端里直接收发
python3 -m serial.tools.miniterm rfc2217://airflash.local:3335 115200

# 或用 IDF 的 monitor（彩色日志、panic 地址解码）
idf.py -p rfc2217://airflash.local:3335 monitor
```

### 4.2 烧录（RFC2217）

```bash
esptool -p rfc2217://airflash.local:3335 chip_id
esptool -p rfc2217://airflash.local:3335 --baud 921600 write_flash 0x0 build/app.bin
```

3335 端口实现了 RFC2217：

- Telnet `SET_CONTROL` 的 DTR/RTS 映射到目标 EN/IO0，esptool 默认的
  `--before default-reset` / `--after hard-reset` 直接可用，不需要 `no-reset`；
- `SET_BAUDRATE` 直接切换 Bridge 的 UART 波特率，921600 也可以用；
- 只支持 8N1；会话断开时释放 EN/IO0，并把波特率恢复为 115200。

注意：

- `rfc2217://` 前缀和端口号都要写全（pyserial 靠 scheme 选协议，且要求 `host:port`）；
- 全局选项（`--baud`、`--chip`）要写在子命令 `write_flash` **前面**；
- pyserial 每发一条 `SET_CONTROL` 要等应答（轮询 50 ms），复位时序比本地串口慢几十毫秒，属正常现象。

### 4.3 备用：socket:// 裸透传（3333）

3333 是纯字节流，没有 DTR/RTS。用这条路径时 esptool 必须加 `--before no-reset --after no-reset`，
并先通过控制口把目标按进下载模式；`tools/airflash.py flash` 会自动完成这三步：

```bash
airflash --host airflash.local flash -- --baud 460800 write_flash 0x0 build/app.bin
```

### 4.4 可选小工具 airflash.py

`tools/airflash.py` 只是便利脚本（纯标准库），RFC2217 能用之后基本只用于诊断和兜底：

```bash
airflash --host airflash.local monitor   # 零依赖看日志（直连 3333）
airflash --host airflash.local info      # 查看 Bridge 状态
airflash --host airflash.local link      # 建 PTY，给只认 /dev/... 的工具用
```

（软链一下就能直接用：`ln -sf "$PWD/tools/airflash.py" ~/.local/bin/airflash`。）

## 5. 设计取舍 / 已知限制

- **单客户端**：数据口同时只服务一个连接，新连接会踢掉旧连接。
- **背压**：TCP→UART 走 UART TX ring buffer（16 KB），满了会阻塞 recv，
  不会丢数据；UART→TCP 若客户端 1 s 不读则断开该客户端（日志场景可接受）。
- **不做流控**：目标 UART 无 RTS/CTS，921600 下如果目标自己输出太猛，
  RX ring（32 KB）溢出会丢日志。需要零丢失就把波特率降下来。
- **没有加密**：TCP 明文，仅在可信局域网使用；后续可加口令或 TLS。

## 6. 配合 PlatformIO（目标工程侧）

Bridge 的 3335 端口是 RFC2217，PlatformIO 的 `upload_port` / `monitor_port` 直接填
`rfc2217://` 地址即可：esptool 的默认复位（`default-reset` / `hard-reset`）和改波特率
都会经 Telnet 协商传到 Bridge，不需要 `extra_scripts` 或包装脚本。

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino

upload_port = rfc2217://airflash.local:3335
monitor_port = rfc2217://airflash.local:3335
upload_speed = 921600
monitor_speed = 115200
```

完整示例见 `examples/platformio/platformio.ini`。注意：

- **必须带 `rfc2217://` 前缀和端口号**。只写 IP 或 `xxx.local` 时 PlatformIO 会把它
  识别成 espota（OTA）上传地址；写成 `socket://…:3333` 则没有 DTR/RTS，烧录前目标
  必须已经在下载模式。
- PlatformIO 传给 esptool 的 `--before default-reset --after hard-reset` 在 RFC2217
  下会变成 `SET_CONTROL` 写 DTR/RTS，Bridge 映射到目标 EN/IO0，自动复位并进下载模式。
- 上传 / monitor 期间不要同时用别的客户端连 3333 或 3335：它们共用同一个数据通道，
  新连接会把旧的踢掉。