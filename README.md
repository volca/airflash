# AirFlash — ESP32-S3 无线串口 Bridge / 无线烧录器

Laptop (Wi-Fi/TCP) ↔ ESP32-S3-USB-Bridge ↔ 目标 ESP32 (UART + EN/IO0)

- 数据口 `3333`：纯二进制双向透传（TCP ↔ UART1），不解析任何内容
- 控制口 `3334`：行文本命令，控制目标 EN/IO0 与 Bridge 的 UART 波特率
- 日志/烧录同一根线：不烧录时就是串口监视器，烧录时由 Bridge 自动做复位时序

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
I (xxxx) airflash: ready: data=192.168.1.50:3333 ctrl=192.168.1.50:3334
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

Bridge 会把自己的主机名广播成 `airflash.local`（`menuconfig` → AirFlash Configuration 里可关、
可改名）。macOS 开箱即用；Linux 需要 `avahi-daemon` + `libnss-mdns`；如果 AP 禁止组播
（公司/guest 网络常见），就退回用 IP。

```bash
python3 tools/airflash.py --host airflash.local info
```

### 4.1 看日志

直接在终端里收发（数据走 stdout，键盘输入会发给目标）：

```bash
python3 tools/airflash.py --host airflash.local monitor
```

需要 `idf.py monitor` 的彩色日志、panic 地址解码，就用 `link` 建一个本地串口
（PTY 只支持 115200，不要用 `-b 921600`）：

```bash
python3 tools/airflash.py --host airflash.local link
# 输出 PTY: /dev/ttys004
idf.py -p /dev/ttys004 monitor
```

或者用 socat（纯透传，不触发烧录）：

```bash
socat -d -d pty,raw,echo=0,link=/tmp/espbridge tcp:192.168.1.50:3333
esptool -p /tmp/espbridge --before no-reset --after no-reset chip_id
```

### 4.2 烧录

```bash
python3 tools/airflash.py --host 192.168.1.50 flash -- \
    --baud 460800 write_flash 0x0 build/app.bin
```

脚本做三件事：控制口 `ENTER_BOOT` → 用 `-p socket://IP:3333` 跑 esptool
（强制 `--before no-reset --after no-reset`）→ 成功后 `RESET` 让目标跑新固件。

关键点：

- `flash` 走 `socket://` 而不是 PTY：pyserial 的 socket 后端会忽略所有串口参数，
  esptool 改波特率时不会去设置本地端口。PTY 在 macOS 上根本没有 460800/921600
  这些速率，esptool 会直接报 `Failed to set baud rate`（目标却已经切过去了）。
- **DTR/RTS 传不过去**，所以必须 `--before no-reset`，复位由 Bridge GPIO 完成。
- 全局选项（`--baud`、`--chip`）要写在子命令 `write_flash` **前面**。
- 选项名用连字符（`no-reset`）是 esptool 5.x 的写法；4.x 只认 `no_reset`，会看到它已弃用的警告。
- 脚本默认调用 PATH 里的 `esptool`（`. export.sh` 之后就有）；找不到时退回
  `python3 -m esptool`，两者都没有会直接报错且**不会动目标**。也可以用
  `--esptool "python3 -m esptool"` 显式指定。
- 921600 也能用：固件在 FLASH 模式下会嗅探 esptool 的 `CHANGE_BAUDRATE`
  命令并同步切换 Bridge 的 UART 波特率（`CONFIG_AIRFLASH_BAUD_FOLLOW`）。
  若高波特率偶发失败，降到 460800 / 115200 即可。
- 目标若是 ESP32（不是 S3）且复位后反复重启，检查 GPIO12/MTDI 在复位瞬间
  的电平（它决定 flash 电压），一般开发板已有下拉。

## 5. 设计取舍 / 已知限制

- **单客户端**：数据口同时只服务一个连接，新连接会踢掉旧连接。
- **背压**：TCP→UART 走 UART TX ring buffer（16 KB），满了会阻塞 recv，
  不会丢数据；UART→TCP 若客户端 1 s 不读则断开该客户端（日志场景可接受）。
- **不做流控**：目标 UART 无 RTS/CTS，921600 下如果目标自己输出太猛，
  RX ring（32 KB）溢出会丢日志。需要零丢失就把波特率降下来。
- **没有加密**：TCP 明文，仅在可信局域网使用；后续可加口令或 TLS。

## 6. 配合 PlatformIO（目标工程侧）

PlatformIO 的 `upload_port` / `monitor_port` 都支持串口 URL，直接填 `socket://` 就能用，
不用建 PTY（PTY 在 macOS 上设不了 460800/921600）：

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino

upload_port = socket://airflash.local:3333
monitor_port = socket://airflash.local:3333
upload_speed = 921600
monitor_speed = 115200

extra_scripts = post:scripts/airflash_pio.py

custom_airflash_host = airflash.local
custom_airflash_bin = airflash
```

`scripts/airflash_pio.py` 用 pre/post action 补上复位（`socket://` 传不了 DTR/RTS）：

```python
import subprocess

Import("env")  # noqa: F821

AIRFLASH = env.GetProjectOption("custom_airflash_bin", "airflash")
HOST = env.GetProjectOption("custom_airflash_host", "airflash.local")


def _run(*args):
    cmd = [AIRFLASH, "--host", HOST] + list(args)
    result = subprocess.run(cmd, capture_output=True, text=True)
    out = (result.stdout + result.stderr).strip()
    if out:
        print("[airflash] " + out.replace("\n", " | "))
    return result.returncode == 0


def before_upload(source, target, env):
    if not _run("boot"):
        raise RuntimeError("airflash: failed to put target into download mode")


def after_upload(source, target, env):
    _run("reset")


env.AddPreAction("upload", before_upload)
env.AddPostAction("upload", after_upload)
```

完整示例见 `examples/platformio/`。注意：

- **必须带 `socket://` 前缀**。只写 IP 或 `xxx.local` 时 PlatformIO 会把它识别成
  espota（OTA）上传地址。
- PlatformIO 会给 esptool 传 `--before default-reset --after hard-reset`，在
  `socket://` 上这些 DTR/RTS 动作都是空操作，真正起作用的是上面两个 hook。
- 上传失败时 post action 不执行，目标会停在下载模式；手动
  `airflash --host airflash.local reset` 即可。
