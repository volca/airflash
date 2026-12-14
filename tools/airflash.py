#!/usr/bin/env python3
"""
AirFlash 主机端助手 (macOS / Linux)

monitor 把桥的 TCP 数据口直接接到终端 (stdout/stdin);
link 把它伪装成本地串口 (PTY) 交给 idf.py monitor / esptool;
flash 先通过控制口触发目标进入下载模式, 再跑 esptool。

用法:
    python3 tools/airflash.py --host airflash.local monitor     # 终端里直接收发
    python3 tools/airflash.py --host airflash.local link        # 建 PTY 给 idf.py monitor 用
    python3 tools/airflash.py --host airflash.local flash -- write_flash 0x0 build/app.bin
    python3 tools/airflash.py --host 192.168.1.50 reset
    python3 tools/airflash.py --host 192.168.1.50 info

说明:
  * esptool 通过裸 TCP / PTY 拿不到 DTR/RTS, 所以这里强制加
    --before no-reset --after no-reset, 复位完全由桥的 GPIO 完成。
  * 不要自己再传 -p/--port, 本脚本会自己拼地址:
    flash 用 socket://host:port 直连 (不走 PTY, 因为 PTY 设不了 460800/921600),
    link 用 PTY 路径。
"""

import argparse
import importlib.util
import os
import pty
import select
import shutil
import socket
import subprocess
import sys
import termios
import threading
import time
import tty

DEFAULT_DATA_PORT = 3333
DEFAULT_CTRL_PORT = 3334


class CtrlClient:
    """控制口客户端: 一条命令一个短连接。"""

    def __init__(self, host, port, timeout=15.0):
        self.host = host
        self.port = port
        self.timeout = timeout

    def command(self, line):
        with socket.create_connection((self.host, self.port), timeout=self.timeout) as sock:
            sock.settimeout(self.timeout)
            sock.sendall(line.encode("ascii") + b"\n")
            buf = b""
            while b"\n" not in buf:
                chunk = sock.recv(256)
                if not chunk:
                    break
                buf += chunk
        return buf.decode("ascii", "replace").strip()


class PtyTcpBridge:
    """PTY <-> TCP 双向转发。数据口是纯二进制, 这里不解析任何内容。"""

    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=10)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.master, self.slave = pty.openpty()
        tty.setraw(self.master)
        tty.setraw(self.slave)
        self.path = os.ttyname(self.slave)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._pump, daemon=True)
        self._thread.start()

    def _pump(self):
        while not self._stop.is_set():
            try:
                readable, _, _ = select.select([self.master, self.sock], [], [], 0.2)
            except (OSError, ValueError):
                break

            for fd in readable:
                if fd is self.master:
                    try:
                        data = os.read(self.master, 4096)
                    except OSError:
                        # 没有进程打开 PTY 从端时会这样, 等一会儿再说
                        time.sleep(0.05)
                        continue
                    if data:
                        try:
                            self.sock.sendall(data)
                        except OSError:
                            self._stop.set()
                            return
                else:
                    try:
                        data = self.sock.recv(4096)
                    except OSError:
                        data = b""
                    if not data:
                        self._stop.set()
                        return
                    try:
                        os.write(self.master, data)
                    except OSError:
                        pass

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1.0)
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass
        try:
            self.sock.close()
        except OSError:
            pass


def cmd_monitor(args):
    """把 TCP 数据直接写到终端, 同时把键盘输入发给目标。"""
    sock = socket.create_connection((args.host, args.data_port), timeout=10)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    stdin_fd = sys.stdin.fileno()
    saved = None
    if sys.stdin.isatty():
        # cbreak 而不是 raw: 字符立刻送到目标, 但 Ctrl-C 仍然有效
        saved = termios.tcgetattr(stdin_fd)
        tty.setcbreak(stdin_fd)

    print(f"[airflash] connected to {args.host}:{args.data_port}, Ctrl-C to quit",
          file=sys.stderr)

    stdin_open = True
    try:
        while True:
            watch = [sock] + ([stdin_fd] if stdin_open else [])
            readable, _, _ = select.select(watch, [], [], 0.2)

            if stdin_fd in readable:
                data = os.read(stdin_fd, 1024)
                if not data:
                    stdin_open = False
                else:
                    try:
                        sock.sendall(data)
                    except OSError:
                        break

            if sock in readable:
                try:
                    data = sock.recv(4096)
                except OSError:
                    break
                if not data:
                    print("\n[airflash] bridge closed the connection", file=sys.stderr)
                    break
                os.write(sys.stdout.fileno(), data)

    except KeyboardInterrupt:
        pass
    finally:
        if saved is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, saved)
        sock.close()


def cmd_link(args):
    """建一对 PTY, 把从端路径交给 idf.py monitor / esptool。"""
    bridge = PtyTcpBridge(args.host, args.data_port)
    print(f"[airflash] PTY: {bridge.path}", flush=True)
    print(f"[airflash] 例如: idf.py -p {bridge.path} monitor")
    print("[airflash] Ctrl-C 退出")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.close()


def resolve_esptool(spec):
    """把 --esptool 解析成 argv。优先用 PATH 里的命令 (如 export.sh 装好的 esptool),
    找不到且写的就是 'esptool' 时, 退回当前解释器的 python -m esptool。"""
    parts = spec.split()
    if not parts:
        return None
    if shutil.which(parts[0]):
        return parts
    if len(parts) == 1 and parts[0] == "esptool":
        try:
            if importlib.util.find_spec("esptool") is not None:
                return [sys.executable, "-m", "esptool"]
        except (ImportError, ValueError):
            pass
    return None


def cmd_flash(args):
    esptool_cmd = resolve_esptool(args.esptool)
    if esptool_cmd is None:
        print(f"[airflash] 找不到 esptool: {args.esptool}\n"
              "           先执行 . ~/Work/esp-idf/export.sh, 或用 --esptool 指定",
              file=sys.stderr)
        return 2

    ctrl = CtrlClient(args.host, args.ctrl_port, args.timeout)

    reply = ctrl.command("ENTER_BOOT")
    print(f"[airflash] {reply}")
    if not reply.startswith("OK"):
        print("[airflash] 目标没有进入下载模式, 中止", file=sys.stderr)
        return 1

    # 直接用 socket:// 交给 pyserial: 它忽略所有串口参数, esptool 改波特率时
    # 不会去设置本地端口 (PTY 根本没有 460800/921600 这些速率, 会 FatalError)。
    # 真正的速率由桥嗅探 CHANGE_BAUDRATE 后切 UART 完成。
    port = f"socket://{args.host}:{args.data_port}"
    print(f"[airflash] port: {port}")

    extra = list(args.esptool_args)
    if extra and extra[0] == "--":
        extra = extra[1:]

    cmd = esptool_cmd + [
        "-p", port,
        # esptool >= 5.0 用连字符; 4.x 只认 no_reset
        "--before", "no-reset",
        "--after", "no-reset",
    ] + extra
    print("[airflash] $ " + " ".join(cmd))

    rc = 1
    try:
        rc = subprocess.call(cmd)
    except FileNotFoundError:
        print(f"[airflash] 找不到 esptool: {args.esptool}", file=sys.stderr)

    if args.reset_after:
        print(f"[airflash] {ctrl.command('RESET')}")

    return rc


CTRL_COMMANDS = {
    "ping": "PING",
    "reset": "RESET",
    "boot": "ENTER_BOOT",
    "info": "INFO",
}


def cmd_simple(args):
    ctrl = CtrlClient(args.host, args.ctrl_port, args.timeout)
    print(ctrl.command(CTRL_COMMANDS[args.action]))
    return 0


def main():
    parser = argparse.ArgumentParser(description="AirFlash 主机端助手")
    parser.add_argument("--host", required=True, help="桥的 IP 或 airflash.local")
    parser.add_argument("--data-port", type=int, default=DEFAULT_DATA_PORT)
    parser.add_argument("--ctrl-port", type=int, default=DEFAULT_CTRL_PORT)
    parser.add_argument("--timeout", type=float, default=15.0)

    sub = parser.add_subparsers(dest="action", required=True)

    sub.add_parser("monitor", help="在终端里直接收发目标串口")
    sub.add_parser("link", help="建立 PTY 并保持, 用 idf.py monitor / esptool 连它")

    p_flash = sub.add_parser("flash", help="进入下载模式 + 跑 esptool + 复位")
    p_flash.add_argument("--esptool", default="esptool",
                         help="esptool 启动命令, 默认用 PATH 里的 'esptool'")
    p_flash.add_argument("--keep-boot", dest="reset_after", action="store_false",
                         help="烧完不复位, 留在下载模式")
    p_flash.add_argument("esptool_args", nargs=argparse.REMAINDER,
                         help="传给 esptool 的参数, 例如 -- write_flash 0x0 app.bin")

    for name in ("reset", "boot", "info", "ping"):
        sub.add_parser(name, help=f"发送 {name.upper()} 控制命令")

    args = parser.parse_args()

    if args.action == "monitor":
        return cmd_monitor(args)
    if args.action == "link":
        return cmd_link(args)
    if args.action == "flash":
        if not args.esptool_args:
            print("缺少 esptool 参数, 例如: flash -- write_flash 0x0 app.bin", file=sys.stderr)
            return 2
        return cmd_flash(args)

    return cmd_simple(args)


if __name__ == "__main__":
    sys.exit(main())