"""Local NEX 67 control bridge. Run only on a trusted LAN with the operator present."""
from trace_recorder import TraceRecorder
import asyncio
import errno
import fcntl
import glob
import json
import os
import re
import secrets
import socket
import subprocess
import termios
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

WRITE = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
SERVICE = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
PAGE = Path(__file__).with_name("控制台.html")
SERIAL = {"ready": "P", "sense": "B", "follow": "F"}
RADIO = {"light": "ON", "arm": "MARM", "scan": "MRUN", "red": "RGB 255 0 0",
         "blue": "RGB 0 0 255", "green": "RGB 0 255 0", "white": "RGB 255 255 255",
         "solid": "MODE SOLID", "breathe": "MODE BREATHE", "chase": "MODE CHASE", "rainbow": "MODE RAINBOW"}
clock = time.monotonic


class LinkError(RuntimeError):
    pass


class Desk:
    def __init__(self, port, ble):
        self.port, self.ble = port, ble
        self.trace = TraceRecorder(Path(__file__).resolve().parent.parent/"records"/"FOLLOW_SERIAL_TRACES")
        self.bits = {}
        self.target = None
        self.owner = ""
        self.lease = self.report = self.block_until = 0
        self.busy = self.stopping = self.settling = self.locked = False
        self.notice = "等待读取固件状态"
        self.firmware = ""
        self.epoch = 0
        self.last_stop_request = ""

    def line(self, s):
        self.trace.put("serial_rx", s)
        if s.startswith(("v110 READY=",)):
            self.firmware = s.split()[0]
            self.bits.update(dict(re.findall(r"(\w+)=([\w,/]+)", s)))
            self.report = clock()
        elif s.startswith(("v110 | READING=",)):
            self.bits.update(dict(re.findall(r"(READING|FOLLOW)=(\d)", s)))
        elif s.startswith("MODE ACK"):
            self.settling = True
            self.notice = "测距准备中，约 5 秒"
        elif s.startswith("READING 8x8"):
            self.settling = False
            self.notice = "测距已开始"
        elif s.startswith("TARGET "):
            m = re.search(r"row=([\d.]+) col=([\d.]+) mm=(\d+)", s)
            if m:
                if self.notice == "目标暂失":
                    self.notice = "已重新测到目标"
                self.target = (clock(), float(m[1]), float(m[2]), int(m[3]))
        elif s.startswith(("STOP ALL", "v110 BLE UNIFIED")):
            self.bits.clear()
            self.report = 0
            self.target = None
            self.settling = False
            self.notice = "已停止，需重新确认供电"
        elif s.startswith("HOLD | NO TARGET"):
            self.notice = "目标暂失"
            self.target = None
        elif s.startswith("FOLLOW END |"):
            self.notice = "跟随已结束 · " + s.partition("reason=")[2]
        elif s.startswith("AUTO STOP"):
            self.notice = "雷达已自动停止"
        elif s.startswith("AUTO OFF"):
            self.notice = "环灯已自动熄灭"
        elif s.startswith("READY |"):
            self.notice = "设备已确认就绪"
        elif s.startswith("DUAL READY"):
            self.notice = "双轴已就绪，把手放在视野中央"
        elif s.startswith("RX ERROR:"):
            self.target = None
            self.settling = False
            self.bits.update(READING="0", FOLLOW="0")
            self.notice = ("测距已中止，ToF 回复的指令与请求不一致。" if "RESPONSE COMMAND MISMATCH" in s
                           else "测距已中止，ToF 通信异常。")
            print(s, flush=True)
        elif s.startswith(("ERR", "BUSY", "EXPECTED", "FOLLOW REJECTED", "STOP |")):
            self.settling = False
            self.notice = "设备拒绝操作或检测到异常，查看 Mac 窗口"
            print(s, flush=True)

    def online(self):
        return bool(self.ble.is_connected and not self.locked and clock() - self.report < 5
                    and self.bits.get("BLE") == "1")

    def view(self, who):
        if self.owner == who and who:
            self.lease = clock()
        target = self.target
        return dict(firmware=self.firmware, online=self.online(), owner=self.owner == who, occupied=bool(self.owner),
                    last_stop_request=self.last_stop_request, bits=self.bits.copy(), settling=self.settling, notice=self.notice,
                    target=target[1:] if self.online() and target and clock()-target[0] < 1.6 else None)

    async def stop(self, reason):
        self.trace.put("stop_request", reason)
        from bleak.exc import BleakError

        if self.stopping:
            return
        self.stopping = True
        self.last_stop_request = f"{time.strftime('%H:%M:%S')}　{reason}"
        self.epoch += 1
        self.bits.clear()
        self.report = 0
        self.target = None
        self.settling = False
        self.block_until = clock() + 1
        failures = []
        try:
            try:
                self.port.write(b"X")
            except OSError as exc:
                failures.append(f"USB 停止指令写入失败（{exc}）")
            if self.ble.is_connected:
                try:
                    await asyncio.wait_for(self.ble.write_gatt_char(WRITE, b"STOP", response=True), 2)
                except (BleakError, OSError, asyncio.TimeoutError) as exc:
                    failures.append(f"蓝牙停止指令未确认送达（{exc or '超时'}）")
            else:
                failures.append("蓝牙已断开")
            if failures:
                self.owner = ""
                self.locked = True
                self.notice = "；".join(failures) + "。停机状态未确认，请在现场确认设备已停。"
                raise LinkError(self.notice)
        finally:
            self.stopping = False
            print("桥接请求全部停止：", self.last_stop_request, flush=True)

    async def action(self, who, key):
        self.trace.put("page_action", key)
        if key == "stop":
            await self.stop("网页点击全部停止")
            return
        if not self.online():
            raise ValueError("设备未在线，请检查 Mac 连接")
        if key == "take" and (not self.owner or self.owner == who):
            self.owner, self.lease = who, clock()
            return
        if self.owner != who:
            raise ValueError("请先取得操作权，另一台设备可能正在操作")
        self.lease = clock()
        if key == "release":
            await self.stop("网页交还控制权")
            self.owner = ""
            return
        if self.busy or self.stopping or clock() < self.block_until:
            raise ValueError("等待设备回报后再操作")
        if key not in SERIAL and key not in RADIO:
            raise ValueError("未知操作")
        bits = self.bits
        if key != "ready" and bits.get("READY") != "1":
            raise ValueError("先在设备旁确认外部供电")
        idle = all(bits.get(k) == "0" for k in ("MOTOR", "READING", "FOLLOW", "ARMED", "ON"))
        if key == "ready" and (not idle or self.settling or bits.get("READY") == "1"):
            raise ValueError("设备已就绪或已有活动")
        if key in ("sense", "arm") and (not idle or self.settling):
            raise ValueError("先全部停止，再重新确认供电")
        if key in ("arm", "scan") and bits.get("COOLING") != "0":
            raise ValueError("雷达冷却中")
        if key == "scan" and bits.get("ARMED") != "1":
            raise ValueError("先准备雷达，等设备确认")
        if key == "follow" and (bits.get("READING") != "1" or bits.get("FOLLOW") != "0"):
            raise ValueError("先开始测距，等待就绪")
        if key in RADIO and key not in ("scan", "arm") and (self.settling or
                any(bits.get(k) != "0" for k in ("READING", "FOLLOW", "MOTOR", "ARMED"))):
            raise ValueError("请先结束当前活动")
        self.busy = True
        epoch = self.epoch
        try:
            if key in SERIAL:
                self.port.write(SERIAL[key].encode())
            else:
                await asyncio.wait_for(self.ble.write_gatt_char(WRITE, RADIO[key].encode(), response=True), 2)
            if epoch == self.epoch:
                self.block_until = clock()+1.25
                self.notice = "操作已发送，等设备回报"
        finally:
            self.busy = False

    async def watch_port(self):
        while True:
            await asyncio.sleep(2)
            await asyncio.to_thread(check_port_users, self.port.name)

    async def monitor(self):
        buf = b""
        query = 0
        end_reason = "桥接监测已结束"
        guard = asyncio.create_task(self.watch_port())
        try:
            while self.ble.is_connected and not self.locked:
                if self.trace.error:
                    raise LinkError(self.trace.error)
                if guard.done():
                    guard.result()
                now = clock()
                try:
                    buf += self.port.read(8192)
                except OSError as exc:
                    raise LinkError(f"Mac 无法继续读取 ESP32 的 USB 串口（{exc}）。") from exc
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self.line(line.decode(errors="replace").strip())
                reasons = []
                if self.owner and now-self.lease > 5:
                    reasons.append("超过 5 秒未收到控制页面的联系")
                if self.owner and self.report and now-self.report > 5:
                    reasons.append("超过 5 秒未读到完整的串口状态回报")
                if reasons:
                    self.owner = ""
                    await self.stop("；".join(reasons))
                if now >= query:
                    try:
                        self.port.write(b"?")
                    except OSError as exc:
                        raise LinkError(f"Mac 无法向 ESP32 的 USB 串口查询状态（{exc}）。") from exc
                    query = now + .85
                await asyncio.sleep(.045)
            end_reason = self.notice if self.locked else "蓝牙连接已断开"
        except (LinkError, PortCheckError, OSError, subprocess.TimeoutExpired) as exc:
            end_reason = str(exc)
            raise
        finally:
            self.locked = True
            guard.cancel()
            try:
                await self.stop(end_reason)
            except LinkError as exc:
                print(exc, flush=True)
            finally:
                await asyncio.gather(guard, return_exceptions=True)


def handler_for(desk, loop, token):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, status, body, kind="application/json"):
            self.send_response(status)
            self.send_header("Content-Type", kind+"; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Referrer-Policy", "no-referrer")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                return self.reply(200, PAGE.read_bytes(), "text/html")
            self.reply(404, b"{}")

        def do_POST(self):
            if self.path != "/desk" or not secrets.compare_digest(self.headers.get("X-Key",""), token):
                return self.reply(403, b"{}")
            try:
                length = int(self.headers.get("Content-Length", 0))
                if not 0 < length <= 400:
                    raise ValueError("请求过长")
                data = json.loads(self.rfile.read(length))
                who, key = data["client"], data["action"]
                if not re.fullmatch(r"[0-9a-f]{20}", who):
                    raise ValueError("请刷新页面")
                async def dispatch():
                    if key != "poll":
                        await desk.action(who, key)
                    return desk.view(who)
                future = asyncio.run_coroutine_threadsafe(dispatch(), loop)
                try:
                    result = future.result(4)
                except TimeoutError:
                    future.cancel()
                    raise ValueError("通信超时，请查看设备")
                self.reply(200, json.dumps(result).encode())
            except Exception as exc:
                self.reply(409, json.dumps({"error": str(exc)}).encode())
    return Handler


def usb_ports():
    from serial.tools import list_ports
    known = {p.device: p.description for p in list_ports.comports()
             if p.device.startswith("/dev/cu.") and p.vid is not None}
    for pattern in ("/dev/cu.usb*", "/dev/cu.SLAB*", "/dev/cu.wch*"):
        for path in glob.glob(pattern):
            known.setdefault(path, "")
    return sorted(known.items())


def choose_port():
    while True:
        ports = usb_ports()
        if ports:
            for i, (path, description) in enumerate(ports, 1):
                print(i, path, description)
            prompt = "输入上次串口监视器用的 ESP32 端口编号；回车重新检测，Q 退出："
        else:
            print("Mac 尚未识别到 USB 数据串口。请核对从 Mac 到 ESP32 的数据线及上次成功的 USB-C 插口。")
            prompt = "回车重新检测，Q 退出："
        answer = input(prompt).strip()
        if answer.lower() == "q":
            raise SystemExit(0)
        if answer.isascii() and answer.isdigit() and 1 <= int(answer) <= len(ports):
            return ports[int(answer)-1][0]
        if answer:
            print("请选择列表中的编号。")


async def find_desk():
    from bleak import BleakScanner
    from bleak.exc import BleakError
    while True:
        print("正在用 Mac 蓝牙查找 AI-EGG-DESK…", flush=True)
        try:
            devices = await BleakScanner.discover(timeout=6, return_adv=True)
        except BleakError as exc:
            reason = str(exc).lower()
            if "turned off" in reason:
                print("Mac 蓝牙尚未就绪。请在 Mac 控制中心打开蓝牙，等几秒。")
            elif "not authorized" in reason:
                print("Mac 尚未允许蓝牙访问。请在系统设置 → 隐私与安全性 → 蓝牙中允许启动器所在的终端。")
            else:
                raise SystemExit(f"Mac 蓝牙扫描失败：{exc}")
        else:
            matches = [d for d, adv in devices.values() if adv.local_name == "AI-EGG-DESK" or d.name == "AI-EGG-DESK"]
            if len(matches) == 1:
                return matches[0]
            print("发现多个同名设备，请只保留本机广播。" if matches else
                  "未发现 AI-EGG-DESK。请保持 ESP32 的电脑 USB 连接，并断开原蓝牙调试客户端。")
        if input("回车重试蓝牙，Q 退出：").strip().lower() == "q":
            raise SystemExit(0)


class PortCheckError(RuntimeError):
    pass


def check_port_users(path):
    # TIOCEXCL blocks later opens, but cannot evict a reader that already holds the tty.
    dialin = path.replace("/dev/cu.", "/dev/tty.", 1)
    paths = [path, dialin] if dialin != path and os.path.exists(dialin) else [path]
    result = subprocess.run(["/usr/sbin/lsof", "-nP", "-Fpc", *paths],
                            capture_output=True, text=True, timeout=5)
    if result.returncode not in (0, 1) or (result.returncode and result.stderr.strip()):
        raise PortCheckError(f"无法核验串口占用：{result.stderr.strip()}")
    pid = ""
    for field in result.stdout.splitlines():
        if field.startswith("p"):
            pid = field[1:]
        elif field.startswith("c") and pid != str(os.getpid()):
            raise PortCheckError(f"串口 {path} 正由 {field[1:]}（进程 {pid}）打开。请关闭它，再启动网页控制。")


async def main():
    import serial
    from bleak import BleakClient
    path = choose_port()
    check_port_users(path)
    device = await find_desk()
    try:
        port = serial.Serial(path, 115200, timeout=0, write_timeout=.25, exclusive=True)
    except serial.SerialException as exc:
        if exc.errno in (errno.EBUSY, errno.EAGAIN):
            raise SystemExit(f"串口 {path} 正被占用。请关闭使用这个端口的串口监视器或另一个控制台后重试。")
        raise SystemExit(f"Mac 已列出 {path}，但打开失败：{exc}")
    with port:
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        check_port_users(path)
        async with BleakClient(device) as ble:
            if not ble.services.get_service(SERVICE):
                raise SystemExit("蓝牙服务不匹配")
            desk = Desk(port, ble)
            # Identify the firmware and verify that its BLE link is up before accepting commands.
            monitor = asyncio.create_task(desk.monitor())
            server = None
            try:
                for _ in range(65):
                    if monitor.done():
                        await monitor
                    if desk.online():
                        break
                    await asyncio.sleep(.1)
                if not desk.online():
                    raise SystemExit("没有收到 v110 的串口和蓝牙连接状态，检查串口及设备。")
                print(f"USB 状态回报已收到，蓝牙已连接，固件 {desk.firmware}。", flush=True)
                await desk.stop("启动器首次接管设备")
                token = secrets.token_hex(6)
                server = ThreadingHTTPServer(("", 8767), handler_for(desk, asyncio.get_running_loop(), token))
                threading.Thread(target=server.serve_forever, daemon=True).start()
                number = server.server_port
                addresses = []
                for name in ("en0", "en1", "en2", "en3", "en4", "en5", "en6", "en7"):
                    ip = subprocess.run(["/usr/sbin/ipconfig", "getifaddr", name], capture_output=True, text=True).stdout.strip()
                    if ip and ip not in addresses:
                        addresses.append(ip)
                addresses = addresses or [socket.gethostname()]
                for ip in addresses:
                    print(f"同一 Wi-Fi 的手机或电脑打开  http://{ip}:{number}/#{token}", flush=True)
                webbrowser.open(f"http://127.0.0.1:{number}/#{token}")
                await monitor
            finally:
                if server:
                    server.shutdown()
                    server.server_close()
                if not monitor.done():
                    monitor.cancel()
                await asyncio.gather(monitor, return_exceptions=True)
                desk.trace.close()

if __name__ == "__main__":
    from bleak.exc import BleakError
    try:
        print("NEX 67 实机控制启动器 v110", flush=True)
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
    except (LinkError, PortCheckError, subprocess.TimeoutExpired) as exc:
        raise SystemExit(str(exc))
    except BleakError as exc:
        raise SystemExit(f"Mac 的蓝牙连接未完成或已经断开（{exc}）。")
    except OSError as exc:
        raise SystemExit(f"连接或监听失败（若已有桥接窗口，请先关闭）：{exc}")
