#!/usr/bin/env python3
"""虚拟下位机：用一对 PTY 模拟串口另一端的 MCU，按 doc/commu/上位机协议.md 回帧。

没有实车时用来验证 serial_bridge_node：

    rosrun rescue_control virtual_mcu.py            # 打印 /dev/pts/N，Ctrl-C 退出
    rosrun rescue_control serial_bridge_node _port:=/dev/pts/N

在另一个终端发布决策话题，本程序会把收到的下行帧解码后打印出来。
"""
import os
import pty
import select
import signal
import sys
import threading
import time

stop = False
rx = []      # 收到的下行帧 (type, seq, payload)
events = []  # 链路事件
start = time.time()
seq = 0x10

NAMES = {
    0x00: "ACK", 0x01: "CMD_VEL", 0x02: "CMD_VEL_TIME", 0x03: "CMD_MOVE",
    0x04: "CMD_SERVO", 0x05: "PING", 0xAC: "HOST_ACK", 0xFF: "ESTOP",
}


def enc(t, s, payload=b""):
    body = bytes([t, s, len(payload)]) + payload
    return b"\xaa\x55" + body + bytes([sum(body) & 0xFF, 0x0D, 0x0A])


def send(fd, t, payload=b""):
    global seq
    seq = (seq + 1) & 0xFF
    os.write(fd, enc(t, seq, payload))


def handle(fd, t, s, payload):
    rx.append((t, s, payload))
    if t == 0x05:                                   # PING -> PONG
        uptime = int((time.time() - start) * 1000) & 0xFFFFFFFF
        send(fd, 0x0F, uptime.to_bytes(4, "little"))
    elif t == 0x01:                                 # CMD_VEL 无回报
        pass
    elif t == 0x02:                                 # CMD_VEL_TIME
        send(fd, 0x00, bytes([t, s, 0]))
        threading.Timer(int.from_bytes(payload[6:8], "little") / 1000.0,
                        lambda: send(fd, 0x08, bytes([t, s, 0]))).start()
    elif t == 0x03:                                 # CMD_MOVE
        send(fd, 0x00, bytes([t, s, 0]))
        x = int.from_bytes(payload[0:2], "little", signed=True)
        y = int.from_bytes(payload[2:4], "little", signed=True)
        sp = max(5, min(100, int.from_bytes(payload[4:6], "little")))
        threading.Timer((x * x + y * y) ** 0.5 / sp + 0.05,
                        lambda: send(fd, 0x08, bytes([t, s, 0]))).start()
    elif t == 0x04:                                 # CMD_SERVO
        send(fd, 0x00, bytes([t, s, 0 if payload[0] in (1, 2) else 2]))
    elif t == 0xFF:                                 # ESTOP
        send(fd, 0x06, bytes([2, 0]))
        send(fd, 0x00, bytes([t, s, 0]))
    elif t == 0xAC:                                 # HOST_ACK 无回报
        events.append("HOST_ACK acked_type=0x%02X acked_seq=%d" % (payload[0], payload[1]))


def on_term(signum, frame):
    global stop
    stop = True


def report():
    print("\n===== 收到的下行帧 =====")
    vel = [p for t, s, p in rx if t == 0x01]
    print("CMD_VEL %d 帧，去重后 %d 种：" % (len(vel), len(set(vel))))
    for p in sorted(set(vel)):
        print("   vx=%4d vy=%4d wz=%5d  ×%-3d [%s]" % (
            int.from_bytes(p[0:2], "little", signed=True),
            int.from_bytes(p[2:4], "little", signed=True),
            int.from_bytes(p[4:6], "little", signed=True),
            vel.count(p), p.hex(" ")))
    print("其余 %d 帧：" % (len(rx) - len(vel)))
    for t, s, p in rx:
        if t != 0x01:
            print("   %-12s seq=%3d  [%s]" % (NAMES.get(t, "0x%02X" % t), s, p.hex(" ")))
    if events:
        print("\n===== 链路事件 =====")
        for e in events:
            print("   " + e)


def main():
    global stop
    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGINT, on_term)

    master, slave = pty.openpty()
    path = os.ttyname(slave)
    if len(sys.argv) > 1:
        with open(sys.argv[1], "w") as fh:
            fh.write(path)
    print("虚拟下位机就绪：%s" % path, flush=True)

    def reader():
        buf = b""
        while not stop:
            try:
                ready, _, _ = select.select([master], [], [], 0.05)
            except OSError:
                break
            if not ready:
                continue
            try:
                data = os.read(master, 512)
            except OSError:
                break
            if not data:
                break
            buf += data
            while True:
                i = buf.find(b"\xaa\x55")
                if i < 0:
                    buf = buf[-1:] if buf.endswith(b"\xaa") else b""
                    break
                buf = buf[i:]
                if len(buf) < 5:
                    break
                ln = buf[4]
                if len(buf) < 8 + ln:
                    break
                if (sum(buf[2:5 + ln]) & 0xFF) != buf[5 + ln] or buf[6 + ln:8 + ln] != b"\x0d\x0a":
                    buf = buf[1:]
                    continue
                t, s, payload = buf[2], buf[3], buf[5:5 + ln]
                buf = buf[8 + ln:]
                handle(master, t, s, payload)

    threading.Thread(target=reader, daemon=True).start()
    while not stop:
        time.sleep(0.1)
    report()


if __name__ == "__main__":
    main()
