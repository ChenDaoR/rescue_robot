#!/usr/bin/env python3
"""虚拟下位机：用一对 PTY 模拟串口另一端的 MCU，按 doc/commu/上位机协议_v2.md 回帧。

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
    0x04: "CMD_SERVO", 0x05: "PING", 0x07: "CMD_POSE", 0xAC: "HOST_ACK",
    0xFF: "ESTOP",
}

pose_gen = 0  # 场地系模式代号：每收到一帧 CMD_POSE +1，看门狗靠它判断有没有新帧


def enc(t, s, payload=b""):
    body = bytes([t, s, len(payload)]) + payload
    return b"\xaa\x55" + body + bytes([sum(body) & 0xFF, 0x0D, 0x0A])


def send(fd, t, payload=b""):
    global seq
    seq = (seq + 1) & 0xFF
    os.write(fd, enc(t, seq, payload))


def enter_pose_mode(fd):
    """CMD_POSE 每帧刷新看门狗；300 ms 没有新帧就自停并回 EVENT(3)。"""
    global pose_gen
    pose_gen += 1
    gen = pose_gen

    def watchdog():
        if pose_gen == gen:
            send(fd, 0x06, bytes([3, 0]))
            events.append("CMD_POSE 超时 300 ms：自停并退出场地系模式，回 EVENT(3)")

    threading.Timer(0.3, watchdog).start()


def exit_pose_mode():
    """收到 CMD_VEL / CMD_VEL_TIME / CMD_MOVE / ESTOP 会退出场地系模式（不报 EVENT）。"""
    global pose_gen
    pose_gen += 1


def handle(fd, t, s, payload):
    rx.append((t, s, payload))
    if t in (0x01, 0x02, 0x03, 0xFF):               # 退出场地系模式
        exit_pose_mode()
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
    elif t == 0x07:                                 # CMD_POSE
        send(fd, 0x00, bytes([t, s, 0]))
        enter_pose_mode(fd)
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
    pose = [p for t, s, p in rx if t == 0x07]
    if pose:
        print("CMD_POSE %d 帧，去重后 %d 种：" % (len(pose), len(set(pose))))
        for p in sorted(set(pose)):
            print("   vx_w=%4d vy_w=%4d yaw=%4d wz=%5d  ×%-3d [%s]" % (
                int.from_bytes(p[0:2], "little", signed=True),
                int.from_bytes(p[2:4], "little", signed=True),
                int.from_bytes(p[4:6], "little"),
                int.from_bytes(p[6:8], "little", signed=True),
                pose.count(p), p.hex(" ")))
    rest = [f for f in rx if f[0] not in (0x01, 0x07)]
    print("其余 %d 帧：" % len(rest))
    for t, s, p in rest:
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
