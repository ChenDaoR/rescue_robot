#!/usr/bin/env python3
"""ttyS0 串口收发测试：板卡与外部主机上的串口工具互测。

默认 /dev/ttyS0 @ 921600 8N1、无流控，边发边收：
  TX  每秒发一行可读文本（并以十六进制打印），加 --ping 时附带协议 PING 帧
  RX  收到的字节按十六进制 + ASCII 打印，带相对时间戳

用法：
  python3 serial_test.py                       # 发送 + 接收
  python3 serial_test.py --mode recv           # 只听，验证对端在发
  python3 serial_test.py --mode send --interval 0.2 --count 50
  python3 serial_test.py --ping                # 附带 PING 帧
  python3 serial_test.py --duration 10         # 跑 10 s 自动退出

退出时（Ctrl-C 或 --duration 到期）打印收发字节数与 /proc/tty/driver/serial 计数。
"""
import argparse
import sys
import time

import serial

PING_FRAME = bytes([0xAA, 0x55, 0x05, 0x01, 0x00, 0x06, 0x0D, 0x0A])


def describe(data):
    hexpart = " ".join("%02X" % b for b in data)
    text = "".join(chr(b) if 32 <= b < 127 else "." for b in data)
    return "%s   |%s|" % (hexpart, text)


def uart_stats(port):
    idx = port.rsplit("ttyS", 1)[-1]
    try:
        with open("/proc/tty/driver/serial") as fh:
            for line in fh:
                if line.strip().startswith(idx + ":"):
                    return line.strip()
    except OSError:
        return "(读取 /proc/tty/driver/serial 需要 root)"
    return "(未找到 ttyS%s 的统计行)" % idx


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyS0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--mode", choices=("both", "send", "recv"), default="both")
    ap.add_argument("--interval", type=float, default=1.0,
                    help="发送间隔秒数（默认 1.0）")
    ap.add_argument("--count", type=int, default=0,
                    help="发送条数，0 表示一直发（默认 0）")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="总运行秒数，0 表示直到 Ctrl-C（默认 0）")
    ap.add_argument("--text", default="LUBANCAT ttyS0 921600 TEST",
                    help="发送的文本前缀")
    ap.add_argument("--ping", action="store_true", help="每次发送附带协议 PING 帧")
    args = ap.parse_args()

    try:
        port = serial.Serial(args.port, args.baud, timeout=0.02,
                             bytesize=serial.EIGHTBITS,
                             parity=serial.PARITY_NONE,
                             stopbits=serial.STOPBITS_ONE,
                             rtscts=False, dsrdtr=False, xonxoff=False)
    except serial.SerialException as exc:
        print("打开 %s 失败: %s" % (args.port, exc))
        return 1

    print("opened %s @ %d 8N1, no flow control" % (args.port, args.baud))
    print("mode=%s interval=%.3fs count=%d duration=%s ping=%s" %
          (args.mode, args.interval, args.count,
           args.duration or "inf", args.ping))
    print("stats before: %s" % uart_stats(args.port))

    start = time.monotonic()
    next_send = start
    sent = 0
    rx_total = 0

    try:
        while True:
            now = time.monotonic()
            if args.duration and now - start >= args.duration:
                break
            if (args.mode in ("both", "send") and now >= next_send
                    and (args.count == 0 or sent < args.count)):
                line = "%s #%d\r\n" % (args.text, sent + 1)
                payload = line.encode()
                port.write(payload)
                if args.ping:
                    port.write(PING_FRAME)
                port.flush()
                sent += 1
                extra = " +PING" if args.ping else ""
                print("[%7.3f] TX %3d B  %s%s"
                      % (now - start, len(payload), describe(payload.rstrip()),
                         extra))
                next_send = now + args.interval

            data = port.read(port.in_waiting or 1)
            if data:
                rx_total += len(data)
                print("[%7.3f] RX %3d B  %s"
                      % (time.monotonic() - start, len(data), describe(data)))
    except KeyboardInterrupt:
        print("\nCtrl-C 退出")
    finally:
        port.close()

    elapsed = time.monotonic() - start
    print("--- summary ---")
    print("elapsed %.1f s, tx lines %d, rx bytes %d" % (elapsed, sent, rx_total))
    print("stats after : %s" % uart_stats(args.port))
    if args.mode in ("both", "recv") and rx_total == 0:
        print("没收到任何字节：检查对端是否在发、波特率/接线（板 TX->对端 RX，"
              "板 RX->对端 TX，共地）是否正确")
    return 0


if __name__ == "__main__":
    sys.exit(main())
