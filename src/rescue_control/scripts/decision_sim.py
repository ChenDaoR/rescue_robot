#!/usr/bin/env python3
"""决策层模拟：只用 cmd_vel / cmd_vel_time / cmd_servo 三类指令驱动下位机。

用于在实车上验证 决策层 → serial_bridge_node → 串口 → 下位机 这条链路：

    rosrun rescue_control decision_sim.py
    rosrun rescue_control decision_sim.py --speed 0.2 --no-servo

按 serial_bridge 的约定：cmd_vel 需要持续发布（桥侧负责重发和超时补零速），
cmd_vel_time 发出后等 MOVE_DONE 再继续。脚本同时订阅 /vehicle/* 上行回报，
把 online / ack / move_done / state / event / uptime 打到终端。

行为序列：
    1. 直行 → 原地左转 → 斜向 → 横移
    2. 停发 1.2 s，验证桥侧超时补零速
    3. 两次 cmd_vel_time，验证 ACK + MOVE_DONE
    4. 两个舵机扫描
    5. 边走边转 + 中途动舵机
    6. 停车
"""
import argparse
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, UInt32

from rescue_control.msg import (CmdAck, MoveDone, ServoCommand, TimedVelCommand, VehicleEvent,
                                VehicleState)

SERVO_MIN = 0.0
SERVO_MAX = 270.0
SERVO_CENTER = 135.0


class DecisionSim:
    def __init__(self, args):
        self.args = args
        self.rate = rospy.Rate(args.rate)
        self.servo_step = args.servo_step
        self.frame_rest = float(rospy.get_param('~scatter_rest_angle_deg', 110.0))
        self.frame_enclose = float(rospy.get_param('~enclose_angle_deg', 145.0))
        if not all(110 <= angle <= 150 for angle in (self.frame_rest, self.frame_enclose)):
            raise ValueError("Frame servo angle outside [110, 150]")
        self.servo_angle = {1: SERVO_CENTER, 2: SERVO_CENTER}
        self.online = None
        self.move_done_flag = False
        self.lock = threading.Lock()
        self.n_vel = 0
        self.n_vel_time = 0
        self.n_servo = 0
        self.t0 = rospy.Time.now()

        self.pub_vel = rospy.Publisher('/decision/cmd_vel', Twist, queue_size=1)
        self.pub_vel_time = rospy.Publisher('/decision/cmd_vel_time', TimedVelCommand, queue_size=5)
        self.pub_servo = rospy.Publisher('/decision/cmd_servo', ServoCommand, queue_size=5)

        rospy.Subscriber('/vehicle/online', Bool, self._on_online)
        rospy.Subscriber('/vehicle/ack', CmdAck, self._on_ack)
        rospy.Subscriber('/vehicle/move_done', MoveDone, self._on_move_done)
        rospy.Subscriber('/vehicle/state', VehicleState, self._on_state)
        rospy.Subscriber('/vehicle/event', VehicleEvent, self._on_event)
        rospy.Subscriber('/vehicle/uptime', UInt32, self._on_uptime)
        self.last_uptime_print = 0
        rospy.on_shutdown(self._on_shutdown)

        rospy.sleep(0.3)  # 等订阅/发布连接建立
        self.log("rate=%d Hz, 速度系数 %.2f" % (args.rate, args.speed))

    # ---------- 日志与回报 ----------

    def log(self, msg):
        print("[%6.2f] %s" % ((rospy.Time.now() - self.t0).to_sec(), msg), flush=True)

    def _on_online(self, msg):
        was = self.online
        self.online = msg.data
        if was != msg.data:
            self.log("<<< /vehicle/online = %s" % msg.data)

    def _on_ack(self, msg):
        self.log("<<< ACK cmd=0x%02X seq=%d result=%d%s" %
                 (msg.cmd_type, msg.cmd_seq, msg.result,
                  "" if msg.result == 0 else "  (非 0 表示下位机拒收)"))

    def _on_move_done(self, msg):
        self.log("<<< MOVE_DONE cmd=0x%02X seq=%d result=%d" %
                 (msg.cmd_type, msg.cmd_seq, msg.result))
        with self.lock:
            self.move_done_flag = True

    def _on_state(self, msg):
        source = {0: 'rc', 1: 'host'}.get(msg.source, 'force-stop')
        self.log("<<< STATE source=%s fault=0x%04X uptime=%dms" %
                 (source, msg.fault, msg.uptime_ms))

    def _on_event(self, msg):
        self.log("<<< EVENT code=%d data=%d" % (msg.code, msg.data))

    def _on_uptime(self, msg):
        if msg.data - self.last_uptime_print >= 1000:
            self.last_uptime_print = msg.data
            self.log("<<< uptime=%dms" % msg.data)

    def _on_shutdown(self):
        twist = Twist()
        for _ in range(5):
            self.pub_vel.publish(twist)
            time.sleep(0.02)
        self.log("收到退出信号，已补发停车")

    # ---------- 指令封装 ----------

    @staticmethod
    def twist_of(x, y, wz):
        t = Twist()
        t.linear.x = x
        t.linear.y = y
        t.angular.z = wz
        return t

    def drive(self, x, y, wz, duration, label):
        self.log(">>> cmd_vel  %-10s x=%+.2f m/s y=%+.2f wz=%+.2f  %.1fs" %
                 (label, x, y, wz, duration))
        twist = self.twist_of(x, y, wz)
        end = rospy.Time.now() + rospy.Duration(duration)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            self.pub_vel.publish(twist)
            self.n_vel += 1
            self.rate.sleep()
        self.stop(hold=0.2)

    def stop(self, hold=0.5):
        twist = Twist()
        end = rospy.Time.now() + rospy.Duration(hold)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            self.pub_vel.publish(twist)
            self.n_vel += 1
            self.rate.sleep()

    def silence(self, duration):
        self.log(">>> 停发 cmd_vel %.1fs，桥侧应在 cmd_vel_timeout(0.5s) 后补发零速" % duration)
        rospy.sleep(duration)

    def timed(self, x, y, wz, dur_ms, label):
        self.log(">>> cmd_vel_time %-10s x=%+.2f y=%+.2f wz=%+.2f  %dms" %
                 (label, x, y, wz, dur_ms))
        self.stop(hold=0.1)  # 先停掉连续 cmd_vel，让桥侧进入 move_pending
        with self.lock:
            self.move_done_flag = False
        msg = TimedVelCommand()
        msg.twist = self.twist_of(x, y, wz)
        msg.dur_ms = dur_ms
        self.pub_vel_time.publish(msg)
        self.n_vel_time += 1
        if self.wait_move_done(dur_ms / 1000.0 + 2.0):
            self.log("    MOVE_DONE 已收到")
        else:
            self.log("    !! %.1fs 内没有 MOVE_DONE（下位机未回或链路丢帧）" %
                     (dur_ms / 1000.0 + 2.0))
        rospy.sleep(0.3)

    def wait_move_done(self, timeout):
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            with self.lock:
                if self.move_done_flag:
                    return True
            rospy.sleep(0.02)
        with self.lock:
            return self.move_done_flag

    def servo_path(self, sid, target):
        target = max(SERVO_MIN, min(SERVO_MAX, target))
        v = self.servo_angle.get(sid, SERVO_CENTER)
        angles = []
        while abs(target - v) > self.servo_step:
            v += self.servo_step if target > v else -self.servo_step
            angles.append(v)
        angles.append(target)
        return angles

    def send_servo(self, sid, angle):
        msg = ServoCommand()
        msg.id = sid
        msg.angle_deg = float(angle)
        self.pub_servo.publish(msg)
        self.n_servo += 1
        self.servo_angle[sid] = angle

    def servo_to(self, sid, target):
        self.log(">>> cmd_servo  id=%d  %.0f° → %.0f°" % (sid, self.servo_angle.get(sid, SERVO_CENTER), target))
        for a in self.servo_path(sid, target):
            self.send_servo(sid, a)
            rospy.sleep(0.1)

    def drive_with_servo(self, x, y, wz, duration, sid, target, label):
        self.log(">>> 组合  %-10s x=%+.2f y=%+.2f wz=%+.2f  %.1fs，途中舵机 %d→%.0f°" %
                 (label, x, y, wz, duration, sid, target))
        twist = self.twist_of(x, y, wz)
        end = rospy.Time.now() + rospy.Duration(duration)
        servo_at = rospy.Time.now() + rospy.Duration(duration / 2.0)
        path = self.servo_path(sid, target)
        idx = 0
        next_servo = servo_at
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            self.pub_vel.publish(twist)
            self.n_vel += 1
            now = rospy.Time.now()
            # 舵机分步与 cmd_vel 交错发送，避免停顿超过桥侧 0.5s 超时
            if idx < len(path) and now >= next_servo:
                self.send_servo(sid, path[idx])
                idx += 1
                next_servo = now + rospy.Duration(0.15)
            self.rate.sleep()
        self.stop(hold=0.2)

    # ---------- 行为序列 ----------

    def wait_online(self, timeout):
        if timeout <= 0:
            return
        self.log("等待下位机上线（最多 %.1fs）..." % timeout)
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if self.online:
                return
            rospy.sleep(0.05)
        if self.online is None:
            self.log("!! 没收到 /vehicle/online，检查串口/波特率/接线后继续")
        else:
            self.log("!! 下位机不在线，继续发送（用于观察链路恢复）")

    def run(self):
        s = self.args.speed
        self.wait_online(self.args.wait_online)

        self.log("===== 1. 连续速度：直行 / 原地转 / 斜向 / 横移 =====")
        self.drive(s, 0.0, 0.0, 2.0, "直行前进")
        self.drive(0.0, 0.0, 0.8, 1.2, "原地左转")
        self.drive(0.7 * s, 0.5 * s, 0.0, 1.5, "斜向进")
        self.drive(0.0, 0.7 * s, 0.0, 1.0, "横移")

        self.log("===== 2. 链路超时：停发 1.2s =====")
        self.silence(1.2)
        self.stop(hold=0.5)

        self.log("===== 3. 定时速度 =====")
        if not self.args.no_timed:
            self.timed(0.8 * s, 0.0, 0.0, 750, "定时前进")
            self.timed(-0.5 * s, 0.0, -0.5, 1000, "定时后退右转")
        else:
            self.log("   （--no-timed 跳过）")

        self.log("===== 4. 舵机扫描 =====")
        if not self.args.no_servo:
            self.servo_to(1, 45)
            self.servo_to(1, 225)
            self.servo_to(1, SERVO_CENTER)
            self.servo_to(2, self.frame_rest)
            self.servo_to(2, self.frame_enclose)
            self.servo_to(2, self.frame_rest)
        else:
            self.log("   （--no-servo 跳过）")

        self.log("===== 5. 组合动作：边走边转 + 中途动舵机 =====")
        if not self.args.no_servo:
            self.drive_with_servo(0.7 * s, 0.0, 0.4, 2.0, 1, 90, "边转边动舵机")
            self.servo_to(1, SERVO_CENTER)
        else:
            self.drive(0.7 * s, 0.0, 0.4, 2.0, "边走边转")

        self.log("===== 6. 停车 =====")
        self.stop(hold=1.0)

        self.log("完成：cmd_vel %d 帧，cmd_vel_time %d 条，cmd_servo %d 条；"
                 "请与下位机侧日志/动作逐条核对" %
                 (self.n_vel, self.n_vel_time, self.n_servo))


def main():
    parser = argparse.ArgumentParser(description="决策层模拟：验证上下位机串口链路")
    parser.add_argument('--rate', type=float, default=20.0, help='cmd_vel 发布频率，默认 20 Hz')
    parser.add_argument('--speed', type=float, default=0.3, help='基准速度 m/s，默认 0.3')
    parser.add_argument('--servo-step', type=float, default=15.0, help='舵机每步角度，默认 15°')
    parser.add_argument('--wait-online', type=float, default=5.0,
                        help='开始前等待下位机上线的秒数，0 表示不等')
    parser.add_argument('--no-servo', action='store_true', help='跳过舵机动作')
    parser.add_argument('--no-timed', action='store_true', help='跳过 cmd_vel_time 动作')
    args, _ = parser.parse_known_args()

    rospy.init_node('decision_sim', anonymous=True)
    sim = DecisionSim(args)
    try:
        sim.run()
    except rospy.ROSInterruptException:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        if not rospy.is_shutdown():
            sim.stop(hold=1.0)
        sys.stdout.flush()


if __name__ == '__main__':
    main()
