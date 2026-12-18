#!/usr/bin/env python3
"""实地测试脚本：一段硬编码动作，验证实车链路与套取机构。

序列：
    1. 前进 0.1 m/s，持续 3 s
    2. 原地左转 10°/s，持续 3 s
    3. 舵机 2 → 搜索常态，等 2 s
    4. 舵机 2 → 套取位
    5. 结束

用法：
    rosrun rescue_control field_motion_test.py

按 serial_bridge 的约定持续发布 cmd_vel（桥侧负责重发与超时补零速）。

仅检查舵机时使用 bt/frame_servo_test.xml，本脚本还会驱动车体。
"""
import math
import sys

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from rescue_control.msg import CmdAck, ServoCommand

# ---------- 硬编码动作参数 ----------
FORWARD_SPEED_MPS = 0.1     # 前进速度 m/s
FORWARD_SECONDS = 3.0       # 前进时长 s
TURN_RATE_DPS = 10.0        # 左转角速度 °/s
TURN_SECONDS = 3.0          # 左转时长 s

SERVO_ID = 2
SERVO_HOLD_SECONDS = 2.0    # 两个角度之间的停留时间 s

CMD_RATE_HZ = 20.0          # cmd_vel 发布频率
LEAD_IN_SECONDS = 1.0       # 开始运动前的等待，给操作者反应时间
ONLINE_WAIT_SECONDS = 5.0   # 等待 /vehicle/online 的时间


class FieldTest:
    def __init__(self):
        self.rest_angle = float(rospy.get_param('~scatter_rest_angle_deg', 110.0))
        self.enclose_angle = float(rospy.get_param('~enclose_angle_deg', 145.0))
        if not all(110 <= angle <= 150 for angle in (self.rest_angle, self.enclose_angle)):
            raise ValueError("Frame servo angle outside [110, 150]")
        self.rate = rospy.Rate(CMD_RATE_HZ)
        self.online = None
        self.t0 = rospy.Time.now()

        self.pub_vel = rospy.Publisher('/decision/cmd_vel', Twist, queue_size=1)
        self.pub_servo = rospy.Publisher('/decision/cmd_servo', ServoCommand, queue_size=5)

        rospy.Subscriber('/vehicle/online', Bool, self._on_online)
        rospy.Subscriber('/vehicle/ack', CmdAck, self._on_ack)
        rospy.on_shutdown(self._on_shutdown)

        rospy.sleep(0.3)  # 等发布/订阅连接建立

    # ---------- 日志与回报 ----------

    def log(self, text):
        print('[%6.2f] %s' % ((rospy.Time.now() - self.t0).to_sec(), text), flush=True)

    def _on_online(self, msg):
        if self.online != msg.data:
            self.log('<<< /vehicle/online = %s' % msg.data)
        self.online = msg.data

    def _on_ack(self, msg):
        self.log('<<< ACK cmd=0x%02X seq=%d result=%d' %
                 (msg.cmd_type, msg.cmd_seq, msg.result))

    def _on_shutdown(self):
        twist = Twist()
        for _ in range(5):
            self.pub_vel.publish(twist)
            rospy.sleep(0.02)
        self.log('收到退出信号，已补发停车')

    # ---------- 指令 ----------

    def wait_online(self):
        self.log('等待下位机上线（最多 %.0f s）...' % ONLINE_WAIT_SECONDS)
        end = rospy.Time.now() + rospy.Duration(ONLINE_WAIT_SECONDS)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if self.online:
                return
            rospy.sleep(0.05)
        self.log('!! 下位机没有上线，继续执行（请确认串口与电源）')

    def publish_vel(self, x, wz, seconds, label):
        self.log('>>> %s：linear.x=%+.2f m/s, angular.z=%+.3f rad/s, %.1f s'
                 % (label, x, wz, seconds))
        twist = Twist()
        twist.linear.x = x
        twist.angular.z = wz
        end = rospy.Time.now() + rospy.Duration(seconds)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            self.pub_vel.publish(twist)
            self.rate.sleep()

    def stop(self, hold=0.5):
        self.publish_vel(0.0, 0.0, hold, '停车')

    def send_servo(self, angle):
        self.log('>>> 舵机 id=%d → %.0f°' % (SERVO_ID, angle))
        msg = ServoCommand()
        msg.id = SERVO_ID
        msg.angle_deg = float(angle)
        self.pub_servo.publish(msg)

    # ---------- 序列 ----------

    def run(self):
        self.wait_online()

        self.log('序列：前进 %.1f m/s × %.0f s → 左转 %.0f°/s × %.0f s → '
                 '舵机 %.0f° → %.0f s → 舵机 %.0f°'
                 % (FORWARD_SPEED_MPS, FORWARD_SECONDS, TURN_RATE_DPS,
                    TURN_SECONDS, self.rest_angle, SERVO_HOLD_SECONDS, self.enclose_angle))
        self.stop(hold=LEAD_IN_SECONDS)

        # 1. 前进
        self.publish_vel(FORWARD_SPEED_MPS, 0.0, FORWARD_SECONDS, '前进')
        self.stop(hold=0.5)

        # 2. 原地左转（俯视逆时针为正）
        self.publish_vel(0.0, math.radians(TURN_RATE_DPS), TURN_SECONDS, '原地左转')
        self.stop(hold=0.5)

        # 3. 舵机：先回常态，停 2 s，再到套取位
        self.send_servo(self.rest_angle)
        rospy.sleep(SERVO_HOLD_SECONDS)
        self.send_servo(self.enclose_angle)

        self.log('完成：前进 %.1f m/s × %.0f s，左转 %.0f°/s × %.0f s，'
                 '舵机 %d 号 %.0f° → %.0f°'
                 % (FORWARD_SPEED_MPS, FORWARD_SECONDS, TURN_RATE_DPS, TURN_SECONDS,
                    SERVO_ID, self.rest_angle, self.enclose_angle))


def main():
    rospy.init_node('field_motion_test', anonymous=True)
    test = FieldTest()
    try:
        test.run()
    except rospy.ROSInterruptException:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        if not rospy.is_shutdown():
            test.stop(hold=1.0)
        sys.stdout.flush()


if __name__ == '__main__':
    main()
