#!/usr/bin/env python3
"""主机隔离 ROS 验证：合成控制源、场地与里程计，不启动串口或连接板卡。"""
import math
import re
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import unittest
import xmlrpc.client

ROOT = Path(__file__).resolve().parents[3]


def stop_process(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=2)


class TransportRosTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = Path(tempfile.mkdtemp(prefix='rescue-flow3-host-test-'))
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            port = probe.getsockname()[1]
        os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%d' % port,
                          ROS_IP='127.0.0.1', ROS_HOSTNAME='127.0.0.1',
                          ROS_HOME=str(cls.directory / 'ros'),
                          ROS_LOG_DIR=str(cls.directory / 'roslog'))
        cls.master_log = (cls.directory / 'master.log').open('w')
        cls.master = subprocess.Popen(['roscore', '-p', str(port)],
                                      stdout=cls.master_log, stderr=subprocess.STDOUT,
                                      start_new_session=True)
        cls.addClassCleanup(stop_process, cls.master)
        cls.addClassCleanup(cls.master_log.close)
        deadline = time.monotonic() + 10
        while True:
            try:
                with xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']) as server:
                    server.getPid('/test')
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise RuntimeError('isolated master unavailable')
                time.sleep(.05)
        global rospy, Twist, Odometry, FieldStatus, VehicleState, Bool, ServoCommand, PoseCommand
        global BlockDetection, BlockDetectionArray
        import rospy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rescue_control.msg import (BlockDetection, BlockDetectionArray, FieldStatus,
                                        VehicleState, ServoCommand, PoseCommand)
        from std_msgs.msg import Bool
        rospy.init_node('flow3_host_fixture', anonymous=True, disable_signals=True)
        print('Host test logs:', cls.directory)

    def exercise(self, zone=1, target_class=0, final_push=False, stop_odom=False,
                 block_left=None, lateral_scale=1.0, push_fault=None):
        # 独立入口使用出生点 1，起始车头地图 yaw=0，场地向地图旋转 +45°。
        sign = 1 if zone == 1 else -1
        world_x = -sign * (-.19 if target_class == 3 else .19)
        world_y = sign * .74
        dx, dy = world_x + 1.3, world_y - 1.3
        goal_x, goal_y = (dx - dy) / math.sqrt(2), (dx + dy) / math.sqrt(2)
        goal_yaw = sign * math.pi / 2 + math.pi / 4
        x, y, yaw = goal_x + .14, goal_y - .04, goal_yaw - .12
        command = Twist()
        pose_command = None
        spin_commands = []
        spin_start = None
        servo_angles = []
        before_release = []
        push_commands = []
        push_started = False
        if block_left is not None:
            # 非零安装偏移与不同于车头偏角的相机 yaw。
            rospy.set_param('/block_perception', {
                'camera_offset_x_m': .02, 'camera_offset_y_m': -.01,
                'camera_yaw_deg': 35.5, 'aligned_frame': 'camera_aligned',
            })
            self.addCleanup(rospy.delete_param, '/block_perception')

        def on_command(msg):
            nonlocal command, pose_command, push_started
            command = msg
            pose_command = None
            if 135 not in servo_angles:
                before_release.append(msg)
            elif msg.linear.x > 0:
                push_started = True
                push_commands.append(msg)

        def on_pose(msg):
            nonlocal pose_command
            pose_command = msg
            spin_commands.append(msg)

        subs = [
            rospy.Subscriber('/decision/cmd_pose', PoseCommand, on_pose, queue_size=100),
            rospy.Subscriber('/decision/cmd_vel', Twist, on_command, queue_size=100),
            rospy.Subscriber('/decision/cmd_servo', ServoCommand,
                             lambda msg: servo_angles.append(msg.angle_deg), queue_size=100),
        ]
        pubs = [
            rospy.Publisher('/vehicle/online', Bool, queue_size=1),
            rospy.Publisher('/vehicle/state', VehicleState, queue_size=1),
            rospy.Publisher('/vehicle/field_status', FieldStatus, queue_size=1),
            rospy.Publisher('/block_perception/odom_aligned', Odometry, queue_size=1),
            rospy.Publisher('/block_perception/blocks_camera', BlockDetectionArray, queue_size=1),
        ]
        tree = ROOT / 'src/rescue_control/bt/transport_alignment_test.xml'
        if final_push:
            text = tree.read_text().replace('alignment_only="true"', 'alignment_only="false"')
            tree = self.directory / 'push.xml'
            tree.write_text(text)
        args = ['roslaunch', 'rescue_control', 'decision.launch', 'tree_file:=' + str(tree),
                f'flow3_test_target_class:={target_class}', 'tick_rate:=50',
                'flow3_stage_distance:=0.40', 'flow3_casualty_stage_distance:=0.40',
                'flow3_sub_area_offset:=0.19', 'flow3_casualty_sub_area_offset:=0.19',
                'flow3_lift_settle:=0.02', 'flow3_push_servo_settle:=0.02',
                'flow3_pose_settle:=0.05', 'flow3_pos_tol:=0.01',
                'flow3_yaw_tol_deg:=1', 'flow3_align_timeout:=4', 'flow3_timeout:=12',
                'flow3_push_distance:=0.12', 'flow3_push_speed:=0.20',
                f'flow3_push_lateral_scale:={lateral_scale}',
                'flow3_push_settle:=0', 'flow3_handoff_lift_settle:=0.02',
                'flow3_handoff_distance:=0.06', 'flow3_handoff_settle:=0.05',
                'flow3_handoff_speed:=0.10', 'flow3_handoff_spin_wz:=-1.20']
        log_path = self.directory / (self._testMethodName + '.log')
        with log_path.open('w') as log:
            process = subprocess.Popen(['stdbuf', '-oL', '-eL'] + args, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            active_after = None
            start = last = time.monotonic()
            try:
                while time.monotonic() - start < 12:
                    now = time.monotonic()
                    dt = min(now - last, .05)
                    last = now
                    if active_after is None and pubs[3].get_num_connections() > 0:
                        active_after = now + .35
                    active = active_after is not None and now >= active_after
                    pubs[0].publish(Bool(data=True))
                    pubs[1].publish(VehicleState(source=1 if active else 0))
                    pubs[2].publish(FieldStatus(spawn_id=1, safe_zone=zone))

                    odom = Odometry()
                    odom.header.stamp = rospy.Time.now()
                    if active:
                        pose = pose_command
                        if pose is not None:
                            if spin_start is None:
                                spin_start = (x, y)
                            # 叠加沿入口的切向漂移，确保只按向外分量到距。
                            x += (pose.vx_w - math.sin(goal_yaw) * .16) * dt
                            y += (pose.vy_w + math.cos(goal_yaw) * .16) * dt
                            yaw += pose.wz * dt
                        else:
                            vx, vy, wz = command.linear.x, command.linear.y, command.angular.z
                            pushing = push_started and 120 not in servo_angles
                            if not (pushing and push_fault == 'stall'):
                                x += (math.cos(yaw) * vx - math.sin(yaw) * vy) * dt
                                y += (math.sin(yaw) * vx + math.cos(yaw) * vy) * dt
                                yaw += wz * dt
                        odom.pose.pose.position.x = x
                        odom.pose.pose.position.y = y
                    odom_yaw = (yaw if active else 0) - math.radians(45.5)
                    odom.pose.pose.orientation.z = math.sin(odom_yaw / 2)
                    odom.pose.pose.orientation.w = math.cos(odom_yaw / 2)
                    odom_cut = (stop_odom and active and now - active_after > .1
                                or push_fault == 'odom' and push_started)
                    if not odom_cut:
                        pubs[3].publish(odom)
                    if block_left is not None and 135 not in servo_angles:
                        mount = math.radians(45.5)
                        delta = math.radians(-10)
                        forward = .36 - (math.cos(mount) * .02 - math.sin(mount) * .01)
                        left = block_left - (-math.sin(mount) * .02 - math.cos(mount) * .01)
                        camera_x = math.cos(delta) * forward + math.sin(delta) * left
                        camera_y = -math.sin(delta) * forward + math.cos(delta) * left
                        blocks = BlockDetectionArray()
                        blocks.header.stamp = odom.header.stamp
                        blocks.header.frame_id = 'camera_aligned'
                        blocks.detections = [
                            BlockDetection(class_id=target_class, confidence=.9,
                                           forward_m=camera_x, left_m=camera_y,
                                           range_m=math.hypot(camera_x, camera_y)),
                        ]
                        pubs[4].publish(blocks)
                    text = log_path.read_text()
                    if any(term in text for term in
                           ('alignment-only done', 'failure:', 'transport done in')):
                        time.sleep(.08)
                        break
                    self.assertIsNone(process.poll(), text[-2500:])
                    time.sleep(.02)
                else:
                    self.fail('fixture timed out: ' + log_path.read_text()[-2500:])
            finally:
                stop_process(process)
                for handle in subs + pubs:
                    handle.unregister()
        outward = None
        if spin_start is not None:
            outward = -(x - spin_start[0]) * math.cos(goal_yaw) - (y - spin_start[1]) * math.sin(goal_yaw)
        return (log_path.read_text(), (x - goal_x, y - goal_y), before_release, push_commands,
                command, pose_command, spin_commands, outward)

    def test_red_supply_and_blue_casualty_turn_then_translate(self):
        for zone, target_class, area in ((1, 0, 'SUPPLY'), (2, 3, 'CASUALTY')):
            with self.subTest(zone=zone, target_class=target_class):
                text, error, commands, _, _, _, spin, _ = self.exercise(zone, target_class)
                self.assertIn('staging plan: area=' + area, text)
                self.assertIn('alignment-only done', text)
                self.assertLess(text.index('entry yaw reached'), text.index('staging point reached'))
                self.assertFalse(spin)
                self.assertLess(math.hypot(*error), .012)
                translating = [i for i, c in enumerate(commands) if math.hypot(c.linear.x, c.linear.y) > 0]
                rotating = [i for i, c in enumerate(commands) if abs(c.angular.z) > 0]
                self.assertTrue(translating and rotating)
                self.assertLess(max(rotating), min(translating))

    def test_push_uses_forward_only_and_spin_exit_uses_outward_distance(self):
        for zone in (1, 2):
            with self.subTest(zone=zone):
                text, _, _, commands, stop, pose, spin, outward = self.exercise(zone=zone, final_push=True)
                self.assertIn('push start: actual_map=', text)
                self.assertIn('push offset: measured=0', text)
                self.assertIn('push done:', text)
                self.assertIn('handoff spin done:', text)
                self.assertIn('transport done in', text)
                self.assertTrue(commands)
                self.assertTrue(spin)
                for cmd in commands:
                    self.assertAlmostEqual(cmd.linear.x, .20)
                    self.assertEqual(cmd.linear.y, 0)
                expected_entry_yaw = (math.pi / 2 if zone == 1 else -math.pi / 2) + math.pi / 4
                for cmd in spin:
                    self.assertAlmostEqual(cmd.vx_w, -.10 * math.cos(expected_entry_yaw), places=6)
                    self.assertAlmostEqual(cmd.vy_w, -.10 * math.sin(expected_entry_yaw), places=6)
                    self.assertAlmostEqual(cmd.wz, -1.20, places=6)
                self.assertGreaterEqual(outward, .059)
                self.assertLess(outward, .075)
                self.assertIsNone(pose)
                self.assertEqual((stop.linear.x, stop.linear.y, stop.angular.z), (0, 0, 0))

    def test_scaled_offset_is_applied_while_pushing(self):
        text, _, _, commands, _, _, _, _ = self.exercise(
            final_push=True, block_left=.07, lateral_scale=.5)
        self.assertIn('block_left=+0.070 m scale=0.50 target_left=-0.035 m', text)
        self.assertLess(text.index('staging point reached'), text.index('push offset: measured=1'))
        self.assertIn('stage_map=(1.181,0.389)', text)
        self.assertTrue(commands)
        self.assertTrue(all(c.linear.x > 0 and c.linear.y < 0 for c in commands))
        match = re.search(r'push done: .*reason=distance lateral=([-+0-9.]+) / -0.035 m', text)
        self.assertIsNotNone(match, text)
        self.assertAlmostEqual(float(match[1]), -.035, delta=.005)

    def test_stalled_push_lifts_frame_and_exits(self):
        text, _, _, _, stop, _, spin, _ = self.exercise(final_push=True, push_fault='stall')
        self.assertIn('push stalled:', text)
        self.assertIn('reason=stalled', text)
        self.assertIn('push finished; lift frame', text)
        self.assertIn('transport done in', text)
        self.assertTrue(spin)
        self.assertEqual((stop.linear.x, stop.linear.y, stop.angular.z), (0, 0, 0))

    def test_odom_dropout_during_push_is_not_stall_success(self):
        text, _, _, _, stop, _, spin, _ = self.exercise(final_push=True, push_fault='odom')
        self.assertIn('odometry stale during push', text)
        self.assertNotIn('] push done:', text)
        self.assertFalse(spin)
        self.assertEqual((stop.linear.x, stop.linear.y, stop.angular.z), (0, 0, 0))

    def test_missing_odom_stops_during_staging(self):
        text, _, _, _, last_command, _, _, _ = self.exercise(stop_odom=True)
        self.assertIn('odometry stale', text)
        self.assertNotIn('alignment-only done', text)
        self.assertEqual(last_command.linear.x, 0)
        self.assertEqual(last_command.linear.y, 0)


if __name__ == '__main__':
    try:
        unittest.main(verbosity=2)
    finally:
        if hasattr(TransportRosTest, 'master'):
            stop_process(TransportRosTest.master)
