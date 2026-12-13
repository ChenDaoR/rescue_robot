#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""近距校准节点：从共用相机的近端图像区域生成 FineAlignFeedback。

这一分支不依赖相机外参：
在归一化图像坐标里定义“框内目标区域”，把选中目标框的锚点往区域
中心调，误差经可配置的 2x2 增益矩阵映射成车体速度建议。

决策层的 FineAlign 节点只负责限幅、超时和停车兜底。替换本文件即可
替换校准算法，消息接口不变。
"""

import math
import threading
import time

import rospy

from rescue_control.msg import Detection2DArray, FineAlignFeedback


def clamp(value, limit):
    return max(-limit, min(limit, value))


def class_allowed(mask, class_id):
    return 0 <= class_id < 32 and ((mask >> class_id) & 1) != 0


class NearAlignNode(object):
    def __init__(self):
        self.detections_topic = rospy.get_param(
            '~detections_topic', '/camera1/detections')
        self.feedback_topic = rospy.get_param(
            '~feedback_topic', '/decision/fine_align_feedback')

        self.target_class_mask = int(rospy.get_param('~target_class_mask', 1))
        self.forbid_class_mask = int(rospy.get_param('~forbid_class_mask', 2))
        self.min_score = float(rospy.get_param('~min_score', 0.4))
        self.near_min_v = float(rospy.get_param('~near_min_v', 0.52))

        self.u_center = float(rospy.get_param('~u_center', 0.5))
        self.v_center = float(rospy.get_param('~v_center', 0.55))
        self.u_tol = float(rospy.get_param('~u_tol', 0.06))
        self.v_tol = float(rospy.get_param('~v_tol', 0.08))
        self.trigger_u_tol = float(rospy.get_param('~trigger_u_tol', 0.25))
        self.trigger_v_tol = float(rospy.get_param('~trigger_v_tol', 0.15))
        self.ready_dwell = float(rospy.get_param('~ready_dwell', 0.5))
        self.require_single = bool(rospy.get_param('~require_single', True))
        self.use_bottom_center = bool(
            rospy.get_param('~use_bottom_center', False))

        self.k_vx_u = float(rospy.get_param('~k_vx_u', 0.0))
        self.k_vx_v = float(rospy.get_param('~k_vx_v', -0.25))
        self.k_vy_u = float(rospy.get_param('~k_vy_u', -0.30))
        self.k_vy_v = float(rospy.get_param('~k_vy_v', 0.0))
        self.vx_max = float(rospy.get_param('~vx_max', 0.06))
        self.vy_max = float(rospy.get_param('~vy_max', 0.06))
        self.wz_max = float(rospy.get_param('~wz_max', 0.3))
        self.deadband_u = float(rospy.get_param('~deadband_u', 0.01))
        self.deadband_v = float(rospy.get_param('~deadband_v', 0.01))

        self.assoc_gate = float(rospy.get_param('~assoc_gate', 0.12))
        self.lost_timeout = float(rospy.get_param('~lost_timeout', 0.7))
        self.publish_rate = float(rospy.get_param('~publish_rate', 20.0))

        self._validate_params()

        self.lock = threading.Lock()
        self.latest_msg = None
        self.latest_time = None

        self.tracked = None            # dict(u, v, score, class)
        self.track_miss_since = None
        self.zone_since = None
        self.geom_since = None
        self.last_log_time = 0.0
        self.last_state = None

        self.pub = rospy.Publisher(self.feedback_topic, FineAlignFeedback,
                                   queue_size=5)
        self.sub = rospy.Subscriber(self.detections_topic, Detection2DArray,
                                    self._on_detections, queue_size=5)
        rospy.on_shutdown(self._on_shutdown)

        rospy.loginfo(
            "[near_align] %s -> %s, target_mask=0x%02x forbid_mask=0x%02x "
            "region=(%.2f, %.2f) tol=(%.2f, %.2f) trigger_tol=(%.2f, %.2f) "
            "ready_dwell=%.2f s single=%s", self.detections_topic,
            self.feedback_topic, self.target_class_mask, self.forbid_class_mask,
            self.u_center, self.v_center, self.u_tol, self.v_tol,
            self.trigger_u_tol, self.trigger_v_tol, self.ready_dwell,
            self.require_single)

    def _validate_params(self):
        if self.target_class_mask < 0:
            self.target_class_mask = 1
        if self.forbid_class_mask < 0:
            self.forbid_class_mask = 0
        self.min_score = max(0.0, min(1.0, self.min_score))
        self.near_min_v = max(0.0, min(1.0, self.near_min_v))
        self.u_tol = max(0.005, self.u_tol)
        self.v_tol = max(0.005, self.v_tol)
        self.trigger_u_tol = max(0.005, self.trigger_u_tol)
        self.trigger_v_tol = max(0.005, self.trigger_v_tol)
        self.ready_dwell = max(0.0, self.ready_dwell)
        self.deadband_u = max(0.0, self.deadband_u)
        self.deadband_v = max(0.0, self.deadband_v)
        self.assoc_gate = max(0.01, self.assoc_gate)
        self.lost_timeout = max(0.05, self.lost_timeout)
        self.publish_rate = max(1.0, self.publish_rate)
        self.vx_max = max(0.0, self.vx_max)
        self.vy_max = max(0.0, self.vy_max)
        self.wz_max = max(0.0, self.wz_max)

    def _on_detections(self, msg):
        with self.lock:
            self.latest_msg = msg
            self.latest_time = time.monotonic()

    def _candidates(self, msg):
        width = float(msg.image_width)
        height = float(msg.image_height)
        if width <= 0.0 or height <= 0.0:
            return [], []

        targets = []
        forbidden = []
        for det in msg.detections:
            class_id = int(det.class_id)
            score = float(det.score)
            if score < self.min_score:
                continue
            if not class_allowed(self.target_class_mask, class_id) and \
                    not class_allowed(self.forbid_class_mask, class_id):
                continue
            if det.x2 <= det.x1 or det.y2 <= det.y1:
                continue

            u_px = 0.5 * (float(det.x1) + float(det.x2))
            v_px = float(det.y2) if self.use_bottom_center else \
                0.5 * (float(det.y1) + float(det.y2))
            u = u_px / width
            v = v_px / height
            if not (0.0 <= u <= 1.0 and self.near_min_v <= v <= 1.0):
                continue

            item = {'u': u, 'v': v, 'score': score, 'class': class_id}
            if class_allowed(self.forbid_class_mask, class_id):
                forbidden.append(item)
            if class_allowed(self.target_class_mask, class_id):
                targets.append(item)
        return targets, forbidden

    def _in_zone(self, item):
        return abs(item['u'] - self.u_center) <= self.u_tol and \
            abs(item['v'] - self.v_center) <= self.v_tol

    def _current_target(self, targets, now):
        """按上一帧锚点做关联；没有跟踪时选离区域中心最近的候选。"""
        if self.tracked is not None:
            best = min(targets,
                       key=lambda c: math.hypot(c['u'] - self.tracked['u'],
                                                c['v'] - self.tracked['v']))
            dist = math.hypot(best['u'] - self.tracked['u'],
                              best['v'] - self.tracked['v'])
            if dist <= self.assoc_gate:
                self.track_miss_since = None
                self.tracked = best
                return best, None
            if self.track_miss_since is None:
                self.track_miss_since = now
            if now - self.track_miss_since <= self.lost_timeout:
                return None, 'track_lost'
            # 丢失太久，清掉跟踪，重新选。
            self.tracked = None
            self.track_miss_since = None

        best = min(targets,
                   key=lambda c: math.hypot(c['u'] - self.u_center,
                                            c['v'] - self.v_center))
        self.tracked = best
        rospy.loginfo(
            "[near_align] track start: class=%d anchor=(%.3f, %.3f) "
            "score=%.2f", best['class'], best['u'], best['v'], best['score'])
        return best, None

    def _publish(self, valid, ready, centered, target_in_frame, vx, vy, wz,
                 err_u, err_v, confidence, state, frame_id, target_class=-1):
        msg = FineAlignFeedback()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = frame_id
        msg.valid = valid
        msg.ready_to_enclose = ready
        msg.centered = centered
        msg.target_in_frame = target_in_frame
        msg.vx = vx
        msg.vy = vy
        msg.wz = wz
        msg.err_u = err_u
        msg.err_v = err_v
        msg.confidence = confidence
        msg.target_class_id = target_class
        msg.state = state
        self.pub.publish(msg)

    def _log(self, now, state, text):
        if state != self.last_state or now - self.last_log_time >= 1.0:
            self.last_state = state
            self.last_log_time = now
            rospy.loginfo("[near_align] %s", text)

    def _reset_tracking(self):
        self.tracked = None
        self.track_miss_since = None
        self.zone_since = None
        self.geom_since = None

    def run(self):
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            now = time.monotonic()
            with self.lock:
                msg = self.latest_msg
                msg_time = self.latest_time

            if msg is None:
                # 检测话题还没来过：不发布，让决策层的 wait_timeout 报错。
                rate.sleep()
                continue

            if msg_time is None or now - msg_time > self.lost_timeout:
                self._reset_tracking()
                self._publish(False, False, False, False, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 'no_target', msg.header.frame_id)
                self._log(now, 'no_target', 'no fresh detections')
                rate.sleep()
                continue

            targets, forbidden = self._candidates(msg)
            if not targets:
                self._reset_tracking()
                self._publish(False, False, False, False, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 'no_target', msg.header.frame_id)
                self._log(now, 'no_target', 'no target-class detections')
                rate.sleep()
                continue

            target, override = self._current_target(targets, now)
            if target is None:
                self._publish(False, False, False, False, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, override or 'no_target',
                              msg.header.frame_id)
                self._log(now, override or 'no_target',
                          'target association lost')
                rate.sleep()
                continue

            forbidden_in_zone = any(self._in_zone(item) for item in forbidden)
            count_in_zone = sum(1 for item in targets if self._in_zone(item))

            e_u = target['u'] - self.u_center
            e_v = target['v'] - self.v_center

            # centered 只看几何中心邻域，不要求只有一块；流程二用它判断
            # “已居中、可以去读框口状态”，旁边有第二块时仍可继续。
            geom_in_zone = (abs(e_u) <= self.u_tol and
                            abs(e_v) <= self.v_tol)
            if geom_in_zone:
                if self.geom_since is None:
                    self.geom_since = now
            else:
                self.geom_since = None
            centered = geom_in_zone and \
                (now - self.geom_since >= self.ready_dwell)

            in_zone = (geom_in_zone and not forbidden_in_zone and
                       (not self.require_single or count_in_zone == 1))
            if in_zone:
                if self.zone_since is None:
                    self.zone_since = now
            else:
                self.zone_since = None
            ready = in_zone and (now - self.zone_since >= self.ready_dwell)

            if ready:
                vx = vy = wz = 0.0
                state = 'ready'
            else:
                u_err = 0.0 if abs(e_u) < self.deadband_u else e_u
                v_err = 0.0 if abs(e_v) < self.deadband_v else e_v
                vx = clamp(self.k_vx_u * u_err + self.k_vx_v * v_err,
                           self.vx_max)
                vy = clamp(self.k_vy_u * u_err + self.k_vy_v * v_err,
                           self.vy_max)
                wz = 0.0
                if forbidden_in_zone:
                    state = 'forbidden'
                    vx = vy = 0.0
                elif self.require_single and count_in_zone > 1:
                    state = 'multi(%d)' % count_in_zone
                else:
                    state = 'centering'

            target_in_frame = (abs(e_u) <= self.trigger_u_tol and
                               abs(e_v) <= self.trigger_v_tol and
                               not forbidden_in_zone)
            self._publish(True, ready, centered, target_in_frame, vx, vy, wz,
                          e_u, e_v, target['score'], state, msg.header.frame_id,
                          target['class'])
            self._log(
                now, state,
                'anchor=(%.3f, %.3f) err=(%+.3f, %+.3f) count=%d '
                'forbidden=%s centered=%s in_frame=%s score=%.2f '
                'cmd=(%.3f, %.3f, %.3f) state=%s'
                % (target['u'], target['v'], e_u, e_v, count_in_zone,
                   forbidden_in_zone, centered, target_in_frame,
                   target['score'], vx, vy, wz, state))

            rate.sleep()

    def _on_shutdown(self):
        try:
            self._publish(False, False, False, False, 0.0, 0.0, 0.0, 0.0,
                          0.0, 0.0, 'shutdown', '')
        except Exception:
            pass


def main():
    rospy.init_node('near_align_node')
    node = NearAlignNode()
    node.run()


if __name__ == '__main__':
    main()
