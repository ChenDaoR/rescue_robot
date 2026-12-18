#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""近距校准节点：从共用相机的近端图像区域生成 FineAlignFeedback。

图像伺服本身不依赖相机外参。决策节点运行时，优先接收规划层过滤后的检测框：
在归一化图像坐标里定义“框内目标区域”，把选中目标框的锚点往区域
中心调，误差经可配置的 2x2 增益矩阵映射成车体速度建议。

决策层的 FineAlign 节点只负责限幅、超时和停车兜底。替换本文件即可
替换校准算法，消息接口不变。
"""

import math
import threading
import time

import rospy
from std_msgs.msg import Int32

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
        self.full_frame_search = bool(rospy.get_param('~full_frame_search', True))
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

        # 类别分 × 距离权重仅保留用于日志和缺少测距时的回退；
        # 正式选择按：黑色核心最后、前方更近目标优先、同距类别优先级。
        self.range_weight_threshold_m = float(
            rospy.get_param('~range_weight_threshold_m', 1.5))
        self.min_distance_for_weight_m = float(
            rospy.get_param('~min_distance_for_weight_m', 0.25))
        self.score_casualty = float(rospy.get_param('~score_casualty', 15.0))
        self.score_material = float(rospy.get_param('~score_material', 5.0))
        self.score_core = float(rospy.get_param('~score_core', 1.0))
        # 前方更近目标抢占当前目标时，距离至少小该值才切换，避免抖动。
        self.closer_switch_margin_m = float(
            rospy.get_param('~closer_switch_margin_m', 0.10))
        # 与 block_localizer/perception.yaml 的相机模型一致，用于由像素估计距离。
        self.cam_hfov_deg = float(rospy.get_param('~cam_hfov_deg', 86.25))
        self.cam_fy_px = float(rospy.get_param('~cam_fy_px', 634.0))
        self.cam_cx_px = float(rospy.get_param('~cam_cx_px', 675.0))
        self.cam_cy_px = float(rospy.get_param('~cam_cy_px', 360.0))
        self.cam_pitch_deg = float(rospy.get_param('~cam_pitch_deg', 32.04))
        self.cam_height_m = float(rospy.get_param('~cam_height_m', 0.15))

        self._validate_params()

        self.lock = threading.Lock()
        self.latest_msg = None
        self.latest_time = None
        self.planned_msg = None
        self.planned_time = None

        self.tracked = None            # dict(u, v, score, class)
        self.track_miss_since = None
        self.zone_since = None
        self.geom_since = None
        self.last_log_time = 0.0
        self.last_state = None

        self.search_mask_topic = rospy.get_param(
            '~search_mask_topic', '/decision/search_target_mask')
        self.pub = rospy.Publisher(self.feedback_topic, FineAlignFeedback,
                                   queue_size=5)
        self.sub = rospy.Subscriber(self.detections_topic, Detection2DArray,
                                    self._on_detections, queue_size=5)
        self.planned_sub = rospy.Subscriber(
            '/planning/target_detections', Detection2DArray,
            self._on_planned_detections, queue_size=1)
        self.mask_sub = rospy.Subscriber(
            self.search_mask_topic, Int32, self._on_search_mask, queue_size=1)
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
        if not math.isfinite(self.range_weight_threshold_m) or \
                self.range_weight_threshold_m <= 0.0:
            self.range_weight_threshold_m = 1.5
        if not math.isfinite(self.min_distance_for_weight_m) or \
                self.min_distance_for_weight_m <= 0.0:
            self.min_distance_for_weight_m = 0.25
        if not math.isfinite(self.score_casualty) or self.score_casualty <= 0.0:
            self.score_casualty = 15.0
        if not math.isfinite(self.score_material) or self.score_material <= 0.0:
            self.score_material = 5.0
        if not math.isfinite(self.score_core) or self.score_core <= 0.0:
            self.score_core = 1.0
        if not math.isfinite(self.closer_switch_margin_m) or \
                self.closer_switch_margin_m < 0.0:
            self.closer_switch_margin_m = 0.10
        if not math.isfinite(self.cam_hfov_deg) or self.cam_hfov_deg <= 1.0 or \
                self.cam_hfov_deg >= 179.0:
            self.cam_hfov_deg = 86.25
        if not math.isfinite(self.cam_height_m) or self.cam_height_m <= 0.0:
            self.cam_height_m = 0.15
        self.vx_max = max(0.0, self.vx_max)
        self.vy_max = max(0.0, self.vy_max)
        self.wz_max = max(0.0, self.wz_max)

    def _on_search_mask(self, msg):
        mask = int(msg.data)
        if mask <= 0 or mask == self.target_class_mask:
            return
        self.target_class_mask = mask
        # 类别切换后清掉旧跟踪，避免沿用已禁用的类别。
        self.tracked = None
        self.track_miss_since = None
        self.geom_since = None
        self.zone_since = None
        rospy.loginfo("[near_align] target_class_mask -> 0x%02x", mask)

    def _on_detections(self, msg):
        with self.lock:
            self.latest_msg = msg
            self.latest_time = time.monotonic()

    def _on_planned_detections(self, msg):
        with self.lock:
            self.planned_msg = msg
            self.planned_time = time.monotonic()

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
            if not math.isfinite(score) or score < self.min_score:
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
            min_v = 0.0 if self.full_frame_search else self.near_min_v
            if not (0.0 <= u <= 1.0 and min_v <= v <= 1.0):
                continue

            range_m = self._estimate_range_px(u_px, v_px, width, height)
            item = {
                'u': u,
                'v': v,
                'score': score,
                'class': class_id,
                'range_m': range_m,
                'weight': self._target_weight(class_id, range_m),
            }
            if class_allowed(self.forbid_class_mask, class_id):
                forbidden.append(item)
            if class_allowed(self.target_class_mask, class_id):
                targets.append(item)
        return targets, forbidden

    def _in_zone(self, item):
        return abs(item['u'] - self.u_center) <= self.u_tol and \
            abs(item['v'] - self.v_center) <= self.v_tol

    @staticmethod
    def _class_priority(class_id):
        # 伤员(class3) > 普通物资(class0) > 黑色核心(class2) > 其他
        if class_id == 3:
            return 0
        if class_id == 0:
            return 1
        if class_id == 2:
            return 2
        return 3

    def _class_weight(self, class_id):
        if class_id == 3:
            return self.score_casualty
        if class_id == 0:
            return self.score_material
        if class_id == 2:
            return self.score_core
        return 0.5

    def _estimate_range_px(self, u_px, v_px, width, height):
        """与 block_perception 的 ground_ray 一致，由框中心像素估计水平距离。"""
        if self.cam_height_m <= 0.0:
            return float('inf')
        fx = (0.5 * width) / math.tan(0.5 * math.radians(self.cam_hfov_deg))
        if not math.isfinite(fx) or fx <= 0.0:
            fx = self.cam_fy_px if self.cam_fy_px > 0.0 else 1.0
        cx = self.cam_cx_px * (width / 1280.0)             if self.cam_cx_px > 0.0 else 0.5 * width
        fy = self.cam_fy_px if self.cam_fy_px > 0.0 else fx
        cy = self.cam_cy_px if self.cam_cy_px > 0.0 else 0.5 * height
        if fy <= 0.0:
            return float('inf')
        a = (u_px - cx) / fx
        b = (v_px - cy) / fy
        pitch = math.radians(self.cam_pitch_deg)
        sp, cp = math.sin(pitch), math.cos(pitch)
        # camera_ray_to_body(pitch, yaw=0, a, b): rx=cp-b*sp, ry=-a, rz=-b*cp-sp
        rz = -b * cp - sp
        if rz >= 0.0:
            return float('inf')
        t = self.cam_height_m / (-rz)
        rx = cp - b * sp
        ry = -a
        return t * math.hypot(rx, ry)

    def _target_weight(self, class_id, range_m):
        score = self._class_weight(class_id)
        if not math.isfinite(range_m):
            return 0.0
        eff_range = max(range_m, self.min_distance_for_weight_m)
        distance_weight = self.range_weight_threshold_m / eff_range
        return score * distance_weight

    @staticmethod
    def _range_of(item):
        try:
            range_m = float(item.get('range_m', float('inf')))
        except (TypeError, ValueError):
            return float('inf')
        if not math.isfinite(range_m) or range_m <= 0.0:
            return float('inf')
        return range_m

    def _front_rank(self, item):
        # 前方视野内：非黑色核心优先；越近越优先；同距按类别优先级，再次按中心距离。
        is_core = 1 if int(item.get('class', -1)) == 2 else 0
        return (is_core,
                self._range_of(item),
                self._class_priority(int(item.get('class', -1))),
                math.hypot(item['u'] - self.u_center,
                           item['v'] - self.v_center))

    def _should_preempt(self, current, candidate):
        if candidate is current:
            return False
        cur_core = int(current.get('class', -1)) == 2
        cand_core = int(candidate.get('class', -1)) == 2
        if cand_core and not cur_core:
            return False
        if cur_core and not cand_core:
            return True
        cur_range = self._range_of(current)
        cand_range = self._range_of(candidate)
        if math.isfinite(cur_range) and math.isfinite(cand_range):
            if cand_range < cur_range - self.closer_switch_margin_m:
                return True
            if cur_range < cand_range - self.closer_switch_margin_m:
                return False
            return self._class_priority(int(candidate['class'])) < \
                self._class_priority(int(current['class']))
        cur_weight = current.get('weight', 0.0)
        cand_weight = candidate.get('weight', 0.0)
        return cand_weight > cur_weight + 0.25

    def _log_switch(self, best, reason):
        rospy.loginfo(
            "[near_align] priority switch -> class=%d anchor=(%.3f, %.3f) "
            "score=%.2f range=%.2fm weight=%.2f reason=%s",
            best['class'], best['u'], best['v'], best['score'],
            self._range_of(best), best.get('weight', 0.0), reason)

    def _current_target(self, targets, now):
        """优先级：黑色核心最后；前方更近的可框目标优先于远处目标。"""
        all_targets = targets
        best_front = min(all_targets, key=self._front_rank)
        if self.tracked is not None:
            tracked = self.tracked
            same_class = [c for c in all_targets
                          if c['class'] == tracked['class']]
            assoc = None
            if same_class:
                assoc = min(
                    same_class,
                    key=lambda c: math.hypot(c['u'] - tracked['u'],
                                             c['v'] - tracked['v']))
                dist = math.hypot(assoc['u'] - tracked['u'],
                                  assoc['v'] - tracked['v'])
                if dist > self.assoc_gate:
                    assoc = None
            if assoc is not None:
                if best_front is not assoc and self._should_preempt(assoc, best_front):
                    self.tracked = best_front
                    self.track_miss_since = None
                    self._log_switch(best_front, 'closer_front_or_core_last')
                    return best_front, None
                self.tracked = assoc
                self.track_miss_since = None
                return assoc, None

            tracked_core = int(tracked.get('class', -1)) == 2
            best_core = int(best_front.get('class', -1)) == 2
            if not best_core and (tracked_core or
                                  best_front['class'] != tracked['class']):
                self.tracked = best_front
                self.track_miss_since = None
                self._log_switch(best_front, 'front_priority')
                return best_front, None
            if self.track_miss_since is None:
                self.track_miss_since = now
            if now - self.track_miss_since <= self.lost_timeout:
                return None, 'track_lost'
            # 丢失太久，清掉跟踪。同类候选仍在视野但越过关联门限时，
            # 下一帧立即重选；视野里完全没有同类候选时保持一帧 track_lost。
            self.tracked = None
            self.track_miss_since = None
            if not same_class:
                return None, 'track_lost'

        best = best_front
        self.tracked = best
        rospy.loginfo(
            "[near_align] track start: class=%d anchor=(%.3f, %.3f) "
            "score=%.2f priority=%d range=%.2fm weight=%.2f",
            best['class'], best['u'], best['v'], best['score'],
            self._class_priority(best['class']),
            self._range_of(best), best.get('weight', 0.0))
        return best, None

    def _publish(self, valid, ready, centered, target_in_frame, vx, vy, wz,
                 err_u, err_v, confidence, state, frame_id, target_class=-1, image_stamp=None):
        msg = FineAlignFeedback()
        msg.header.stamp = image_stamp if image_stamp is not None else rospy.Time.now()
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
                if self.planned_sub.get_num_connections() > 0:
                    msg = self.planned_msg
                    msg_time = self.planned_time
                else:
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
                # 短暂空帧停车但保留身份；超时后解除关联重新搜索。
                if self.track_miss_since is None:
                    self.track_miss_since = now
                if now - self.track_miss_since > self.lost_timeout:
                    self._reset_tracking()
                self.geom_since = self.zone_since = None
                self._publish(False, False, False, False, 0.0, 0.0, 0.0, 0.0,
                              0.0, 0.0, 'no_target', msg.header.frame_id)
                self._log(now, 'no_target', 'no target-class detections')
                rate.sleep()
                continue

            target, override = self._current_target(targets, now)
            if target is None:
                self.geom_since = self.zone_since = None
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
                          target['class'], image_stamp=msg.header.stamp)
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
