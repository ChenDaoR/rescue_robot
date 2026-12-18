#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""近端框口判定节点：共用相机图像中的 110° 框口 -> FrameGateFeedback。

标定思路：
  - 在 110° 常态、空框状态下拍一张图，标出框口四角（归一化图像坐标）；
  - 框口按“底部开放”处理：只判上边、左边、右边，近边在画面外，不判；
  - 用 bbox 上边的两个角（缩放后）判定是否落在框口内：
      当前标定的框口向下张开，bbox 轴对齐，上边两个角是最远/最窄的约束，
      上边两点都过，下面两点必然也过；
  - bbox 以底边中点为锚乘以 bbox_scale，收掉 YOLO 框偏大的部分；
  - 非对称余量：
      safe_margin 判定“这一块稳稳可套”时向内收；
      risk_extra  判定“别的块会不会被一起套”时向外扩；
  - 框内或压框边的目标总共恰好 1 个即 suitable（110° 半框住即可）；
  - 只有舵机在 110° 时才判定；145° 打散过程直接发 valid=false；
  - 目标、其他类、危险类都使用同一套“开放框口 + 上边两点”的判定。

不做运动控制；微调、前推、抬落框、后退由 AdaptiveCaptureSearch 技能节点执行。
"""

import math
import threading
import time

import rospy

from rescue_control.msg import Detection2DArray, FrameGateFeedback, ServoCommand


def class_allowed(mask, class_id):
    return 0 <= class_id < 32 and ((mask >> class_id) & 1) != 0


class FrameGateNode(object):
    def __init__(self):
        self.detections_topic = rospy.get_param(
            '~detections_topic', '/camera1/detections')
        self.feedback_topic = rospy.get_param(
            '~feedback_topic', '/decision/frame_gate_feedback')
        # 物资组默认包含普通物资(bit0)与核心物资(bit2)；伤员(bit3)单独归类。
        self.target_class_mask = int(rospy.get_param('~target_class_mask', 5))
        self.casualty_class_mask = int(
            rospy.get_param('~casualty_class_mask', 8))
        self.danger_class_mask = int(rospy.get_param('~danger_class_mask', 2))
        self.max_in_frame_targets = int(
            rospy.get_param('~max_in_frame_targets', 3))
        self.max_casualty_targets = int(
            rospy.get_param('~max_casualty_targets', 1))
        self.casualty_capture_enable = bool(
            rospy.get_param('~casualty_capture_enable', True))
        self.min_score = float(rospy.get_param('~min_score', 0.4))

        self.frame_known = bool(rospy.get_param('~frame_calibrated', False))
        # 默认值只是占位，必须按 2.9 的步骤重新标定后把 frame_calibrated 置 true。
        # 顺时针四角：P0 左上、P1 右上、P2 右下、P3 左下；底边开放。
        self.poly = [
            (float(rospy.get_param('~frame_u1', 0.30)),
             float(rospy.get_param('~frame_v1', 0.72))),
            (float(rospy.get_param('~frame_u2', 0.70)),
             float(rospy.get_param('~frame_v2', 0.72))),
            (float(rospy.get_param('~frame_u3', 0.70)),
             float(rospy.get_param('~frame_v3', 0.98))),
            (float(rospy.get_param('~frame_u4', 0.30)),
             float(rospy.get_param('~frame_v4', 0.98))),
        ]

        # 开放底边判定参数。
        self.bbox_scale = float(rospy.get_param('~bbox_scale', 0.80))
        self.safe_margin = float(rospy.get_param('~safe_margin', 0.0))
        self.risk_extra = float(rospy.get_param('~risk_extra', 0.01))
        self.legacy_inside_margin = rospy.get_param('~inside_margin', None)

        # 只在 110° 常态下判定；145° 打散过程不检测。
        self.servo_cmd_topic = rospy.get_param(
            '~servo_cmd_topic', '/decision/cmd_servo')
        self.servo_id = int(rospy.get_param('~servo_id', 2))
        self.valid_angle_deg = float(rospy.get_param('~valid_angle_deg', 110.0))
        self.angle_tol_deg = float(rospy.get_param('~angle_tol_deg', 4.0))
        self.servo_valid_delay = float(
            rospy.get_param('~servo_valid_delay', 0.2))

        self.single_w = float(rospy.get_param('~single_w', 0.10))
        self.min_gap_ratio = float(rospy.get_param('~min_gap_ratio', 0.5))

        self.k_vx_u = float(rospy.get_param('~k_vx_u', 0.0))
        self.k_vx_v = float(rospy.get_param('~k_vx_v', -0.75))
        self.k_vy_u = float(rospy.get_param('~k_vy_u', -0.5))
        self.k_vy_v = float(rospy.get_param('~k_vy_v', 0.0))

        self.lost_timeout = float(rospy.get_param('~lost_timeout', 0.7))
        self.publish_rate = float(rospy.get_param('~publish_rate', 20.0))
        self._validate_params()

        self.lock = threading.Lock()
        self.latest_msg = None
        self.latest_time = None
        self.detection_seq = 0
        self.servo_angle = None
        self.servo_time = None
        self.last_log_time = 0.0
        self.last_state = None

        self.pub = rospy.Publisher(self.feedback_topic, FrameGateFeedback,
                                   queue_size=5)
        self.sub = rospy.Subscriber(self.detections_topic, Detection2DArray,
                                    self._on_detections, queue_size=5)
        self.servo_sub = rospy.Subscriber(
            self.servo_cmd_topic, ServoCommand, self._on_servo_cmd,
            queue_size=10)
        rospy.on_shutdown(self._on_shutdown)

        rospy.loginfo(
            "[frame_gate] %s -> %s calibrated=%d poly=%s "
            "scale=%.2f safe_margin=%.3f risk_extra=%.3f gap_ratio=%.2f "
            "servo=%d valid_angle=%.1f+/-%.1f delay=%.2f "
            "mat_mask=0x%02x cas_mask=0x%02x danger_mask=0x%02x "
            "max_targets=%d max_casualty=%d casualty_enable=%d",
            self.detections_topic, self.feedback_topic,
            1 if self.frame_known else 0,
            ",".join("(%.3f,%.3f)" % p for p in self.poly),
            self.bbox_scale, self.safe_margin, self.risk_extra,
            self.min_gap_ratio, self.servo_id, self.valid_angle_deg,
            self.angle_tol_deg, self.servo_valid_delay,
            self.target_class_mask, self.casualty_class_mask,
            self.danger_class_mask, self.max_in_frame_targets,
            self.max_casualty_targets,
            1 if self.casualty_capture_enable else 0)
        if self.legacy_inside_margin is not None:
            rospy.logwarn(
                "[frame_gate] ~inside_margin is deprecated and ignored; "
                "use ~safe_margin / ~risk_extra")
        if not self.frame_known:
            rospy.logwarn("[frame_gate] frame polygon is NOT calibrated; "
                          "set ~frame_calibrated:=true after calibration")

    def _validate_params(self):
        if self.target_class_mask < 0:
            self.target_class_mask = 5
        if self.casualty_class_mask < 0:
            self.casualty_class_mask = 0
        if self.danger_class_mask < 0:
            self.danger_class_mask = 0
        if self.max_in_frame_targets < 1:
            self.max_in_frame_targets = 1
        if self.max_casualty_targets < 1:
            self.max_casualty_targets = 1
        if self.casualty_capture_enable and (
                self.casualty_class_mask & self.target_class_mask):
            rospy.logwarn(
                "[frame_gate] casualty_class_mask overlaps target_class_mask; "
                "material mask takes priority")
        self.min_score = max(0.0, min(1.0, self.min_score))
        self.bbox_scale = max(0.3, min(1.0, self.bbox_scale))
        self.safe_margin = max(0.0, min(0.2, self.safe_margin))
        self.risk_extra = max(0.0, min(0.2, self.risk_extra))
        self.servo_id = max(1, self.servo_id)
        self.angle_tol_deg = max(0.0, min(30.0, self.angle_tol_deg))
        self.servo_valid_delay = max(0.0, min(2.0, self.servo_valid_delay))
        self.single_w = max(0.01, self.single_w)
        self.min_gap_ratio = max(0.0, self.min_gap_ratio)
        self.lost_timeout = max(0.05, self.lost_timeout)
        self.publish_rate = max(1.0, self.publish_rate)

    def _on_detections(self, msg):
        with self.lock:
            self.latest_msg = msg
            self.latest_time = time.monotonic()
            self.detection_seq += 1

    def _on_servo_cmd(self, msg):
        if int(msg.id) != self.servo_id:
            return
        angle = float(msg.angle_deg)
        if not math.isfinite(angle) or (self.servo_id == 2 and not 110 <= angle <= 150):
            return
        now = time.monotonic()
        with self.lock:
            changed = (self.servo_angle is None or
                       abs(angle - self.servo_angle) > 1e-6)
            self.servo_angle = angle
            if changed:
                self.servo_time = now

    def _servo_state(self, now):
        with self.lock:
            angle = self.servo_angle
            stamp = self.servo_time
        if angle is None or stamp is None:
            return False, 'servo_unknown', angle
        if abs(angle - self.valid_angle_deg) > self.angle_tol_deg:
            return False, 'not_at_rest', angle
        if now - stamp < self.servo_valid_delay:
            return False, 'servo_settling', angle
        return True, '', angle

    def _items(self, msg):
        width = float(msg.image_width)
        height = float(msg.image_height)
        if width <= 0.0 or height <= 0.0:
            return []
        items = []
        for det in msg.detections:
            score = float(det.score)
            if score < self.min_score:
                continue
            if det.x2 <= det.x1 or det.y2 <= det.y1:
                continue
            x1 = float(det.x1) / width
            y1 = float(det.y1) / height
            x2 = float(det.x2) / width
            y2 = float(det.y2) / height
            u = 0.5 * (x1 + x2)
            v = 0.5 * (y1 + y2)
            if not (0.0 <= u <= 1.0 and 0.0 <= v <= 1.0):
                continue
            items.append({
                'class': int(det.class_id),
                'score': score,
                'u': u,
                'v': v,
                'w': x2 - x1,
                'h': y2 - y1,
                'x1': x1,
                'y1': y1,
                'x2': x2,
                'y2': y2,
            })
        return items

    def _top_edge_v(self, u):
        u1, v1 = self.poly[0]
        u2, v2 = self.poly[1]
        if abs(u2 - u1) < 1e-9:
            return 0.5 * (v1 + v2)
        return v1 + (v2 - v1) * (u - u1) / (u2 - u1)

    def _left_edge_u(self, v):
        u1, v1 = self.poly[0]
        u4, v4 = self.poly[3]
        if abs(v4 - v1) < 1e-9:
            return 0.5 * (u1 + u4)
        return u1 + (u4 - u1) * (v - v1) / (v4 - v1)

    def _right_edge_u(self, v):
        u2, v2 = self.poly[1]
        u3, v3 = self.poly[2]
        if abs(v3 - v2) < 1e-9:
            return 0.5 * (u2 + u3)
        return u2 + (u3 - u2) * (v - v2) / (v3 - v2)

    def _scaled_top_corners(self, item):
        """bbox 以底边中点为锚缩放后，返回上边两个角。"""
        s = self.bbox_scale
        cx = item['u']
        y_bottom = item['v'] + 0.5 * item['h']
        y_top = y_bottom - s * item['h']
        half_w = 0.5 * s * item['w']
        return (cx - half_w, y_top), (cx + half_w, y_top)

    def _point_in_open(self, p, margin):
        """底部开放的框口：只判上边、左边、右边。

        margin 正数=向内收（更严），负数=向外扩（风险区）。
        """
        u, v = p
        if v < self._top_edge_v(u) + margin:
            return False
        if u < self._left_edge_u(v) + margin:
            return False
        if u > self._right_edge_u(v) - margin:
            return False
        return True

    def _item_in_region(self, item, margin):
        """bbox 缩放后的上边两个角都在开放框口内。"""
        tl, tr = self._scaled_top_corners(item)
        return (self._point_in_open(tl, margin) and
                self._point_in_open(tr, margin))

    def _item_touches_region(self, item, expand):
        """保守判定：未缩放 bbox 任意关键点落进开放框口（向外扩 expand）。

        用于伤员/危险/其他类别的互斥保护，避免大框（如 80mm 伤员）
        只露边时因上边两点规则漏计，导致物资和伤员被同时框住。
        """
        pts = [
            (item['x1'], item['y1']),
            (item['x2'], item['y1']),
            (item['x1'], item['y2']),
            (item['x2'], item['y2']),
            (item['u'], item['v']),
            (item['u'], item['y1']),
            (item['u'], item['y2']),
            (item['x1'], item['v']),
            (item['x2'], item['v']),
        ]
        for p in pts:
            if self._point_in_open(p, -expand):
                return True
        # bbox 横跨框口：检查框口上边若干点是否落在 bbox 内。
        u1, v1 = self.poly[0]
        u2, v2 = self.poly[1]
        top_v = 0.5 * (v1 + v2)
        for u in (u1, 0.5 * (u1 + u2), u2):
            if item['x1'] <= u <= item['x2'] and \
                    item['y1'] <= top_v <= item['y2']:
                return True
        return False

    def _pair_gap(self, a, b):
        du = b['u'] - a['u']
        dv = b['v'] - a['v']
        dist = math.hypot(du, dv)
        if dist < 1e-6:
            return -max(a['w'], b['w'])
        ux = abs(du) / dist
        uy = abs(dv) / dist
        ea = 0.5 * (ux * a['w'] + uy * a['h'])
        eb = 0.5 * (ux * b['w'] + uy * b['h'])
        return dist - (ea + eb)

    def _centroid(self):
        n = float(len(self.poly))
        return (sum(p[0] for p in self.poly) / n,
                sum(p[1] for p in self.poly) / n)

    def _adjust_dir(self, keeper, other):
        du = keeper['u'] - other['u']
        dv = keeper['v'] - other['v']
        norm = math.hypot(du, dv)
        if norm < 1e-6:
            return 0.0, 0.0
        du /= norm
        dv /= norm
        bx = self.k_vx_u * du + self.k_vx_v * dv
        by = self.k_vy_u * du + self.k_vy_v * dv
        norm = math.hypot(bx, by)
        if norm < 1e-6:
            return 0.0, 0.0
        return bx / norm, by / norm

    def _publish(self, valid, inside_target, partial_target, inside_other,
                 target_count, suitable, separable, forbidden, pair_gap,
                 adjust, keeper, other, confidence, state, frame_id,
                 detection_seq=0):
        msg = FrameGateFeedback()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = frame_id
        msg.valid = valid
        msg.frame_known = self.frame_known
        msg.target_count = target_count
        msg.inside_target_count = inside_target
        msg.partial_target_count = partial_target
        msg.inside_other_count = inside_other
        msg.suitable = suitable
        msg.separable = separable
        msg.forbidden_blocked = forbidden
        msg.pair_gap = pair_gap
        msg.adjust_vx = adjust[0]
        msg.adjust_vy = adjust[1]
        msg.detection_seq = detection_seq
        msg.keeper_class_id = -1
        if keeper is not None:
            msg.keeper_u = keeper['u']
            msg.keeper_v = keeper['v']
            msg.keeper_class_id = keeper['class']
        if other is not None:
            msg.other_u = other['u']
            msg.other_v = other['v']
        msg.confidence = confidence
        msg.state = state
        self.pub.publish(msg)

    def _log(self, now, state, text):
        # 舵机未就绪状态只在状态变化时打印；正常判定状态最多每 5 s 一条。
        periodic = state not in ('servo_unknown', 'not_at_rest', 'servo_settling')
        if state != self.last_state or \
                (periodic and now - self.last_log_time >= 5.0):
            self.last_state = state
            self.last_log_time = now
            rospy.loginfo("[frame_gate] %s", text)

    def run(self):
        rate = rospy.Rate(self.publish_rate)
        while not rospy.is_shutdown():
            now = time.monotonic()
            with self.lock:
                msg = self.latest_msg
                msg_time = self.latest_time
                detection_seq = self.detection_seq

            if msg is None:
                rate.sleep()
                continue

            frame_id = msg.header.frame_id
            servo_ok, servo_state, servo_angle = self._servo_state(now)
            if not servo_ok:
                self._publish(False, 0, 0, 0, 0, False, False, False, 0.0,
                              (0.0, 0.0), None, None, 0.0, servo_state,
                              frame_id)
                angle_text = ('unknown' if servo_angle is None
                              else '%.1f' % servo_angle)
                self._log(
                    now, servo_state,
                    'servo angle=%s; only judge at %.1f+/-%.1f deg'
                    % (angle_text, self.valid_angle_deg, self.angle_tol_deg))
                rate.sleep()
                continue

            if msg_time is None or now - msg_time > self.lost_timeout:
                self._publish(False, 0, 0, 0, 0, False, False, False, 0.0,
                              (0.0, 0.0), None, None, 0.0, 'no_target',
                              frame_id)
                self._log(now, 'no_target', 'no fresh detections')
                rate.sleep()
                continue

            if not self.frame_known:
                self._publish(True, 0, 0, 0, 0, False, False, False, 0.0,
                              (0.0, 0.0), None, None, 0.0, 'uncalibrated',
                              frame_id)
                self._log(now, 'uncalibrated',
                          'frame polygon not calibrated; set frame_calibrated')
                rate.sleep()
                continue

            items = self._items(msg)
            targets = [i for i in items
                       if class_allowed(self.target_class_mask, i['class'])]
            casualties = [i for i in items
                          if not class_allowed(self.target_class_mask,
                                               i['class']) and
                          class_allowed(self.casualty_class_mask, i['class'])]
            others = [i for i in items
                      if not class_allowed(self.target_class_mask, i['class'])
                      and not class_allowed(self.casualty_class_mask,
                                            i['class'])]

            # safe：稳稳在框内；risky：只在扩张后的风险区内（压边/临界）。
            safe_targets = []
            risky_targets = []
            for item in targets:
                if self._item_in_region(item, self.safe_margin):
                    safe_targets.append(item)
                elif self._item_in_region(item, -self.risk_extra):
                    risky_targets.append(item)

            # 其他类/危险类/伤员按未缩放 bbox 保守判定是否碰到框口，
            # 避免大框只露边时漏计。
            other_touch = [i for i in others
                           if self._item_touches_region(i, self.risk_extra)]
            casualty_touch = [i for i in casualties
                              if self._item_touches_region(i, self.risk_extra)]
            forbidden = any(class_allowed(self.danger_class_mask, i['class'])
                            for i in other_touch)
            cas_count = len(casualty_touch)

            inside_target = len(safe_targets)
            partial_target = len(risky_targets)
            in_frame_target = inside_target + partial_target

            keeper = None
            other = None
            gap = 0.0
            adjust = (0.0, 0.0)
            confidence = 0.0
            separable = False

            # 只有“纯伤员框”才走伤员分支；物资与伤员同框时两个条件都不满足。
            casualty_hit = (self.casualty_capture_enable and cas_count > 0
                            and in_frame_target == 0)
            if casualty_hit:
                inside_other = len(other_touch)
                inside_target = cas_count
                partial_target = 0
                in_frame_target = cas_count
                suitable = (1 <= cas_count <= self.max_casualty_targets and
                            inside_other == 0)
                keeper = casualty_touch[0]
                confidence = min(i['score'] for i in casualty_touch)
                if cas_count == 2 and inside_other == 0:
                    # 两个伤员同框时与物资双块一样先尝试有限步横向偏移，
                    # 避免只能直接落入定向撞击而把两块一起推着走。
                    first, second = casualty_touch[0], casualty_touch[1]
                    cu, cv = self._centroid()
                    if math.hypot(second['u'] - cu, second['v'] - cv) < \
                            math.hypot(first['u'] - cu, first['v'] - cv):
                        keeper, other = second, first
                    else:
                        keeper, other = first, second
                    gap = self._pair_gap(keeper, other)
                    separable = gap >= self.min_gap_ratio * self.single_w
                    adjust = self._adjust_dir(keeper, other)
                    confidence = min(keeper['score'], other['score'])
            else:
                # 伤员未启用或与物资同框时，都计入 other 以拒绝该框。
                inside_other = len(other_touch) + cas_count
                suitable = (1 <= in_frame_target <= self.max_in_frame_targets
                            and inside_other == 0)
                if inside_other == 0 and partial_target == 0 and \
                        inside_target == 2:
                    keeper, other = safe_targets[0], safe_targets[1]
                    cu, cv = self._centroid()
                    if math.hypot(safe_targets[1]['u'] - cu,
                                  safe_targets[1]['v'] - cv) < \
                            math.hypot(safe_targets[0]['u'] - cu,
                                       safe_targets[0]['v'] - cv):
                        keeper, other = safe_targets[1], safe_targets[0]
                    gap = self._pair_gap(keeper, other)
                    separable = gap >= self.min_gap_ratio * self.single_w
                    adjust = self._adjust_dir(keeper, other)
                    confidence = min(keeper['score'], other['score'])
                elif inside_other == 0 and inside_target == 1 and \
                        partial_target >= 1:
                    # 一块稳稳在框内、其余在风险区：沿“远离最近风险块”的
                    # 方向继续微调。风险块可能不止一个，取与框内块间隙最小
                    # 的那个。
                    keeper = safe_targets[0]
                    other = min(risky_targets,
                                key=lambda p: self._pair_gap(keeper, p))
                    gap = self._pair_gap(keeper, other)
                    separable = True
                    adjust = self._adjust_dir(keeper, other)
                    confidence = min(keeper['score'], other['score'])
                elif in_frame_target == 1:
                    keeper = (safe_targets[0] if safe_targets
                              else risky_targets[0])
                    confidence = keeper['score']
                elif in_frame_target > 1 and inside_other == 0:
                    confidence = min(i['score']
                                     for i in safe_targets + risky_targets)

            if suitable:
                if casualty_hit:
                    state = 'casualty_ok'
                elif in_frame_target > 1:
                    state = 'multi_ok'
                else:
                    state = 'single_ok'
            elif casualty_hit:
                state = 'pair_separated' if separable else 'casualty_blocked'
            elif separable:
                state = 'pair_separated'
            elif inside_other > 0:
                state = 'other_block'
            elif inside_target == 2:
                state = 'pair_tight'
            elif inside_target > 2:
                state = 'multi'
            elif partial_target > 0:
                state = 'partial'
            else:
                state = 'no_target'

            active_total = cas_count if casualty_hit else len(targets)
            self._publish(True, inside_target, partial_target, inside_other,
                          active_total, suitable, separable, forbidden, gap,
                          adjust, keeper, other, confidence, state,
                          frame_id, detection_seq)
            self._log(
                now, state,
                'inside=%d partial=%d other=%d cas=%d gap=%+.3f suitable=%s '
                'separable=%s forbidden=%s adjust=(%.2f, %.2f) state=%s '
                'scale=%.2f sm=%.3f re=%.3f'
                % (inside_target, partial_target, inside_other, cas_count,
                   gap, suitable, separable, forbidden, adjust[0], adjust[1],
                   state, self.bbox_scale, self.safe_margin,
                   self.risk_extra))
            rate.sleep()

    def _on_shutdown(self):
        try:
            self._publish(False, 0, 0, 0, 0, False, False, False, 0.0,
                          (0.0, 0.0), None, None, 0.0, 'shutdown', '')
        except Exception:
            pass


def main():
    rospy.init_node('frame_gate_node')
    FrameGateNode().run()


if __name__ == '__main__':
    main()
