#!/usr/bin/env python3
"""主机单元验证：全图候选、目标关联和空帧恢复；不启动设备。"""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location(
    'near_align_node', Path(__file__).resolve().parents[1] / 'scripts/near_align_node.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class SingleCameraCaptureTest(unittest.TestCase):
    def setUp(self):
        self.node = MODULE.NearAlignNode.__new__(MODULE.NearAlignNode)
        for key, value in dict(full_frame_search=True, near_min_v=.52,
                               min_score=.4, target_class_mask=5,
                               forbid_class_mask=2, use_bottom_center=False,
                               tracked=None, track_miss_since=None,
                               assoc_gate=.12, lost_timeout=.7,
                               u_center=.5, v_center=.77,
                               score_casualty=15.0, score_material=5.0,
                               score_core=1.0, range_weight_threshold_m=1.5,
                               min_distance_for_weight_m=0.25,
                               closer_switch_margin_m=0.10,
                               cam_hfov_deg=86.25, cam_fy_px=634.0,
                               cam_cx_px=675.0, cam_cy_px=360.0,
                               cam_pitch_deg=32.04, cam_height_m=0.15).items():
            setattr(self.node, key, value)
        self.logging = patch.object(MODULE.rospy, 'loginfo')
        self.logging.start()
        self.addCleanup(self.logging.stop)

    def test_upper_image_candidate_and_legacy_roi(self):
        det = SimpleNamespace(class_id=0, score=.9, x1=40, x2=60, y1=10, y2=30)
        msg = SimpleNamespace(image_width=100, image_height=100, detections=[det])
        self.assertEqual(len(self.node._candidates(msg)[0]), 1)
        self.node.full_frame_search = False
        self.assertEqual(self.node._candidates(msg)[0], [])

    def test_lock_ignores_other_closer_target(self):
        self.node.tracked = dict(u=.3, v=.3, score=.9, **{'class': 0})
        original = dict(u=.32, v=.31, score=.8, **{'class': 0})
        other = dict(u=.5, v=.77, score=.99, **{'class': 0})
        self.assertIs(self.node._current_target([other, original], 1)[0], original)

    def test_lock_never_crosses_class_and_recovers(self):
        self.node.tracked = dict(u=.3, v=.3, score=.9, **{'class': 0})
        other = dict(u=.3, v=.3, score=.9, **{'class': 2})
        self.assertIsNone(self.node._current_target([other], 1)[0])
        self.assertIsNone(self.node._current_target([other], 1.8)[0])
        self.assertIs(self.node._current_target([other], 1.9)[0], other)

    def test_lost_track_stops_before_reselection(self):
        self.node.tracked = dict(u=.2, v=.2, score=.9, **{'class': 0})
        other = dict(u=.8, v=.8, score=.9, **{'class': 0})
        self.assertEqual(self.node._current_target([other], 1), (None, 'track_lost'))
        self.assertIs(self.node._current_target([other], 1.8)[0], other)

    def test_nearer_front_target_preempts_far_tracked_target(self):
        self.node.tracked = dict(
            u=.30, v=.30, score=.9, range_m=.80, weight=10.0, **{'class': 3})
        far = dict(u=.31, v=.31, score=.88, range_m=.80, weight=10.0,
                   **{'class': 3})
        near = dict(u=.50, v=.70, score=.80, range_m=.40, weight=3.0,
                    **{'class': 0})
        picked, override = self.node._current_target([far, near], 1)
        self.assertIs(picked, near)
        self.assertIsNone(override)

    def test_black_core_is_selected_last_even_when_closer(self):
        core = dict(u=.50, v=.60, score=.95, range_m=.20, weight=7.5,
                    **{'class': 2})
        material = dict(u=.50, v=.65, score=.80, range_m=.80, weight=9.38,
                        **{'class': 0})
        picked, override = self.node._current_target([core, material], 1)
        self.assertIs(picked, material)
        self.assertIsNone(override)

    def test_tracked_black_core_yields_to_non_core(self):
        self.node.tracked = dict(
            u=.50, v=.60, score=.95, range_m=.20, weight=7.5, **{'class': 2})
        core = dict(u=.50, v=.60, score=.95, range_m=.20, weight=7.5,
                    **{'class': 2})
        material = dict(u=.45, v=.62, score=.80, range_m=.90, weight=8.33,
                        **{'class': 0})
        picked, override = self.node._current_target([core, material], 1)
        self.assertIs(picked, material)
        self.assertIsNone(override)

    def test_nonfinite_confidence_rejected(self):
        det = SimpleNamespace(class_id=0, score=float('nan'), x1=40, x2=60, y1=10, y2=30)
        msg = SimpleNamespace(image_width=100, image_height=100, detections=[det])
        self.assertEqual(self.node._candidates(msg)[0], [])


if __name__ == '__main__':
    unittest.main()
