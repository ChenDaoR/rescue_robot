import os
import unittest

import yaml

from rescue_sim.scene_manager import SceneManager

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    with open(os.path.join(HERE, '..', 'config', name), encoding='utf-8') as f:
        return yaml.safe_load(f)


class SceneManagerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene_cfg = load('scene.yaml')
        cls.models_cfg = load('models.yaml')
        cls.field_cfg = load('field_zones.yaml')
        cls.manager = SceneManager(cls.scene_cfg, cls.models_cfg,
                                   cls.field_cfg)

    def test_target_counts(self):
        specs = self.manager.target_specs(seed=0)
        self.assertEqual(len(specs), 20)
        counts = {}
        for spec in specs:
            counts[spec.model_type] = counts.get(spec.model_type, 0) + 1
        self.assertEqual(counts['target_supply'], 8)
        self.assertEqual(counts['target_core'], 4)
        self.assertEqual(counts['target_injured'], 4)
        self.assertEqual(counts['target_hazard'], 4)

    def test_speed_bump_count(self):
        specs = self.manager.speed_bump_specs()
        self.assertEqual(len(specs), 24)
        self.assertTrue(all(spec.static for spec in specs))
        self.assertTrue(all(spec.group == 'speed_bumps' for spec in specs))

    def test_seed_is_reproducible(self):
        first = self.manager.target_specs(seed=7)
        second = self.manager.target_specs(seed=7)
        self.assertEqual([(s.name, s.pose.x, s.pose.y) for s in first],
                         [(s.name, s.pose.x, s.pose.y) for s in second])

    def test_random_layout_keeps_separation(self):
        self.scene_cfg['targets']['layout'] = 'random'
        manager = SceneManager(self.scene_cfg, self.models_cfg,
                               self.field_cfg)
        specs = manager.target_specs(seed=3)
        self.assertEqual(len(specs), 20)
        dx = self.scene_cfg['targets']['grid']['dx']
        jitter = self.scene_cfg['targets']['jitter']
        min_sep = dx - 2.0 * jitter
        points = [(s.pose.x, s.pose.y) for s in specs]
        for i, (x1, y1) in enumerate(points):
            for x2, y2 in points[i + 1:]:
                distance = ((x1 - x2) ** 2 + (y1 - y2) ** 2) ** 0.5
                self.assertGreaterEqual(distance + 1e-9, min_sep)


if __name__ == '__main__':
    unittest.main()
