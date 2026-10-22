import os
import unittest

import yaml

from rescue_sim.geometry import (FieldGeometry, placement_is_valid,
                                 zone_owner)

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    with open(os.path.join(HERE, '..', 'config', name), encoding='utf-8') as f:
        return yaml.safe_load(f)


class GeometryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.geom = FieldGeometry(load('field_zones.yaml'))

    def test_red_supply_is_west(self):
        self.assertEqual(self.geom.classify_target(-0.15, 1.32, 0.026),
                         'RED_SUPPLY')
        self.assertEqual(self.geom.classify_target(0.15, 1.32, 0.026),
                         'RED_INJURED')

    def test_blue_is_mirrored(self):
        self.assertEqual(self.geom.classify_target(0.15, -1.32, 0.026),
                         'BLUE_SUPPLY')
        self.assertEqual(self.geom.classify_target(-0.15, -1.32, 0.026),
                         'BLUE_INJURED')

    def test_wall_and_divider_are_wrong(self):
        self.assertEqual(self.geom.classify_target(0.0, 1.485, 0.12),
                         'RED_WRONG')
        self.assertEqual(self.geom.classify_target(0.0, 1.335, 0.12),
                         'RED_WRONG')

    def test_free_and_out(self):
        self.assertEqual(self.geom.classify_target(0.0, 0.0, 0.026), 'FREE')
        self.assertEqual(self.geom.classify_target(1.6, 0.0, 0.026),
                         'OUT_OF_FIELD')
        self.assertEqual(self.geom.classify_target(0.0, 0.0, -0.2),
                         'OUT_OF_FIELD')

    def test_zone_owner(self):
        self.assertEqual(zone_owner('RED_SUPPLY'), 'red')
        self.assertEqual(zone_owner('BLUE_INJURED'), 'blue')
        self.assertIsNone(zone_owner('FREE'))
        self.assertIsNone(zone_owner('OUT_OF_FIELD'))

    def test_valid_placement(self):
        self.assertTrue(placement_is_valid('RED_SUPPLY', 'supply'))
        self.assertTrue(placement_is_valid('BLUE_SUPPLY', 'core'))
        self.assertTrue(placement_is_valid('RED_INJURED', 'injured'))
        self.assertFalse(placement_is_valid('RED_INJURED', 'supply'))
        self.assertFalse(placement_is_valid('RED_WRONG', 'supply'))
        self.assertFalse(placement_is_valid('RED_SUPPLY', 'hazard'))

    def test_robot_in_zone_uses_inflation(self):
        self.assertTrue(self.geom.robot_in_zone(0.0, -1.32, 'blue'))
        self.assertTrue(self.geom.robot_in_zone(0.0, -1.0, 'blue'))
        self.assertFalse(self.geom.robot_in_zone(0.0, -0.8, 'blue'))


if __name__ == '__main__':
    unittest.main()
