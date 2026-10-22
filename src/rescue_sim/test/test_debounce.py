import unittest

from rescue_sim.debounce import StableValue


class StableValueTest(unittest.TestCase):
    def test_brief_blip_is_not_committed(self):
        value = StableValue(0.5, initial='A', fire_first=False)
        value.update('A', 0.0)
        stable, changed = value.update('B', 1.0)
        self.assertEqual(stable, 'A')
        self.assertFalse(changed)
        stable, changed = value.update('B', 1.4)
        self.assertEqual(stable, 'A')
        self.assertFalse(changed)

    def test_stable_change_commits_after_threshold(self):
        value = StableValue(0.5, initial='A', fire_first=False)
        value.update('A', 0.0)
        value.update('B', 1.0)
        stable, changed = value.update('B', 1.6)
        self.assertEqual(stable, 'B')
        self.assertTrue(changed)

    def test_first_value_fires_once(self):
        value = StableValue(0.5, initial=None, fire_first=True)
        stable, changed = value.update('A', 0.0)
        self.assertEqual(stable, 'A')
        self.assertTrue(changed)
        stable, changed = value.update('A', 0.1)
        self.assertFalse(changed)

    def test_force_commits_immediately(self):
        value = StableValue(0.5, initial='A', fire_first=False)
        value.update('A', 0.0)
        stable, changed = value.force('B', 0.1)
        self.assertEqual(stable, 'B')
        self.assertTrue(changed)


if __name__ == '__main__':
    unittest.main()
