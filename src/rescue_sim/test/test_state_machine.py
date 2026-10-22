import os
import unittest

import yaml

from rescue_sim.state_machine import MatchState, RefereeCore

HERE = os.path.dirname(os.path.abspath(__file__))

FREE = (0.0, 0.0, 0.026)
RED_SUPPLY = (-0.15, 1.32, 0.026)
RED_INJURED = (0.15, 1.32, 0.026)
BLUE_SUPPLY = (0.15, -1.32, 0.026)
BLUE_INJURED = (-0.15, -1.32, 0.026)
OUT = (1.70, 0.0, 0.026)


def load(name):
    with open(os.path.join(HERE, '..', 'config', name), encoding='utf-8') as f:
        return yaml.safe_load(f)


class StateMachineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.field_cfg = load('field_zones.yaml')
        cls.match_cfg = load('match.yaml')

    def make_core(self, targets, team='red', duration=180.0):
        core = RefereeCore(self.field_cfg, self.match_cfg)
        core.start(0.0, targets, team, 1, duration, 0, True)
        return core

    @staticmethod
    def settle(core, start_time, name, pose):
        core.tick(start_time, {name: FREE})
        core.tick(start_time + 1.0, {name: pose})
        core.tick(start_time + 1.0 + float(
            core.cfg['match']['debounce_sec']) + 0.01, {name: pose})

    def test_supply_scores_and_unlocks(self):
        core = self.make_core({'target_supply_1': 'supply',
                               'target_core_1': 'core'})
        self.settle(core, 0.0, 'target_supply_1', RED_SUPPLY)
        self.assertEqual(core.ledger.total('red'), 5)
        self.assertTrue(core.unlocked['red'])
        self.assertEqual(core.state, MatchState.RUNNING)

    def test_core_before_unlock_ends_match(self):
        core = self.make_core({'target_core_1': 'core',
                               'target_supply_1': 'supply'})
        self.settle(core, 0.0, 'target_core_1', RED_SUPPLY)
        self.assertEqual(core.state, MatchState.FINISHED)
        self.assertEqual(core.end_reason, 'prerequisite_violation')

    def test_hazard_in_zone_ends_match(self):
        core = self.make_core({'target_hazard_1': 'hazard',
                               'target_supply_1': 'supply'})
        self.settle(core, 0.0, 'target_hazard_1', RED_SUPPLY)
        self.assertEqual(core.state, MatchState.FINISHED)
        self.assertEqual(core.end_reason, 'hazard_in_safety_zone')

    def test_hazard_out_of_field_ends_match(self):
        core = self.make_core({'target_hazard_1': 'hazard',
                               'target_supply_1': 'supply'})
        self.settle(core, 0.0, 'target_hazard_1', OUT)
        self.assertEqual(core.state, MatchState.FINISHED)
        self.assertEqual(core.end_reason, 'hazard_out_of_field')

    def test_wrong_area_penalty(self):
        core = self.make_core({'target_supply_1': 'supply',
                               'target_core_1': 'core'})
        self.settle(core, 0.0, 'target_supply_1', RED_INJURED)
        self.assertEqual(core.ledger.raw['red'], -10)
        self.assertTrue(core.trackers['target_supply_1'].penalized)
        self.assertTrue(core.drain_return_requests())

    def test_opponent_zone_credits_opponent(self):
        core = self.make_core({'target_supply_1': 'supply',
                               'target_core_1': 'core'})
        self.settle(core, 0.0, 'target_supply_1', BLUE_SUPPLY)
        self.assertEqual(core.ledger.total('blue'), 5)
        self.assertEqual(core.ledger.total('red'), 0)

    def test_out_of_field_penalty_and_return(self):
        core = self.make_core({'target_supply_1': 'supply',
                               'target_core_1': 'core'})
        self.settle(core, 0.0, 'target_supply_1', OUT)
        self.assertEqual(core.ledger.raw['red'], -5)
        requests = core.drain_return_requests()
        self.assertTrue(requests)
        self.assertEqual(requests[0]['mode'], 'center')

    def test_robot_opponent_zone_penalty_once(self):
        core = self.make_core({'target_supply_1': 'supply',
                               'target_core_1': 'core'})
        robot = {'rescue_bot': (0.0, -1.32, 0.05)}
        core.tick(0.0, robot)
        core.tick(1.0, robot)
        core.tick(1.4, robot)
        self.assertEqual(core.ledger.raw['red'], -5)
        core.tick(2.0, robot)
        self.assertEqual(core.ledger.raw['red'], -5)

    def test_all_targets_placed_ends_match(self):
        core = self.make_core({'target_supply_1': 'supply',
                               'target_injured_1': 'injured'})
        self.settle(core, 0.0, 'target_supply_1', RED_SUPPLY)
        self.settle(core, 3.0, 'target_injured_1', RED_INJURED)
        self.assertEqual(core.state, MatchState.FINISHED)
        self.assertEqual(core.end_reason, 'all_targets_placed')

    def test_time_up(self):
        core = self.make_core({'target_supply_1': 'supply'}, duration=2.0)
        core.tick(0.0, {'target_supply_1': FREE})
        core.tick(2.1, {'target_supply_1': FREE})
        self.assertEqual(core.state, MatchState.FINISHED)
        self.assertEqual(core.end_reason, 'time_up')

    def test_finalize_scores_last_moment_placement(self):
        core = self.make_core({'target_supply_1': 'supply',
                               'target_core_1': 'core'}, duration=10.0)
        core.tick(0.0, {'target_supply_1': FREE})
        core.tick(9.9, {'target_supply_1': RED_SUPPLY})
        core.tick(10.1, {'target_supply_1': RED_SUPPLY})
        self.assertEqual(core.state, MatchState.FINISHED)
        self.assertEqual(core.ledger.total('red'), 5)

    def test_external_scene_reset_clears_state(self):
        core = self.make_core({'target_supply_1': 'supply'})
        self.settle(core, 0.0, 'target_supply_1', RED_SUPPLY)
        core.external_scene_reset(5.0, scene_epoch=9)
        self.assertEqual(core.state, MatchState.IDLE)
        self.assertEqual(core.ledger.total('red'), 0)
        self.assertEqual(core.scene_epoch, 9)

    def test_manual_start_from_ready(self):
        core = RefereeCore(self.field_cfg, self.match_cfg)
        core.start(0.0, {'target_supply_1': 'supply'}, 'red', 1, 180.0,
                   0, auto_start=False)
        self.assertEqual(core.state, MatchState.READY)
        ok, _ = core.control(3.0, 'start')
        self.assertTrue(ok)
        self.assertEqual(core.state, MatchState.RUNNING)


if __name__ == '__main__':
    unittest.main()
