import os
import unittest

import yaml

from rescue_sim.scoring import Ledger

HERE = os.path.dirname(os.path.abspath(__file__))


def load(name):
    with open(os.path.join(HERE, '..', 'config', name), encoding='utf-8') as f:
        return yaml.safe_load(f)


class LedgerTest(unittest.TestCase):
    def setUp(self):
        self.ledger = Ledger(load('match.yaml'))

    def test_award_points(self):
        self.ledger.award('red', 'supply', 5)
        self.ledger.award('red', 'core', 10)
        self.ledger.award('blue', 'injured', 15)
        self.assertEqual(self.ledger.total('red'), 15)
        self.assertEqual(self.ledger.total('blue'), 15)
        self.assertEqual(self.ledger.breakdown['red']['supply'], 5)

    def test_penalties_and_clamp(self):
        self.ledger.penalty('red', 'supply', -10, 'wrong_area')
        self.ledger.penalty('red', 'robot', -5, 'robot_in_opponent_zone')
        self.assertEqual(self.ledger.total('red'), 0)
        self.assertEqual(self.ledger.raw['red'], -15)
        self.assertEqual(self.ledger.breakdown['red']['wrong_area'], -10)
        self.assertEqual(self.ledger.breakdown['red']['opponent_zone'], -5)

    def test_clear(self):
        self.ledger.award('red', 'supply', 5)
        self.ledger.clear()
        self.assertEqual(self.ledger.total('red'), 0)


if __name__ == '__main__':
    unittest.main()
