"""计分账本：纯 Python。"""

BREAKDOWN_KEYS = ('supply', 'core', 'injured',
                  'wrong_area', 'opponent_zone', 'out_of_field')

_PENALTY_KEY = {
    'wrong_area': 'wrong_area',
    'robot_in_opponent_zone': 'opponent_zone',
    'out_of_field': 'out_of_field',
}


class Ledger(object):
    def __init__(self, match_cfg):
        self.cfg = match_cfg
        self.clear()

    def clear(self):
        self.raw = {'red': 0, 'blue': 0}
        self.breakdown = {
            team: {key: 0 for key in BREAKDOWN_KEYS}
            for team in ('red', 'blue')
        }

    def award(self, team, target_type, points):
        self.raw[team] += points
        if target_type in self.breakdown[team]:
            self.breakdown[team][target_type] += points

    def penalty(self, team, target_type, points, reason):
        self.raw[team] += points
        key = _PENALTY_KEY.get(reason, 'out_of_field')
        self.breakdown[team][key] += points

    def total(self, team):
        value = self.raw.get(team, 0)
        if self.cfg['match'].get('clamp_score_at_zero', True):
            return max(0, value)
        return value

    def points_for(self, target_type):
        return int(self.cfg['points'].get(target_type, 0))

    def out_of_field_penalty(self, target_type):
        return int(self.cfg['penalties']['out_of_field'].get(target_type, 0))

    def wrong_area_penalty(self):
        return int(self.cfg['penalties']['wrong_area'])

    def opponent_zone_penalty(self):
        return int(self.cfg['penalties']['robot_in_opponent_zone'])
