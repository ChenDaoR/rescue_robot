"""场地几何判定：纯 Python，不依赖 ROS。"""

PLACEMENT_FREE = 'FREE'
PLACEMENT_OUT = 'OUT_OF_FIELD'
PLACEMENT_MISSING = 'MISSING'

TARGET_TYPES = ('supply', 'core', 'injured', 'hazard')
RESCUE_TYPES = ('supply', 'core', 'injured')

EXPECTED_SUBAREA = {
    'supply': 'SUPPLY',
    'core': 'SUPPLY',
    'injured': 'INJURED',
}


def in_rect(x, y, rect):
    xmin, xmax, ymin, ymax = rect
    return xmin <= x <= xmax and ymin <= y <= ymax


def zone_owner(placement):
    if placement.startswith('RED_'):
        return 'red'
    if placement.startswith('BLUE_'):
        return 'blue'
    return None


def placement_is_valid(placement, target_type):
    expected = EXPECTED_SUBAREA.get(target_type)
    if expected is None:
        return False
    return placement.endswith('_' + expected)


class FieldGeometry(object):
    def __init__(self, field_cfg):
        self.cfg = field_cfg
        self.field = field_cfg['field']
        self.zones = field_cfg['safety_zones']
        self.center_rect = field_cfg['center_region']['rect']
        self.start_zones = field_cfg['start_zones']

    def out_of_field(self, x, y, z):
        half = self.field['half'] + self.field['out_of_field_margin']
        return (z < self.field['min_z'] or abs(x) > half or abs(y) > half)

    def classify_target(self, x, y, z):
        if self.out_of_field(x, y, z):
            return PLACEMENT_OUT
        for team in ('red', 'blue'):
            zone = self.zones[team]
            if not in_rect(x, y, zone['outer_rect']):
                continue
            if (z > zone['wall_capture_z']
                    and any(in_rect(x, y, band) for band in zone['wall_bands'])):
                return '%s_WRONG' % team.upper()
            if in_rect(x, y, zone['supply']):
                return '%s_SUPPLY' % team.upper()
            if in_rect(x, y, zone['injured']):
                return '%s_INJURED' % team.upper()
            return '%s_WRONG' % team.upper()
        return PLACEMENT_FREE

    def robot_in_zone(self, x, y, team):
        rect = self.zones[team]['outer_rect']
        margin = self.field['robot_inflation']
        return (rect[0] - margin <= x <= rect[1] + margin
                and rect[2] - margin <= y <= rect[3] + margin)

    def return_position(self, mode, placement, rng):
        if mode == 'original_zone' and placement:
            team = zone_owner(placement)
            if placement.endswith('_SUPPLY'):
                rect = self.zones[team]['supply']
            elif placement.endswith('_INJURED'):
                rect = self.zones[team]['injured']
            else:
                rect = self.center_rect
            return self._rect_point(rect, rng, margin=0.03)
        return self._rect_point(self.center_rect, rng, margin=0.01)

    def start_pose(self, zone_id):
        zone = self.start_zones[str(zone_id)]
        return zone['center'][0], zone['center'][1], float(zone['yaw'])

    @staticmethod
    def _rect_point(rect, rng, margin=0.0):
        xmin, xmax, ymin, ymax = rect
        xmin, xmax = xmin + margin, xmax - margin
        ymin, ymax = ymin + margin, ymax - margin
        if xmin > xmax:
            xmin = xmax = (xmin + xmax) / 2.0
        if ymin > ymax:
            ymin = ymax = (ymin + ymax) / 2.0
        return rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)
