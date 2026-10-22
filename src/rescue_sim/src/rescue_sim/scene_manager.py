"""场景生成：把目标与减速带的布局计算成可 spawn 的规格列表。

纯 Python，不依赖 ROS，便于单元测试。
"""

import math
import random
from dataclasses import dataclass


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0


@dataclass
class SpawnSpec:
    name: str
    model_type: str
    group: str
    static: bool
    pose: Pose


class SceneManager(object):
    def __init__(self, scene_cfg, models_cfg, field_cfg=None):
        self.scene_cfg = scene_cfg
        self.models_cfg = models_cfg
        self.field_cfg = field_cfg or {}

    def initial_scene(self, seed=0):
        return self.target_specs(seed) + self.speed_bump_specs()

    def target_specs(self, seed=0):
        rng = random.Random(seed)
        target_cfg = self.scene_cfg['targets']
        counts = target_cfg['counts']
        types = []
        for kind in ('supply', 'core', 'injured', 'hazard'):
            types.extend([kind] * int(counts.get(kind, 0)))
        if not types:
            return []

        if target_cfg.get('layout', 'grid') == 'random':
            positions = self.sample_positions(len(types), rng)
        else:
            positions = self._grid_positions(len(types))
            rng.shuffle(positions)

        jitter = float(target_cfg.get('jitter', 0.0))
        specs = []
        counters = {}
        for kind, (x, y) in zip(types, positions):
            counters[kind] = counters.get(kind, 0) + 1
            name = 'target_%s_%d' % (kind, counters[kind])
            template = self.models_cfg['templates']['target_' + kind]
            specs.append(SpawnSpec(
                name=name,
                model_type='target_' + kind,
                group='targets',
                static=bool(template.get('static', False)),
                pose=Pose(
                    x + rng.uniform(-jitter, jitter),
                    y + rng.uniform(-jitter, jitter),
                    float(template['default_z']),
                    rng.uniform(-math.pi, math.pi),
                ),
            ))
        return specs

    def speed_bump_specs(self):
        cfg = self.scene_cfg['speed_bumps']
        z = float(cfg['z'])
        specs = []
        for corner_index, (cx, cy) in enumerate(cfg['corners']):
            sx = 1.0 if cx >= 0 else -1.0
            sy = 1.0 if cy >= 0 else -1.0
            for k in range(int(cfg['count_per_row'])):
                offset = float(cfg['to_field_offset']) + k * float(cfg['pitch'])
                specs.append(SpawnSpec(
                    'speed_bump_%d_a%d' % (corner_index, k), 'speed_bump',
                    'speed_bumps', True,
                    Pose(cx - sx * offset, cy, z, 0.0)))
                specs.append(SpawnSpec(
                    'speed_bump_%d_b%d' % (corner_index, k), 'speed_bump',
                    'speed_bumps', True,
                    Pose(cx, cy - sy * offset, z, math.pi / 2.0)))
        return specs

    def sample_positions(self, count, rng):
        """随机布局：沿用网格间距保证目标不重叠，只打乱位置分配。"""
        positions = self._grid_positions(count)
        rng.shuffle(positions)
        return positions

    def _grid_positions(self, count):
        grid = self.scene_cfg['targets']['grid']
        cols = int(grid['cols'])
        rows = int(grid['rows'])
        if count > cols * rows:
            rows = int(math.ceil(count / float(cols)))
        dx, dy = float(grid['dx']), float(grid['dy'])
        cx, cy = grid['center']
        positions = []
        for i in range(count):
            row, col = divmod(i, cols)
            positions.append((
                cx + (col - (cols - 1) / 2.0) * dx,
                cy + (row - (rows - 1) / 2.0) * dy,
            ))
        return positions
