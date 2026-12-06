#!/usr/bin/env python3
"""针对运行中仿真的集成自检。

用法（另一终端先启动 arena.launch）:
    source devel/setup.bash
    rosrun rescue_sim manual_integration_scene_control.py
"""

import json
import time

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import Point, Pose, Quaternion, Twist

from rescue_sim.msg import RefereeState
from rescue_sim.srv import (ControlMatch, ControlMatchRequest, EnvCommand,
                            EnvCommandRequest, StartMatch, StartMatchRequest)


class Probe(object):
    def __init__(self):
        self.state = None
        self.events = []
        rospy.Subscriber('/referee/state', RefereeState, self._on_state,
                         queue_size=1)
        self.start = rospy.ServiceProxy('/referee/start_match', StartMatch)
        self.control = rospy.ServiceProxy('/referee/control_match',
                                          ControlMatch)
        self.env = rospy.ServiceProxy('/env/command', EnvCommand)
        self.set_state = rospy.ServiceProxy('/gazebo/set_model_state',
                                            SetModelState)

    def _on_state(self, msg):
        self.state = msg

    def wait_state(self, predicate, timeout=15.0):
        deadline = time.time() + timeout
        while time.time() < deadline and not rospy.is_shutdown():
            if self.state is not None and predicate(self.state):
                return True
            time.sleep(0.1)
        return False

    def start_match(self, zone=1, seed=7, auto_start=True):
        response = self.start(StartMatchRequest(
            team='red', start_zone=zone, duration=180.0, random_seed=seed,
            reset_scene=True, auto_start=auto_start))
        assert response.success, response.message
        return response.scene_epoch

    def place(self, model, x, y, z=0.03):
        self.set_state(ModelState(
            model_name=model,
            pose=Pose(position=Point(x=x, y=y, z=z),
                      orientation=Quaternion(w=1.0)),
            twist=Twist(), reference_frame='world'))

    def target(self, name):
        for item in self.state.targets:
            if item.name == name:
                return item
        return None


RED_SUPPLY = (-0.1575, 1.32)
RED_INJURED = (0.1575, 1.32)
BLUE_SUPPLY = (0.1575, -1.32)
OUT = (1.70, 0.0)


def check(label, condition):
    print('%s  %s' % ('PASS' if condition else 'FAIL', label))
    if not condition:
        raise AssertionError(label)


def main():
    rospy.init_node('manual_integration_scene_control', anonymous=True)
    probe = Probe()
    assert probe.wait_state(lambda s: True, 20.0), 'no /referee/state'

    print('== reset and start ==')
    epoch = probe.start_match(zone=1, seed=11)
    check('match running', probe.wait_state(
        lambda s: s.match_state == 'RUNNING' and s.scene_epoch == epoch))
    check('20 targets', len(probe.state.targets) == 20)

    print('== supply scores and unlocks ==')
    probe.place('target_supply_1', *RED_SUPPLY)
    check('supply settled', probe.wait_state(
        lambda s: (probe.target('target_supply_1') is not None
                   and probe.target('target_supply_1').settled), 10.0))
    check('red score >= 5', probe.state.red_score >= 5)

    print('== wrong subarea penalty ==')
    probe.place('target_supply_2', *RED_INJURED)
    check('supply penalized', probe.wait_state(
        lambda s: (probe.target('target_supply_2') is not None
                   and probe.target('target_supply_2').penalized), 10.0))

    print('== opponent zone credits opponent ==')
    probe.place('target_supply_3', *BLUE_SUPPLY)
    check('blue score >= 5', probe.wait_state(lambda s: s.blue_score >= 5,
                                              10.0))

    print('== out of field penalty ==')
    before = probe.state.red_score
    probe.place('target_supply_4', *OUT)
    check('out of field event', probe.wait_state(
        lambda s: s.red_score < before or s.red_score == 0, 10.0))

    print('== hazard ends match ==')
    probe.start_match(zone=1, seed=12)
    probe.wait_state(lambda s: s.match_state == 'RUNNING')
    probe.place('target_hazard_1', *RED_SUPPLY)
    check('hazard ends match', probe.wait_state(
        lambda s: (s.match_state == 'FINISHED'
                   and s.end_reason == 'hazard_in_safety_zone'), 10.0))

    print('== prerequisite violation ==')
    probe.start_match(zone=2, seed=13)
    probe.wait_state(lambda s: s.match_state == 'RUNNING')
    probe.place('target_core_1', *RED_SUPPLY)
    check('core before unlock ends match', probe.wait_state(
        lambda s: (s.match_state == 'FINISHED'
                   and s.end_reason == 'prerequisite_violation'), 10.0))

    print('== environment control ==')
    response = probe.env(EnvCommandRequest(command='remove_obstacles'))
    check('remove bumps', response.success)
    response = probe.env(EnvCommandRequest(command='restore_obstacles'))
    check('restore bumps', response.success)
    response = probe.env(EnvCommandRequest(
        command='randomize_targets',
        params_json=json.dumps({'seed': 99})))
    check('randomize targets', response.success)
    response = probe.env(EnvCommandRequest(
        command='reset_scene', params_json=json.dumps(
            {'seed': 5, 'start_zone': 3})))
    check('reset scene', response.success)

    probe.control(ControlMatchRequest(command='stop', reason='integration'))
    print('ALL CHECKS PASSED')


if __name__ == '__main__':
    main()
