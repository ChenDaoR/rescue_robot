"""裁判节点：订阅模型状态与环境目录，运行判定核心并发布比赛状态。"""

import json
import os
import random
import threading

import rospkg
import rospy
import yaml
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Point, Pose
from std_msgs.msg import String

from rescue_sim.msg import MatchEvent, RefereeState, TargetStatus
from rescue_sim.report import MatchReport
from rescue_sim.srv import (ControlMatch, ControlMatchResponse, EnvCommand,
                            EnvCommandRequest, StartMatch, StartMatchResponse)
from rescue_sim.state_machine import MatchState, RefereeCore

TARGET_KINDS = ('supply', 'core', 'injured', 'hazard')


def load_yaml(path):
    with open(path, 'r', encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def semantic_type(model_type):
    for kind in TARGET_KINDS:
        if model_type == 'target_' + kind:
            return kind
    return None


class RefereeNode(object):
    def __init__(self):
        self.package_dir = rospkg.RosPack().get_path('rescue_sim')
        config_dir = os.path.join(self.package_dir, 'config')
        self.field_cfg = load_yaml(rospy.get_param(
            '~field_config', os.path.join(config_dir, 'field_zones.yaml')))
        self.match_cfg = load_yaml(rospy.get_param(
            '~match_config', os.path.join(config_dir, 'match.yaml')))

        self.team = rospy.get_param('~team', 'red')
        self.start_zone = int(rospy.get_param('~start_zone', 1))
        self.duration = float(rospy.get_param(
            '~duration', self.match_cfg['match']['duration']))
        self.auto_start = bool(rospy.get_param('~auto_start', False))
        self.output_dir = rospy.get_param(
            '~output_dir', self.match_cfg['match']['output_dir'])
        self.model_states_topic = rospy.get_param(
            '~model_states_topic', '/referee/model_states')

        self.core = RefereeCore(self.field_cfg, self.match_cfg)
        self.lock = threading.Lock()
        self.poses = {}
        self.catalog = {}
        self.targets = {}
        self.report = None
        self._reported = True
        self._auto_start_pending = self.auto_start
        self._return_seq = 0

        self.state_pub = rospy.Publisher(
            '/referee/state', RefereeState, queue_size=1)
        self.event_pub = rospy.Publisher(
            '/referee/events', MatchEvent, queue_size=100)

        rospy.Subscriber(self.model_states_topic, ModelStates,
                         self._on_model_states, queue_size=1)
        rospy.Subscriber('/env/catalog', String,
                         self._on_catalog, queue_size=1)

        self.env_command = rospy.ServiceProxy('/env/command', EnvCommand)
        # rospy ServiceProxy 非持久连接不是线程安全的；裁判的服务线程与
        # 定时器线程都会调用环境控制器，必须串行化。
        self._env_lock = threading.Lock()
        self.start_service = rospy.Service(
            '/referee/start_match', StartMatch, self._handle_start_match)
        self.control_service = rospy.Service(
            '/referee/control_match', ControlMatch, self._handle_control)

        rate = float(rospy.get_param(
            '~tick_rate', self.match_cfg['match']['tick_rate']))
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / rate), self._tick)
        rospy.loginfo('referee ready: team=%s zone=%s auto_start=%s',
                      self.team, self.start_zone, self.auto_start)

    # ------------------------------------------------------------ inputs
    def _on_model_states(self, msg):
        poses = {}
        for name, pose in zip(msg.name, msg.pose):
            poses[name] = (pose.position.x, pose.position.y, pose.position.z)
        with self.lock:
            self.poses = poses

    def _on_catalog(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            rospy.logwarn('cannot parse /env/catalog')
            return
        targets = {}
        for model in data.get('models', []):
            kind = semantic_type(model.get('type', ''))
            if kind:
                targets[model['name']] = kind
        epoch = int(data.get('scene_epoch', 0))
        revision = int(data.get('catalog_revision', 0))

        with self.lock:
            self.catalog = data
            self.targets = targets
            if (self.core.state != MatchState.IDLE
                    and epoch != self.core.scene_epoch):
                self.core.external_scene_reset(
                    rospy.Time.now().to_sec(), epoch, revision)
                self._reported = True
            elif revision != self.core.catalog_revision:
                self.core.sync_catalog(targets)
                self.core.catalog_revision = revision

        if self._auto_start_pending and targets:
            self._auto_start_pending = False
            self._start_from_catalog(epoch, revision)

    # ----------------------------------------------------------- services
    def _handle_start_match(self, req):
        try:
            return self._start_match_impl(req)
        except Exception as exc:  # noqa: BLE001 - 服务边界必须返回响应
            rospy.logerr('start_match failed: %s', exc)
            return StartMatchResponse(False, 'start_match failed: %s' % exc, 0)

    def _start_match_impl(self, req):
        now = rospy.Time.now().to_sec()
        team = req.team or self.team
        start_zone = int(req.start_zone) if req.start_zone else self.start_zone
        duration = req.duration if req.duration > 0 else self.duration
        seed = (int(req.random_seed) if req.random_seed >= 0
                else random.randint(0, 10 ** 6))
        if req.reset_scene:
            rospy.loginfo('start_match: reset scene seed=%s zone=%s',
                          seed, start_zone)
            response = self._env_call(EnvCommandRequest(
                command='reset_scene',
                params_json=json.dumps(
                    {'seed': seed, 'start_zone': start_zone})))
            if not response.success:
                return StartMatchResponse(False, response.message, 0)
            epoch = int(response.scene_epoch)
            revision = int(response.catalog_revision)
            targets = {}
            for name in response.affected_models:
                kind = semantic_type(self._type_of_name(name))
                if kind:
                    targets[name] = kind
        else:
            with self.lock:
                targets = dict(self.targets)
                epoch = int(self.catalog.get('scene_epoch', 0))
                revision = int(self.catalog.get('catalog_revision', 0))

        with self.lock:
            self.core.start(now, targets, team, start_zone, duration, seed,
                            bool(req.auto_start), epoch, revision)
            self.team = team
            self.start_zone = start_zone
            self.report = MatchReport(self.output_dir, team,
                                      self.core.opponent, start_zone, seed)
            self._reported = False
        rospy.loginfo('start_match: running epoch=%s targets=%d',
                      epoch, len(targets))
        return StartMatchResponse(True, 'ok', epoch)

    def _start_from_catalog(self, epoch, revision):
        with self.lock:
            if not self.targets:
                self._auto_start_pending = True
                return
            now = rospy.Time.now().to_sec()
            self.core.start(now, dict(self.targets), self.team,
                            self.start_zone, self.duration,
                            random.randint(0, 10 ** 6), True,
                            epoch, revision)
            self.report = MatchReport(
                self.output_dir, self.team, self.core.opponent,
                self.start_zone, -1)
            self._reported = False
            rospy.loginfo('auto start with %d targets', len(self.targets))

    def _handle_control(self, req):
        try:
            now = rospy.Time.now().to_sec()
            with self.lock:
                ok, message = self.core.control(now, req.command, req.reason)
                if ok and self.core.state == MatchState.FINISHED:
                    self._reported = True
                    if self.report is not None:
                        path, _ = self.report.finish(self.core.snapshot(now))
                        rospy.loginfo('match report: %s', path)
            return ControlMatchResponse(ok, message)
        except Exception as exc:  # noqa: BLE001 - 服务边界必须返回响应
            rospy.logerr('control_match failed: %s', exc)
            return ControlMatchResponse(False, 'control failed: %s' % exc)

    # --------------------------------------------------------------- tick
    def _tick(self, _event):
        now = rospy.Time.now().to_sec()
        with self.lock:
            events = self.core.tick(now, self.poses)
            moves = [(request, self.core.return_pose(request))
                     for request in self.core.drain_return_requests()]
            snapshot = self.core.snapshot(now)
            finished = self.core.state == MatchState.FINISHED
            if self.report is not None:
                self.report.append_events(events)

        for request, (x, y, z) in moves:
            self._move_target(request['name'], x, y, z)

        self._publish_state(snapshot)
        for event in events:
            self._publish_event(event)

        if finished and not self._reported:
            self._reported = True
            if self.report is not None:
                path, _ = self.report.finish(snapshot)
                rospy.loginfo('match report: %s', path)

    def _move_target(self, name, x, y, z):
        try:
            self._env_call(EnvCommandRequest(
                command='move', model_name=name,
                pose=Pose(position=Point(x=x, y=y, z=z))))
        except rospy.ServiceException as exc:
            rospy.logwarn('return %s failed: %s', name, exc)

    def _env_call(self, request):
        with self._env_lock:
            return self.env_command(request)

    # ------------------------------------------------------------ outputs
    def _publish_state(self, snapshot):
        msg = RefereeState()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = 'world'
        msg.match_state = snapshot['match_state']
        msg.end_reason = snapshot['end_reason']
        msg.team = snapshot['team']
        msg.opponent_team = snapshot['opponent_team']
        msg.start_zone = snapshot['start_zone']
        msg.duration = snapshot['duration']
        msg.elapsed = snapshot['elapsed']
        msg.remaining = snapshot['remaining']
        msg.physics_paused = bool(self.catalog.get('physics_paused', False))
        msg.red_score = snapshot['red_score']
        msg.blue_score = snapshot['blue_score']
        msg.own_score = snapshot['own_score']
        msg.opponent_score = snapshot['opponent_score']
        msg.scene_epoch = snapshot['scene_epoch']
        msg.catalog_revision = snapshot['catalog_revision']
        msg.targets = [self._target_status(item) for item in snapshot['targets']]
        self.state_pub.publish(msg)

    @staticmethod
    def _target_status(item):
        status = TargetStatus()
        status.name = item['name']
        status.type = item['type']
        status.placement = item['placement']
        status.credited_team = item['credited_team']
        status.settled = item['settled']
        status.penalized = item['penalized']
        status.points = item['points']
        status.stable_time = item['stable_time']
        pose = item['pose']
        if pose is not None:
            status.pose.position.x = pose[0]
            status.pose.position.y = pose[1]
            status.pose.position.z = pose[2]
        return status

    def _publish_event(self, event):
        msg = MatchEvent()
        msg.header.stamp = rospy.Time.now()
        msg.header.seq = event['seq']
        msg.seq = event['seq']
        msg.event_type = event['event_type']
        msg.team = event['team']
        msg.target_name = event['target_name']
        msg.target_type = event['target_type']
        msg.zone = event['zone']
        msg.points = event['points']
        msg.message = event['message']
        self.event_pub.publish(msg)

    @staticmethod
    def _type_of_name(name):
        for kind in TARGET_KINDS:
            if name.startswith('target_' + kind):
                return 'target_' + kind
        return name


def main():
    rospy.init_node('referee')
    RefereeNode()
    rospy.spin()


if __name__ == '__main__':
    main()
