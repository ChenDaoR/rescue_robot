"""比赛状态机与判定核心：纯 Python，不依赖 ROS。"""

import random
from enum import Enum

from rescue_sim.debounce import StableValue
from rescue_sim.geometry import (PLACEMENT_FREE, PLACEMENT_MISSING,
                                 PLACEMENT_OUT, RESCUE_TYPES, TARGET_TYPES,
                                 FieldGeometry, placement_is_valid,
                                 zone_owner)
from rescue_sim.scoring import Ledger


class MatchState(Enum):
    IDLE = 'IDLE'
    READY = 'READY'
    RUNNING = 'RUNNING'
    FINISHED = 'FINISHED'


class TargetTracker(object):
    def __init__(self, name, target_type, debounce_sec):
        self.name = name
        self.type = target_type
        self.debounce = StableValue(debounce_sec, initial=None, fire_first=True)
        self.placement = None
        self.settled = False
        self.penalized = False
        self.credited_team = ''
        self.settled_placement = ''
        self.points = 0
        self.out_of_field_episode = False
        self.last_pose = None

    def reset_flags(self):
        self.settled = False
        self.penalized = False
        self.credited_team = ''
        self.settled_placement = ''
        self.points = 0
        self.out_of_field_episode = False


class RefereeCore(object):
    def __init__(self, field_cfg, match_cfg):
        self.field_cfg = field_cfg
        self.cfg = match_cfg
        self.geom = FieldGeometry(field_cfg)
        self.ledger = Ledger(match_cfg)
        self.robot_name = match_cfg.get('robot', {}).get(
            'model_name', 'rescue_bot')

        self.state = MatchState.IDLE
        self.team = ''
        self.opponent = ''
        self.start_zone = 0
        self.duration = float(match_cfg['match']['duration'])
        self.start_time = 0.0
        self.end_time = 0.0
        self.end_reason = ''
        self.trackers = {}
        self.unlocked = {'red': False, 'blue': False}
        self.robot_zone = StableValue(
            match_cfg['match']['robot_zone_debounce'],
            initial=False, fire_first=False)
        self.return_requests = []
        self.scene_epoch = 0
        self.catalog_revision = 0

        self._events = []
        self._seq = 0
        self._pending_end = ''
        self._finishing = False
        self._rng = random.Random(0)

    # ------------------------------------------------------------- control
    def start(self, now, targets, team, start_zone, duration=-1.0,
              seed=0, auto_start=True, scene_epoch=None,
              catalog_revision=None):
        if team not in ('red', 'blue'):
            raise ValueError('team 必须是 red 或 blue')
        self.team = team
        self.opponent = 'blue' if team == 'red' else 'red'
        self.start_zone = int(start_zone)
        if duration and duration > 0:
            self.duration = float(duration)
        else:
            self.duration = float(self.cfg['match']['duration'])

        self.ledger.clear()
        self.unlocked = {'red': False, 'blue': False}
        self.robot_zone = StableValue(
            self.cfg['match']['robot_zone_debounce'],
            initial=False, fire_first=False)
        self.trackers = {}
        self.return_requests = []
        self._events = []
        self._pending_end = ''
        self.end_reason = ''
        self.start_time = now
        self.end_time = now + self.duration
        self._rng = random.Random(seed)
        if scene_epoch is not None:
            self.scene_epoch = scene_epoch
        if catalog_revision is not None:
            self.catalog_revision = catalog_revision
        self.sync_catalog(targets)

        self.state = MatchState.RUNNING if auto_start else MatchState.READY
        self._emit('MATCH_START', team=team,
                   message='seed=%s zone=%s auto_start=%s'
                           % (seed, start_zone, auto_start))
        return self.state

    def control(self, now, command, reason=''):
        if command == 'start':
            if self.state != MatchState.READY:
                return False, '当前状态 %s 不能发车' % self.state.value
            self.state = MatchState.RUNNING
            self.start_time = now
            self.end_time = now + self.duration
            self._emit('MATCH_START', team=self.team,
                       message=reason or 'manual start')
            return True, 'started'
        if command in ('stop', 'evaluate'):
            if self.state not in (MatchState.RUNNING, MatchState.READY):
                return False, '当前状态 %s 不能结算' % self.state.value
            self.finish(now, reason or command)
            return True, command
        if command == 'reset_score':
            self.ledger.clear()
            for tracker in self.trackers.values():
                tracker.reset_flags()
            return True, 'score reset'
        return False, '未知命令: %s' % command

    def external_scene_reset(self, now, scene_epoch, catalog_revision=0):
        if scene_epoch == self.scene_epoch and self.state != MatchState.IDLE:
            return False
        if self.state in (MatchState.RUNNING, MatchState.READY):
            self.finish(now, 'scene_reset_external')
        self.scene_epoch = scene_epoch
        self.catalog_revision = catalog_revision
        self.state = MatchState.IDLE
        self.ledger.clear()
        self.trackers = {}
        self.unlocked = {'red': False, 'blue': False}
        self.return_requests = []
        self._pending_end = ''
        self.end_reason = 'scene_reset_external'
        self._emit('SCENE_RESET', message='epoch=%s' % scene_epoch)
        return True

    # --------------------------------------------------------------- tick
    def sync_catalog(self, targets):
        debounce = float(self.cfg['match']['debounce_sec'])
        for name, target_type in targets.items():
            if target_type in TARGET_TYPES and name not in self.trackers:
                self.trackers[name] = TargetTracker(name, target_type, debounce)

    def tick(self, now, poses):
        if self.state != MatchState.RUNNING:
            return self.drain_events()

        self._update_robot(now, poses.get(self.robot_name))

        changes = []
        for tracker in list(self.trackers.values()):
            pose = poses.get(tracker.name)
            if pose is None:
                continue
            tracker.last_pose = pose
            placement = self.geom.classify_target(pose[0], pose[1], pose[2])
            stable, changed = tracker.debounce.update(placement, now)
            tracker.placement = stable
            if changed:
                changes.append((tracker, stable))

        changes.sort(key=self._change_sort_key)
        for tracker, placement in changes:
            if self.state != MatchState.RUNNING:
                break
            self._apply_change(now, tracker, placement, allow_finish=True)

        self._check_termination(now)
        return self.drain_events()

    def _update_robot(self, now, pose):
        if pose is None:
            return
        in_opponent = self.geom.robot_in_zone(pose[0], pose[1], self.opponent)
        value, changed = self.robot_zone.update(in_opponent, now)
        if changed and value:
            points = self.ledger.opponent_zone_penalty()
            self.ledger.penalty(self.team, 'robot', points,
                                'robot_in_opponent_zone')
            self._emit('ROBOT_OPPONENT_ZONE', team=self.team,
                       zone=self.opponent, points=points,
                       message='entered opponent safety zone')

    @staticmethod
    def _change_sort_key(item):
        tracker, placement = item
        if placement == PLACEMENT_OUT:
            return 3
        if tracker.type == 'supply':
            return 0
        if tracker.type in ('core', 'injured'):
            return 1
        return 2

    # ------------------------------------------------------ apply changes
    def _apply_change(self, now, tracker, placement, allow_finish=True):
        if placement == PLACEMENT_OUT:
            self._on_out_of_field(now, tracker, allow_finish)
            return

        tracker.out_of_field_episode = False
        owner = zone_owner(placement)

        if tracker.type == 'hazard' and owner is not None:
            self._request_finish(now, 'hazard_in_safety_zone', allow_finish)
            return

        if owner is None:
            if (placement == PLACEMENT_FREE and tracker.settled
                    and self.cfg['match']['auto_return']['scored_ejected']):
                self._request_return(tracker, 'original_zone')
            return

        if owner != self.team:
            # 进入对方安全区：计入对方，不受本方解锁与分区限制
            if not tracker.settled:
                tracker.settled = True
                tracker.credited_team = owner
                tracker.settled_placement = placement
                points = self.ledger.points_for(tracker.type)
                tracker.points += points
                self.ledger.award(owner, tracker.type, points)
                self._emit('TARGET_SETTLED', team=owner, target=tracker,
                           zone=owner, points=points, message='opponent_zone')
            return

        if (tracker.type in ('core', 'injured')
                and not self.unlocked[self.team]):
            self._request_finish(now, 'prerequisite_violation', allow_finish)
            return

        if not placement_is_valid(placement, tracker.type):
            if not tracker.penalized:
                tracker.penalized = True
                points = self.ledger.wrong_area_penalty()
                self.ledger.penalty(owner, tracker.type, points, 'wrong_area')
                self._emit('WRONG_AREA', team=owner, target=tracker,
                           zone=owner, points=points,
                           message='wrong subarea or on fence/divider')
                if self.cfg['match']['auto_return']['wrong_area']:
                    self._request_return(tracker, 'center')
            return

        if not tracker.settled:
            tracker.settled = True
            tracker.credited_team = owner
            tracker.settled_placement = placement
            points = self.ledger.points_for(tracker.type)
            tracker.points += points
            self.ledger.award(owner, tracker.type, points)
            self._emit('TARGET_SETTLED', team=owner, target=tracker,
                       zone=owner, points=points)
            if tracker.type == 'supply':
                self.unlocked[self.team] = True

    def _on_out_of_field(self, now, tracker, allow_finish):
        if tracker.type == 'hazard':
            self._request_finish(now, 'hazard_out_of_field', allow_finish)
            return
        if tracker.settled:
            if self.cfg['match']['auto_return']['scored_ejected']:
                self._request_return(tracker, 'original_zone')
            return
        if tracker.out_of_field_episode:
            return
        tracker.out_of_field_episode = True
        points = self.ledger.out_of_field_penalty(tracker.type)
        self.ledger.penalty(self.team, tracker.type, points, 'out_of_field')
        self._emit('OUT_OF_FIELD', team=self.team, target=tracker,
                   points=points)
        if self.cfg['match']['auto_return']['out_of_field']:
            self._request_return(tracker, 'center')

    def _request_finish(self, now, reason, allow_finish):
        if allow_finish and not self._finishing:
            self.finish(now, reason)
        else:
            self._pending_end = reason

    def _request_return(self, tracker, mode):
        placement = tracker.settled_placement or tracker.placement or ''
        z = tracker.last_pose[2] if tracker.last_pose else 0.026
        self.return_requests.append({
            'name': tracker.name, 'mode': mode,
            'placement': placement, 'z': z})
        self._emit('TARGET_RETURNED', target=tracker, message=mode)

    # ---------------------------------------------------------- terminate
    def _check_termination(self, now):
        if now >= self.end_time:
            self.finish(now, 'time_up')
            return
        rescue = [tracker for tracker in self.trackers.values()
                  if tracker.type in RESCUE_TYPES]
        if rescue and all(tracker.placement
                          and zone_owner(tracker.placement)
                          for tracker in rescue):
            self.finish(now, 'all_targets_placed')

    def finish(self, now, reason):
        if self.state == MatchState.FINISHED:
            return
        if self._finishing:
            self._pending_end = reason
            return
        self._finishing = True
        self._pending_end = ''
        try:
            self._finalize(now)
        finally:
            self._finishing = False
        self.state = MatchState.FINISHED
        self.end_reason = self._pending_end or reason
        self.end_time = now
        self._emit('MATCH_END', team=self.team, message=self.end_reason)

    def _finalize(self, now):
        for tracker in self.trackers.values():
            if tracker.last_pose is None:
                continue
            placement = self.geom.classify_target(*tracker.last_pose)
            if placement != tracker.placement:
                tracker.placement = placement
                self._apply_change(now, tracker, placement,
                                   allow_finish=False)

    # ------------------------------------------------------------ outputs
    def drain_events(self):
        events = self._events
        self._events = []
        return events

    def drain_return_requests(self):
        requests = self.return_requests
        self.return_requests = []
        return requests

    def return_pose(self, request):
        x, y = self.geom.return_position(
            request['mode'], request.get('placement', ''), self._rng)
        return x, y, request.get('z', 0.026)

    def snapshot(self, now):
        if self.state in (MatchState.RUNNING, MatchState.READY):
            elapsed = max(0.0, now - self.start_time)
        elif self.state == MatchState.FINISHED:
            elapsed = max(0.0, self.end_time - self.start_time)
        else:
            elapsed = 0.0
        if self.state == MatchState.IDLE:
            remaining = self.duration
        else:
            remaining = max(0.0, self.duration - elapsed)

        targets = []
        for tracker in sorted(self.trackers.values(), key=lambda t: t.name):
            targets.append({
                'name': tracker.name,
                'type': tracker.type,
                'placement': tracker.placement or PLACEMENT_MISSING,
                'credited_team': tracker.credited_team,
                'settled': tracker.settled,
                'penalized': tracker.penalized,
                'points': tracker.points,
                'pose': tracker.last_pose,
                'stable_time': tracker.debounce.stable_time(now),
            })

        return {
            'match_state': self.state.value,
            'end_reason': self.end_reason,
            'team': self.team,
            'opponent_team': self.opponent,
            'start_zone': self.start_zone,
            'duration': self.duration,
            'elapsed': elapsed,
            'remaining': remaining,
            'red_score': self.ledger.total('red'),
            'blue_score': self.ledger.total('blue'),
            'own_score': self.ledger.total(self.team) if self.team else 0,
            'opponent_score': (self.ledger.total(self.opponent)
                               if self.opponent else 0),
            'scene_epoch': self.scene_epoch,
            'catalog_revision': self.catalog_revision,
            'targets': targets,
        }

    # ------------------------------------------------------------- events
    def _emit(self, event_type, team='', target=None, zone='', points=0,
              message=''):
        self._seq += 1
        self._events.append({
            'seq': self._seq,
            'event_type': event_type,
            'team': team,
            'target_name': target.name if target else '',
            'target_type': target.type if target else '',
            'zone': zone,
            'points': points,
            'message': message,
        })
