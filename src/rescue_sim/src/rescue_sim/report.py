"""比赛报告：JSONL 事件流水 + report.json + 终端表格。"""

import datetime
import json
import os
import random
import time


def expand(path):
    return os.path.expanduser(path)


def now_iso():
    return datetime.datetime.now().astimezone().isoformat(timespec='seconds')


class MatchReport(object):
    def __init__(self, base_dir, team, opponent, start_zone, seed):
        self.base_dir = expand(base_dir)
        stamp = time.strftime('%Y%m%d-%H%M%S')
        self.match_id = '%s-%04d' % (stamp, random.randint(0, 9999))
        self.dir = os.path.join(self.base_dir, self.match_id)
        os.makedirs(self.dir, exist_ok=True)
        self.events_path = os.path.join(self.dir, 'events.jsonl')
        self.started_at = now_iso()
        self.team = team
        self.opponent = opponent
        self.start_zone = start_zone
        self.seed = seed
        self.events = []

    def append_events(self, events):
        if not events:
            return
        with open(self.events_path, 'a', encoding='utf-8') as handle:
            for event in events:
                self.events.append(event)
                handle.write(json.dumps(event, ensure_ascii=False) + '\n')

    def finish(self, snapshot):
        payload = {
            'match_id': self.match_id,
            'team': self.team,
            'opponent': self.opponent,
            'start_zone': self.start_zone,
            'seed': self.seed,
            'duration_s': snapshot.get('duration'),
            'started_at': self.started_at,
            'ended_at': now_iso(),
            'end_reason': snapshot.get('end_reason'),
            'scores': {
                'red': snapshot.get('red_score', 0),
                'blue': snapshot.get('blue_score', 0),
                'own': snapshot.get('own_score', 0),
                'opponent': snapshot.get('opponent_score', 0),
            },
            'targets': snapshot.get('targets', []),
            'events': self.events,
        }
        path = os.path.join(self.dir, 'report.json')
        with open(path, 'w', encoding='utf-8') as handle:
            json.dump(payload, handle, ensure_ascii=False, indent=2)
        return path, payload


def load_latest_report(base_dir):
    base_dir = expand(base_dir)
    if not os.path.isdir(base_dir):
        return None
    matches = sorted(
        (name for name in os.listdir(base_dir)
         if os.path.isfile(os.path.join(base_dir, name, 'report.json'))),
        reverse=True)
    if not matches:
        return None
    with open(os.path.join(base_dir, matches[0], 'report.json'),
              'r', encoding='utf-8') as handle:
        return json.load(handle)


def format_report(payload):
    lines = []
    lines.append('Match %s' % payload.get('match_id', '-'))
    lines.append('End reason: %s' % payload.get('end_reason', '-'))
    lines.append('Own: %s  Opponent: %s' % (payload.get('team'),
                                          payload.get('opponent')))
    lines.append('Score  red: %(red)s  blue: %(blue)s  own: %(own)s  opponent: %(opponent)s'
                 % payload.get('scores', {}))
    lines.append('')
    lines.append('%-20s %-8s %-14s %-6s %-6s %s'
                 % ('Target', 'Type', 'Placement', 'Points', 'Settled', 'Owner'))
    for target in payload.get('targets', []):
        lines.append('%-20s %-8s %-14s %-6s %-6s %s' % (
            target.get('name', ''),
            target.get('type', ''),
            target.get('placement', ''),
            target.get('points', 0),
            'Y' if target.get('settled') else 'N',
            target.get('credited_team', ''),
        ))
    return '\n'.join(lines)


def main():
    import argparse
    parser = argparse.ArgumentParser(description='打印最近一场仿真比赛报告')
    parser.add_argument('--dir', default='~/.ros/rescue_referee',
                        help='报告根目录')
    args = parser.parse_args()
    payload = load_latest_report(args.dir)
    if payload is None:
        print('no match report found: %s' % expand(args.dir))
        return
    print(format_report(payload))
