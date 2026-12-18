#!/usr/bin/env python3
"""全流程联调监控；实际运行需要当前任务授权。帮助与离线单元测试不接触设备。"""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET


class TrialMonitor:
    """状态判定独立于 ROS，允许在主机验证结束与清理行为。"""
    def __init__(self, trial_dir, stop_fn):
        self.directory = Path(trial_dir)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.stop_fn = stop_fn
        self.lock = threading.RLock()
        self.state = dict(phase='waiting', active=False, source=None,
                          online=None, reason=None, cleanup_done=False)
        self.cleaned = False
        self.save()

    def save(self):
        with self.lock:
            path = self.directory / 'status.tmp'
            path.write_text(json.dumps(self.state), encoding='utf-8')
            os.replace(path, self.directory / 'status.json')

    def event(self, name, **values):
        with self.lock:
            with (self.directory / 'events.jsonl').open('a', encoding='utf-8') as out:
                out.write(json.dumps(dict(time=time.time(), event=name, **values)) + '\n')

    def request_stop(self, reason):
        with self.lock:
            if self.state['reason'] is None:
                self.state['reason'] = reason
                self.event('stop_requested', reason=reason)
            self.save()

    def control_source(self, source):
        with self.lock:
            if source != self.state['source']:
                self.event('control_source', source=source)
            self.state['source'] = source
            if self.state['active'] and source in (0, 2):
                self.request_stop('rc_takeover' if source == 0 else 'forced_stop')
            self.save()

    def online(self, value):
        with self.lock:
            self.state['online'] = value
            if self.state['active'] and not value:
                self.request_stop('vehicle_offline')
            self.save()

    def observe_log(self, text):
        with self.lock:
            if '[decision] ARMED:' in text and not self.state['active']:
                self.state.update(active=True, phase='running')
                self.event('trial_active')
            # 普通 ERROR 可能是节点的一次可恢复失败，不自动截断整轮重试。
            for marker, reason in [('[decision] ABORT', 'decision_abort'),
                                   ('[FATAL]', 'fatal_log'),
                                   ('process has died', 'process_died'),
                                   ('Traceback (most recent call last)', 'exception'),
                                   ('tree status -> FAILURE', 'main_tree_failure'),
                                   ('tree status -> SUCCESS', 'main_tree_success'),
                                   ('process has finished cleanly', 'decision_exited')]:
                if marker in text:
                    self.request_stop(reason)
                    break
            self.save()

    def poll_files(self):
        path = self.directory / 'decision.log'
        if path.exists():
            self.observe_log(path.read_text(encoding='utf-8', errors='replace'))
        for name in ['startup.failed', 'stop.request']:
            path = self.directory / name
            if path.exists():
                self.request_stop(path.read_text(encoding='utf-8').strip() or name)

    def cleanup(self):
        with self.lock:
            if self.cleaned:
                return
            self.cleaned = True
            self.state['phase'] = 'stopping'
            self.save()
        try:
            code = self.stop_fn()
            with self.lock:
                self.state.update(phase='stopped' if code == 0 else 'cleanup_failed',
                                  stop_returncode=code, cleanup_done=(code == 0))
        except Exception as exc:
            with self.lock:
                self.state.update(phase='cleanup_failed', cleanup_error=str(exc))
        self.event('cleanup_finished', phase=self.state['phase'])
        self.save()


def process_identity(pid):
    """记录内核启动时刻，避免复用旧 PID 结束无关进程。"""
    try:
        return Path('/proc/{}/stat'.format(pid)).read_text().rsplit(')', 1)[1].split()[19]
    except (OSError, IndexError):
        return None


def main():
    parser = argparse.ArgumentParser(description='Monitor an authorized rescue_robot full-flow trial')
    parser.add_argument('--project-root', required=True)
    parser.add_argument('--trial-dir', required=True)
    parser.add_argument('--stop-timeout', type=float, default=50.0)
    args = parser.parse_args()
    project = Path(args.project_root).resolve()
    package = project / 'src/rescue_control/package.xml'
    if not package.exists() or ET.parse(str(package)).findtext('name') != 'rescue_control':
        parser.error('This monitor is restricted to the rescue_robot project')
    if not (project / 'AGENTS.md').is_file():
        parser.error('Missing project collaboration instructions')
    if args.stop_timeout <= 0:
        parser.error('stop-timeout must be positive')
    perception = shutil.which('perception')
    if not perception:
        parser.error('perception command unavailable; source the board environment first')
    # 延迟导入，使 --help、状态判定单元测试不需要 ROS 或板卡。
    import rospy
    from rescue_control.msg import VehicleState
    from std_msgs.msg import Bool

    directory = Path(args.trial_dir).resolve()
    startup = [None]

    def stop_stack():
        if startup[0] is not None:
            pid, identity = startup[0]
            if process_identity(pid) == identity:
                try:
                    if os.getpgid(pid) == pid:
                        os.killpg(pid, signal.SIGTERM)
                    else:
                        os.kill(pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        with (directory / 'stop.log').open('w', encoding='utf-8') as out:
            return subprocess.run([perception, 'stop'], stdout=out,
                                  stderr=subprocess.STDOUT,
                                  timeout=args.stop_timeout).returncode

    monitor = TrialMonitor(directory, stop_stack)
    signal.signal(signal.SIGTERM, lambda *_: monitor.request_stop('monitor_terminated'))
    signal.signal(signal.SIGINT, lambda *_: monitor.request_stop('monitor_interrupted'))
    try:
        rospy.init_node('rescue_full_flow_monitor', anonymous=True, disable_signals=True)
        rospy.Subscriber('/vehicle/state', VehicleState,
                         lambda message: monitor.control_source(message.source))
        rospy.Subscriber('/vehicle/online', Bool,
                         lambda message: monitor.online(message.data))
        rospy.on_shutdown(lambda: monitor.request_stop('ros_shutdown'))
        (directory / 'monitor.ready').write_text('ready\n', encoding='utf-8')
        while monitor.state['reason'] is None:
            if startup[0] is None and (directory / 'startup.pid').exists():
                try:
                    pid = int((directory / 'startup.pid').read_text().strip())
                    identity = process_identity(pid)
                    if identity is not None:
                        startup[0] = (pid, identity)
                except ValueError:
                    monitor.request_stop('invalid_startup_pid')
            monitor.poll_files()
            time.sleep(.1)
    except Exception as exc:
        monitor.event('monitor_exception', error=str(exc))
        monitor.request_stop('monitor_exception')
    finally:
        monitor.cleanup()
    return 0 if monitor.state['cleanup_done'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
