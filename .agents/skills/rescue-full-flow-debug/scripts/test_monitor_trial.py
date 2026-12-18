#!/usr/bin/env python3
"""离线验证监控器；不启动 ROS，不调用真实 perception，不连接板卡。"""
import json
from pathlib import Path
import tempfile
import unittest
from monitor_trial import TrialMonitor


class MonitorTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.calls = []
        self.monitor = TrialMonitor(self.temp.name, lambda: self.calls.append('stop') or 0)

    def test_preparation_rc_and_host_do_not_start_or_stop_trial(self):
        for source in [0, 1, 2, 0]:
            self.monitor.control_source(source)
        self.assertFalse(self.monitor.state['active'])
        self.assertIsNone(self.monitor.state['reason'])
        self.assertEqual(self.calls, [])

    def test_rc_takeover_runs_cleanup_once_and_keeps_original_reason(self):
        self.monitor.observe_log('[decision] ARMED: spawn=1 safe_zone=1')
        self.monitor.control_source(0)
        self.monitor.observe_log('[decision] ABORT: control source is not HOST')
        self.monitor.cleanup()
        self.monitor.cleanup()
        state = json.loads((Path(self.temp.name) / 'status.json').read_text())
        self.assertEqual(state['reason'], 'rc_takeover')
        self.assertTrue(state['cleanup_done'])
        self.assertEqual(self.calls, ['stop'])

    def test_forced_stop_is_distinct_from_rc(self):
        self.monitor.observe_log('[decision] ARMED:')
        self.monitor.control_source(2)
        self.assertEqual(self.monitor.state['reason'], 'forced_stop')

    def test_recoverable_error_keeps_running_but_fatal_ends(self):
        self.monitor.observe_log('[decision] ARMED:\n[ERROR] FineAlign timeout; retry')
        self.assertIsNone(self.monitor.state['reason'])
        self.monitor.observe_log('[FATAL] cannot tick main tree')
        self.assertEqual(self.monitor.state['reason'], 'fatal_log')

    def test_agent_stop_file_ends_trial(self):
        (Path(self.temp.name) / 'stop.request').write_text('no progress; frame lifted vehicle')
        self.monitor.poll_files()
        self.monitor.cleanup()
        self.assertEqual(self.monitor.state['reason'], 'no progress; frame lifted vehicle')
        self.assertEqual(self.calls, ['stop'])

    def test_failed_cleanup_never_reports_success(self):
        self.monitor.stop_fn = lambda: 1
        self.monitor.request_stop('fatal_log')
        self.monitor.cleanup()
        self.assertFalse(self.monitor.state['cleanup_done'])
        self.assertEqual(self.monitor.state['phase'], 'cleanup_failed')

    def test_disconnect_after_start_ends_trial(self):
        self.monitor.online(False)
        self.assertIsNone(self.monitor.state['reason'])
        self.monitor.observe_log('[decision] ARMED:')
        self.monitor.online(False)
        self.assertEqual(self.monitor.state['reason'], 'vehicle_offline')


if __name__ == '__main__':
    unittest.main()
