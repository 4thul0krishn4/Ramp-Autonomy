#!/usr/bin/env python3
"""Tests for HealthMonitor's required-node liveness check.

For issue #4. The check used to share a loop with the RTF sampler, which
blocks 4 s in measure_rtf and then waits `period` (20 s by default), so a
watchdog death went unnoticed for up to about 24 s while DiffDrive held the
robot's last command. It now runs on its own clock.

test_detects_while_sampler_is_blocked is the one that pins the fix: it fails
against the shared-loop version.

Run: python -m unittest validation/test_harness_liveness.py -v
"""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                'phase8', 'harness'))
import harness_guard as hg  # noqa: E402

POLL = 0.02          # stand-in for LIVENESS_PERIOD_S, to keep tests quick
DEADLINE = 3.0       # generous; the point is "fast", not an exact figure


class LivenessTest(unittest.TestCase):
    def setUp(self):
        self._saved = (hg.measure_rtf, hg.detect_world, hg.missing_nodes,
                       hg.LIVENESS_PERIOD_S)
        hg.detect_world = lambda: None
        hg.measure_rtf = lambda *a, **k: None
        hg.LIVENESS_PERIOD_S = POLL
        self.gone = ()
        hg.missing_nodes = lambda *a, **k: self.gone
        self.monitor = None

    def tearDown(self):
        if self.monitor is not None:
            self.monitor._stop.set()
        (hg.measure_rtf, hg.detect_world, hg.missing_nodes,
         hg.LIVENESS_PERIOD_S) = self._saved

    def _start(self, period=20.0):
        self.monitor = hg.HealthMonitor(period=period).start()
        return self.monitor

    def _wait_for_loss(self, monitor, deadline=DEADLINE):
        end = time.time() + deadline
        while monitor.lost_at is None and time.time() < end:
            time.sleep(0.005)
        return monitor.lost_at

    def test_healthy_host_records_no_loss(self):
        monitor = self._start()
        time.sleep(POLL * 10)
        self.assertIsNone(monitor.lost_at)
        self.assertEqual(monitor.lost_nodes, ())

    def test_detects_a_node_going_missing(self):
        monitor = self._start()
        self.gone = ('cmd_vel_watchdog_node',)
        self.assertIsNotNone(self._wait_for_loss(monitor), 'never noticed')
        self.assertEqual(monitor.lost_nodes, ('cmd_vel_watchdog_node',))

    def test_detects_while_sampler_is_blocked(self):
        # The regression. measure_rtf blocks far longer than the deadline, as
        # the real one does for 4 s, and the sampler then waits `period` on top.
        # Sharing one loop made detection hostage to both.
        hg.measure_rtf = lambda *a, **k: time.sleep(30)
        monitor = self._start(period=20.0)
        self.gone = ('cmd_vel_watchdog_node',)
        start = time.time()
        self.assertIsNotNone(self._wait_for_loss(monitor),
                             'detection is still behind the RTF sampler')
        self.assertLess(time.time() - start, DEADLINE)

    def test_first_loss_is_kept_not_overwritten(self):
        monitor = self._start()
        self.gone = ('cmd_vel_watchdog_node',)
        first = self._wait_for_loss(monitor)
        time.sleep(POLL * 5)
        self.assertEqual(monitor.lost_at, first,
                         'a node that dies and restarts still invalidates the trial')

    def test_summary_carries_the_loss(self):
        monitor = self._start()
        self.gone = ('cmd_vel_watchdog_node',)
        self._wait_for_loss(monitor)
        summary = monitor.summary()
        self.assertIn('cmd_vel_watchdog_node', str(summary))

    def test_stop_returns_and_does_not_hang(self):
        monitor = self._start()
        monitor.stop()
        self.assertFalse(monitor._liveness_th.is_alive())

    def test_default_poll_is_well_under_the_sampler_period(self):
        default = self._saved[3]
        self.assertLess(default, 1.0)
        self.assertLess(default, hg.HealthMonitor().period)


if __name__ == '__main__':
    unittest.main()
