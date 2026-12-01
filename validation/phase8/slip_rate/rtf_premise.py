#!/usr/bin/env python3
"""Does the documented 0.91-0.93 full-stack real-time factor reproduce?

known-limitations.md says the full stack holds 0.91 to 0.93 against the guard's
0.95 floor. Measured on the real bringup with MPPI optimizing, it held 0.9934,
and one delta in that run came out negative, so the noise floor was doing the
talking. This measures three conditions with repeats: idle, MPPI optimizing,
and MPPI plus the ground-truth poller that guarded trials carry.

That last one is the hypothesis. Both known-limitations.md and
construction_site_design.md record a "heavy probe" costing about 0.05 and say
to measure with the guard monitor instead, which is what the 0.9934 run did.

vx_max is dropped because MPPI's cost per iteration is set by batch_size x
time_steps at a fixed rate, not by speed, so a slow leg spans the window
without idle gaps. Not guard-clean by design: verify() aborts below 0.95,
which is the thing being measured. preflight() still runs.

The world matters and was the answer: harness_guard's own HealthMonitor notes
the Floor-2 world runs at a steady 0.91 on an idle host while Floor 1 runs at
0.98. Every earlier measurement here used ramp_world_sharp. Pass the world to
compare. The MPPI legs are sharp-specific flat ground, so other worlds measure
idle only.

Usage: rtf_premise.py [seconds_per_window] [repeats] [world]
"""
import math
import os
import signal
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'harness'))
import harness_guard as hg  # noqa: E402

import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.node import Node  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from nav2_msgs.action import FollowPath  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # noqa: E402

# Flat ground only. The ramp toe is past x=3.4 and putting a wheel on the
# slope would change the physics cost between conditions.
LEG_A, LEG_B = 1.0, 3.4
# Slow enough that one leg outlasts the measurement window.
SLOW_VX = 0.18
# validation_test_ekf_groundtruth.py polls no faster than every 0.7 s.
PROBE_PERIOD = 0.7


def sh(cmd, timeout=30):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout)


class GroundTruthProbe:
    """The poller guarded trials carry: one gz topic process per sample."""

    def __init__(self, world):
        self.world = world
        self._stop = threading.Event()
        self.samples = 0
        self._t = None

    def _loop(self):
        while not self._stop.is_set():
            try:
                subprocess.run(
                    ['gz', 'topic', '-e', '-t',
                     f'/world/{self.world}/dynamic_pose/info', '-n', '1'],
                    capture_output=True, text=True, timeout=2)
                self.samples += 1
            except Exception:
                pass
            self._stop.wait(PROBE_PERIOD)

    def start(self):
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()
        return self

    def stop(self):
        self._stop.set()
        if self._t:
            self._t.join(timeout=5)


class Driver(Node):
    def __init__(self):
        super().__init__('rtf_premise')
        self.client = ActionClient(self, FollowPath, '/follow_path')
        self.setp = self.create_client(SetParameters,
                                       '/controller_server/set_parameters')
        self._keep = []

    def set_vx(self, vx):
        if not self.setp.wait_for_service(timeout_sec=10.0):
            return False
        req = SetParameters.Request(parameters=[Parameter(
            name='FollowPath.vx_max',
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                 double_value=vx))])
        fut = self.setp.call_async(req)
        end = time.time() + 10
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.done()

    def send_leg(self, xa, xb, spacing=0.4):
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        d = 1.0 if xb > xa else -1.0
        yaw = 0.0 if d > 0 else math.pi
        x = xa
        while (d > 0 and x <= xb) or (d < 0 and x >= xb):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x
            ps.pose.orientation.z = math.sin(yaw / 2)
            ps.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(ps)
            x += spacing * d
        fut = self.client.send_goal_async(
            FollowPath.Goal(path=path, controller_id='FollowPath'))
        end = time.time() + 10
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        gh = fut.result()
        self._keep.append(fut)
        return gh if (gh is not None and gh.accepted) else None

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def cancel(self, gh):
        if gh is not None:
            self._keep.append(gh.cancel_goal_async())
            self.spin_for(1.0)


def resolve_world(timeout=120.0):
    """Wait for the stats topic and take the world name from it."""
    end = time.time() + timeout
    while time.time() < end:
        world = hg.detect_world()
        if world:
            try:
                hg._gz_stats(world)
                return world
            except Exception:
                pass
        time.sleep(2)
    raise SystemExit('no world stats topic. gz topic -l said:\n'
                     + sh('gz topic -l').stdout[:1500])


def window(driver, world, seconds, active, probe=None):
    """One RTF sample, with MPPI optimizing throughout when active."""
    gh = None
    if active:
        gh = driver.send_leg(LEG_A, LEG_B)
        if gh is None:
            return None, 'goal rejected'
        driver.spin_for(1.0)
    if probe:
        probe.start()
    s0, r0 = hg._gz_stats(world)
    driver.spin_for(seconds)
    s1, r1 = hg._gz_stats(world)
    if probe:
        probe.stop()
    driver.cancel(gh)
    # Return to the start of the leg so the next repeat has room to run.
    if active:
        back = driver.send_leg(LEG_B, LEG_A)
        driver.spin_for(min(seconds, 14.0))
        driver.cancel(back)
    return ((s1 - s0) / (r1 - r0) if r1 > r0 else None), None


def report(label, vals):
    good = [v for v in vals if v is not None]
    if not good:
        print(f'  {label:<22} no samples')
        return None
    mean = sum(good) / len(good)
    print(f'  {label:<22} {mean:.4f}   '
          f'[{min(good):.4f} .. {max(good):.4f}]  n={len(good)}  '
          + ' '.join(f'{v:.4f}' for v in good))
    return mean


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
    reps = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    world_arg = sys.argv[3] if len(sys.argv) > 3 else 'sharp'
    hg.preflight()

    launch = subprocess.Popen(
        ['ros2', 'launch', 'ramp_autonomy_bringup',
         'ramp_autonomy_bringup.launch.py', 'headless:=true',
         f'world:={world_arg}'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid)

    rclpy.init()
    driver = Driver()
    results = {}
    try:
        world = resolve_world()
        print(f'  world: {world} (launched as {world_arg}), '
              f'{reps} x {secs:g}s per condition\n')
        if not driver.client.wait_for_server(timeout_sec=120.0):
            raise SystemExit('/follow_path never came up')
        driver.spin_for(5.0)

        # LEG_A/LEG_B are flat ground on the sharp world only.
        conditions = [('idle', False, False)]
        if world_arg == 'sharp':
            if not driver.set_vx(SLOW_VX):
                print('  !! could not set vx_max, legs may end inside the window')
            conditions += [('MPPI active', True, False),
                           ('MPPI + probe', True, True)]
        else:
            print('  idle only: the MPPI legs are sharp-world coordinates\n')

        probe_samples = 0
        for label, active, use_probe in conditions:
            vals = []
            for _ in range(reps):
                probe = GroundTruthProbe(world) if use_probe else None
                v, err = window(driver, world, secs, active, probe)
                if err:
                    print(f'  !! {label}: {err}')
                if probe:
                    probe_samples += probe.samples
                vals.append(v)
            results[label] = report(label, vals)
        if probe_samples:
            print(f'\n  probe took {probe_samples} ground-truth samples '
                  f'over {reps} windows')
    finally:
        driver.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(os.getpgid(launch.pid), signal.SIGINT)
            launch.wait(timeout=25)
        except Exception:
            try:
                os.killpg(os.getpgid(launch.pid), signal.SIGKILL)
            except Exception:
                pass

    i, a, p = (results.get(k) for k in ('idle', 'MPPI active', 'MPPI + probe'))
    print()
    if i and a:
        print(f'  MPPI optimizing costs   {i - a:+.4f}')
    if a and p:
        print(f'  the probe costs         {a - p:+.4f}')
    if p:
        print(f'  instrumented stack      {p:.4f} against a floor of {hg.MIN_RTF}'
              f' -> {"clears" if p >= hg.MIN_RTF else "does not clear"}')
    if a:
        print(f'  uninstrumented stack    {a:.4f} against a floor of {hg.MIN_RTF}'
              f' -> {"clears" if a >= hg.MIN_RTF else "does not clear"}')


if __name__ == '__main__':
    main()
