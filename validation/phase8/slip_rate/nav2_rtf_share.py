#!/usr/bin/env python3
"""Is the rest of the real-time factor deficit Nav2?

attribute_rtf.py ladders this project's own nodes to 0.9748, and
known-limitations.md then assigns the remaining 0.045 to "controller_server and
the rest of it", unmeasured. Six nodes in the real bringup were never on that
ladder, and only three of them are Nav2.

So this runs the real bringup rather than a reconstruction, measures with MPPI
optimizing, then kills groups of nodes in place and measures again. An idle
controller_server costs almost nothing, so the headline is taken under an
active goal.

Superseded as the headline by rtf_premise.py, which found the premise itself
does not reproduce. Kept for the per-group deltas.

Usage: nav2_rtf_share.py [seconds_per_condition]
"""
import math
import os
import re
import signal
import subprocess
import sys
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

ACTUATION = '/model/ramp_robot/cmd_vel'

# Flat ground only. The ramp toe is past x=3.4, and putting a wheel on the
# slope would change the physics cost between conditions.
LEG_A, LEG_B = 1.0, 3.4

# Killed in groups, each group a question someone might ask separately.
GROUPS = [
    ('nav2', ['controller_server', 'velocity_smoother', 'lifecycle_manager',
              'nav2_param_switcher_node']),
    ('robot_state_publisher', ['robot_state_publisher']),
    ('ekf', ['ekf_node']),
]


def sh(cmd, timeout=30):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout)


def pids_for(name):
    """PIDs whose command line names this node, never this script's own."""
    out = sh(f'pgrep -af -- {re.escape(name)}').stdout
    mine = {os.getpid(), os.getppid()}
    found = []
    for line in out.splitlines():
        pid, _, cmd = line.partition(' ')
        if not pid.isdigit() or int(pid) in mine:
            continue
        # The launch parent names the launch file, not the nodes it starts.
        if 'ros2 launch' in cmd or os.path.basename(__file__) in cmd:
            continue
        found.append(int(pid))
    return found


def kill_group(names):
    killed = []
    for n in names:
        for pid in pids_for(n):
            try:
                os.kill(pid, signal.SIGTERM)
                killed.append((n, pid))
            except ProcessLookupError:
                pass
    return killed


class Driver(Node):
    """Sends straight FollowPath legs on flat ground so MPPI stays busy."""

    def __init__(self):
        super().__init__('nav2_rtf_share')
        self.client = ActionClient(self, FollowPath, '/follow_path')
        self._keep = []

    def leg(self, xa, xb, spacing=0.4):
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
        goal = FollowPath.Goal(path=path, controller_id='FollowPath')
        fut = self.client.send_goal_async(goal)
        end = time.time() + 10
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return None
        self._keep.append(fut)
        return gh

    def run_legs_for(self, seconds):
        """Keep legs going back to back for the whole window."""
        end = time.time() + seconds
        a, b = LEG_A, LEG_B
        legs = 0
        while time.time() < end:
            gh = self.leg(a, b)
            if gh is None:
                break
            legs += 1
            rfut = gh.get_result_async()
            self._keep.append(rfut)
            while time.time() < end and not rfut.done():
                rclpy.spin_once(self, timeout_sec=0.05)
            if not rfut.done():
                self._keep.append(gh.cancel_goal_async())
                for _ in range(10):
                    rclpy.spin_once(self, timeout_sec=0.05)
            a, b = b, a
        return legs


_leg = [1]


def drive_gz(speed=0.35):
    """Direct drive for the conditions with no controller left to drive."""
    _leg[0] *= -1
    sh(f"gz topic -t {ACTUATION} -m gz.msgs.Twist "
       f"-p 'linear: {{x: {speed * _leg[0]}}}'", timeout=10)


def resolve_world(timeout=60.0):
    """Wait for the stats topic and take the world name from it.

    Launch brings gz up on its own schedule, and a stats read that lands too
    early returns nothing, which is what a hardcoded name hides.
    """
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


def wait_for_action(driver, timeout=90.0):
    end = time.time() + timeout
    while time.time() < end:
        if driver.client.wait_for_server(timeout_sec=2.0):
            return True
        rclpy.spin_once(driver, timeout_sec=0.1)
    return False


def main():
    window = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
    hg.preflight()

    launch = subprocess.Popen(
        ['ros2', 'launch', 'ramp_autonomy_bringup',
         'ramp_autonomy_bringup.launch.py', 'headless:=true'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid)

    rows = []
    rclpy.init()
    driver = Driver()
    try:
        world = resolve_world(120.0)
        print(f'  world: {world}')
        if not wait_for_action(driver, 120.0):
            raise SystemExit('/follow_path never came up - stack did not reach active')
        for _ in range(60):
            rclpy.spin_once(driver, timeout_sec=0.05)

        # Headline: everything up, MPPI optimizing throughout.
        s0, r0 = hg._gz_stats(world)
        legs = driver.run_legs_for(window)
        s1, r1 = hg._gz_stats(world)
        rows.append(('full stack, MPPI active', (s1 - s0) / (r1 - r0)))
        print(f'  {rows[-1][0]:<32} {rows[-1][1]:.4f}   ({legs} legs)')

        for label, names in GROUPS:
            killed = kill_group(names)
            if not killed:
                print(f'  -- nothing matched for {label}, skipping')
                continue
            time.sleep(6)
            drive_gz()
            v = hg.measure_rtf(world, window=window)
            rows.append((f'minus {label}', v))
            print(f'  {rows[-1][0]:<32} {v if v else float("nan"):.4f}   '
                  f'(killed {len(killed)})')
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

    print(f'\n  {"condition":<32} {"RTF":>7} {"delta":>8}')
    prev = None
    for name, v in rows:
        d = '' if prev is None or v is None else f'{v - prev:+8.4f}'
        print(f'  {name:<32} {v if v else float("nan"):7.4f} {d:>8}')
        if v is not None:
            prev = v
    vals = [v for _, v in rows if v is not None]
    if len(vals) > 1:
        print(f'\n  full stack {vals[0]:.4f}, floor is {hg.MIN_RTF}')
        print(f'  removing Nav2 recovers {vals[1] - vals[0]:+.4f}')


if __name__ == '__main__':
    main()
