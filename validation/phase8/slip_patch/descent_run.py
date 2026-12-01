#!/usr/bin/env python3
"""One descent across the slip patch, recorded.

For issue #28. The robot starts on the exit platform at the top, turns to face
downhill on flat ground, then follows a path down the ramp and out onto the
approach slab. It crosses the reduced-friction patch under way, which is the
point: the published ax_max result was taken on a run where slip never reached
SLIP_BRAKE_THRESHOLD, so the brake's intervention branch has never executed in
a published test.

Descent only, with no ascent first. The robot therefore never has to climb the
patch, so the patch mu is free of the climbing floor that #3 brackets.

Run it twice, once with descent_brake_node alive and once without, and compare.
run_pair.sh does that.

Usage: descent_run.py <label> <out_prefix> [gz_world_name]
"""
import json
import math
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'harness'))
import harness_guard as hg  # noqa: E402

import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.node import Node  # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from nav_msgs.msg import Path, Odometry  # noqa: E402
from nav2_msgs.action import FollowPath  # noqa: E402
from std_msgs.msg import String, Float32, Bool  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402

# Odom frame, whose origin is wherever the robot spawned, NOT world
# coordinates. The robot spawns on the exit platform at world x=9.0, the crest
# is at world x~7.5 and the foot at x~4.0, so descending to world x=2.0 is
# odom x=-7.0. Downhill is -x in both.
DESCENT_M = 7.0
MIN_TRAVEL_M = 1.0
PATH_SPACING = 0.4
TURN_TOL_DEG = 5.0


def gz_pose(world, model='ramp_robot'):
    try:
        out = subprocess.run(
            ['gz', 'topic', '-e', '-t', f'/world/{world}/dynamic_pose/info',
             '-n', '1'], capture_output=True, text=True, timeout=3).stdout
        i = out.find(f'name: "{model}"')
        if i < 0:
            return None
        blk = out[i:i + 400]
        j = blk.find('position {')
        pos = blk[j:j + 160]

        def f(key):
            k = pos.find(key + ':')
            if k < 0:
                return None
            return float(pos[k + len(key) + 1:pos.find('\n', k)].strip())
        return f('x'), f('y'), f('z')
    except Exception:
        return None


class Descent(Node):
    def __init__(self, world):
        super().__init__('slip_patch_descent')
        self.world = world
        self.state = 'UNKNOWN'
        self.slip = 0.0
        self.slip_since_sample = 0.0
        self.max_slip = 0.0
        self.stalled = False
        self.pitch = 0.0
        self.x = self.y = 0.0
        self.yaw = 0.0
        self.halts = 0
        self.stall_latches = 0
        self.rows = []
        self.max_pitch = 0.0
        self.t0 = time.time()
        self.create_subscription(String, '/ramp_state', self._on_state, 10)
        self.create_subscription(Float32, '/wheel_slip', self._on_slip, 20)
        self.create_subscription(Bool, '/motion_stalled', self._on_stall, 10)
        self.create_subscription(Imu, '/imu', self._on_imu, 20)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 20)
        self.cmd = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.client = ActionClient(self, FollowPath, '/follow_path')
        self._keep = []
        self.last_gz = None
        self._last_poll = -99.0

    def _on_state(self, m):
        if m.data == 'HALT' and self.state != 'HALT':
            self.halts += 1
        self.state = m.data

    def _on_slip(self, m):
        self.slip = float(m.data)
        self.slip_since_sample = max(self.slip_since_sample, self.slip)
        # Peak slip during DESCENT is the number the brake is judged on;
        # a peak while still on the flat says nothing about the ramp.
        self.max_slip = max(self.max_slip, self.slip)

    def _on_stall(self, m):
        if m.data and not self.stalled:
            self.stall_latches += 1
        self.stalled = bool(m.data)

    def _on_imu(self, m):
        q = m.orientation
        self.pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        self.max_pitch = max(getattr(self, 'max_pitch', 0.0), abs(self.pitch))

    def _on_odom(self, m):
        self.x = m.pose.pose.position.x
        self.y = m.pose.pose.position.y
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def sample(self, tag=''):
        t = time.time() - self.t0
        if t - self._last_poll > 1.0 or tag:
            p = gz_pose(self.world)
            self._last_poll = t
            if p:
                self.last_gz = p
        g = self.last_gz or (None, None, None)
        self.rows.append(dict(
            t=round(t, 2), tag=tag, state=self.state,
            pitch=round(math.degrees(self.pitch), 2),
            slip=round(self.slip, 4),
            slip_peak=round(self.slip_since_sample, 4),
            stalled=int(self.stalled),
            odom_x=round(self.x, 3), odom_y=round(self.y, 3),
            gz_x=None if g[0] is None else round(g[0], 3),
            gz_y=None if g[1] is None else round(g[1], 3),
            gz_z=None if g[2] is None else round(g[2], 3)))
        self.slip_since_sample = 0.0

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def stop(self):
        for _ in range(10):
            self.cmd.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.03)

    def turn_to(self, target, timeout=45.0):
        """Closed-loop turn on flat ground, as the project turns elsewhere."""
        end = time.time() + timeout
        while time.time() < end:
            err = math.atan2(math.sin(target - self.yaw),
                             math.cos(target - self.yaw))
            if abs(err) < math.radians(TURN_TOL_DEG):
                break
            t = Twist()
            t.angular.z = math.copysign(min(0.5, max(0.15, 0.9 * abs(err))), err)
            self.cmd.publish(t)
            rclpy.spin_once(self, timeout_sec=0.03)
            self.sample()
        self.stop()
        return abs(math.atan2(math.sin(target - self.yaw),
                              math.cos(target - self.yaw)))

    def descend(self, timeout=180.0):
        path = Path()
        path.header.frame_id = 'odom'
        path.header.stamp = self.get_clock().now().to_msg()
        start_x = self.x
        target_x = start_x - DESCENT_M
        x = start_x
        while x >= target_x:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x
            ps.pose.orientation.z = 1.0   # yaw = pi
            ps.pose.orientation.w = 0.0
            path.poses.append(ps)
            x -= PATH_SPACING
        fut = self.client.send_goal_async(
            FollowPath.Goal(path=path, controller_id='FollowPath'))
        end = time.time() + 15
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return 'goal rejected', None
        self._keep.append(fut)
        rfut = gh.get_result_async()
        self._keep.append(rfut)
        t_start = time.time()
        self.sample('descent_start')
        why, deadline = 'timeout', t_start + timeout
        last_sample = 0.0
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - last_sample > 0.4:
                last_sample = time.time()
                self.sample()
            # Both conditions: the first run of this script terminated
            # instantly because the path was built in world coordinates while
            # odom starts at zero, so "reached" was true before moving.
            travelled = abs(self.x - start_x)
            if self.x <= target_x + 0.4 and travelled >= MIN_TRAVEL_M:
                why = 'reached'
                break
            if rfut.done():
                why = 'result'
                break
        elapsed = time.time() - t_start
        self.sample('descent_end')
        self._keep.append(gh.cancel_goal_async())
        self.spin(1.0)
        self.stop()
        return why, elapsed


def main():
    label = sys.argv[1] if len(sys.argv) > 1 else 'run'
    prefix = sys.argv[2] if len(sys.argv) > 2 else f'/tmp/{label}'
    world = sys.argv[3] if len(sys.argv) > 3 else 'ramp_world_sharp'

    guard = hg.verify(world)
    mon = hg.HealthMonitor(world, period=20.0,
                           out_path=f'{prefix}_health.json').start()

    rclpy.init()
    node = Descent(world)
    brake_alive = 'descent_brake_node' in ' '.join(
        c for _, _, c in hg.list_procs())
    # Bound up front so a failure part way through still writes a summary
    # saying how far it got, instead of a NameError in the finally block.
    why, elapsed, turn_err, turn_peak, start_x = 'not started', None, 0.0, 0.0, 0.0
    try:
        node.client.wait_for_server(timeout_sec=30.0)
        node.spin(3.0)
        node.sample('start')
        turn_err = node.turn_to(math.pi)
        node.spin(1.5)
        node.sample('turned')
        # Peak slip from the turn itself is not what the brake is judged on.
        turn_peak, node.max_slip = node.max_slip, 0.0
        start_x = node.x
        why, elapsed = node.descend()
    finally:
        try:
            node.stop()
        except Exception:
            pass
        health = mon.stop()
        summary = dict(
            label=label, brake_enabled=brake_alive, why=why,
            traverse_s=None if elapsed is None else round(elapsed, 2),
            max_slip_descent=round(node.max_slip, 4),
            max_slip_turn=round(turn_peak, 4),
            max_pitch_deg=round(math.degrees(node.max_pitch), 2),
            travelled_m=round(abs(node.x - start_x), 3),
            halts=node.halts, stall_latches=node.stall_latches,
            turn_err_deg=round(math.degrees(turn_err), 2),
            final_odom_x=round(node.x, 3),
            max_abs_odom_y=round(max((abs(r['odom_y']) for r in node.rows),
                                     default=0.0), 3),
            max_abs_gz_y=round(max((abs(r['gz_y']) for r in node.rows
                                    if r['gz_y'] is not None), default=0.0), 3),
            guard=guard, health=health)
        json.dump(summary, open(f'{prefix}.json', 'w'), indent=2)
        import csv
        with open(f'{prefix}.csv', 'w', newline='') as f:
            cols = ['t', 'tag', 'state', 'pitch', 'slip', 'slip_peak',
                    'stalled', 'odom_x', 'odom_y', 'gz_x', 'gz_y', 'gz_z']
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            for r in node.rows:
                w.writerow(r)
        node.destroy_node()
        rclpy.shutdown()

    print(f'\n=== {label} ===')
    for k in ('brake_enabled', 'why', 'traverse_s', 'travelled_m',
              'max_pitch_deg', 'max_slip_descent', 'max_slip_turn', 'halts',
              'stall_latches', 'max_abs_gz_y', 'final_odom_x'):
        print(f'  {k:<20} {summary[k]}')
    print(f'  health               {health}')


if __name__ == '__main__':
    main()
