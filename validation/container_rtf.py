#!/usr/bin/env python3
"""Measure the real-time factor inside the container and say how it compares.

For issue #14, which asks for this to be measured and reported honestly rather
than assumed. A container that quietly makes reproduction harder would be
worse than no container, and the harness gate in harness_guard.py is a hard
0.95, so the question is not academic.

Launches the stack headless, waits for the lifecycle manager to bring the
managed nodes up, then samples sim time against real time over several
windows. Reports against the native figures recorded in
docs/known-limitations.md, measured on a 12-core laptop with an RTX 3050.

Usage: container_rtf.py [world] [windows]
"""
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                'phase8', 'harness'))
import harness_guard as hg  # noqa: E402

# From docs/known-limitations.md. Native, same stack, mains power, real
# bringup. These are what a container number has to be read against.
NATIVE = {'sharp': 0.9950, 'construction_site': 0.9428}
MIN_RTF = hg.MIN_RTF
READY = 'Managed nodes are active'
READY_TIMEOUT_S = 180


def launch(world):
    log = open(f'/tmp/container_rtf_{world}.log', 'w')
    proc = subprocess.Popen(
        ['ros2', 'launch', 'ramp_autonomy_bringup',
         'ramp_autonomy_bringup.launch.py', f'world:={world}', 'headless:=true'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    return proc, log.name


def wait_ready(path, timeout=READY_TIMEOUT_S):
    end = time.time() + timeout
    while time.time() < end:
        try:
            if READY in open(path, errors='replace').read():
                return True
        except FileNotFoundError:
            pass
        time.sleep(2)
    return False


def main():
    world = sys.argv[1] if len(sys.argv) > 1 else 'sharp'
    windows = int(sys.argv[2]) if len(sys.argv) > 2 else 3

    proc, log_path = launch(world)
    try:
        if not wait_ready(log_path):
            print(f'stack never reported "{READY}" within {READY_TIMEOUT_S}s')
            print(f'see {log_path}')
            return 1
        # The first seconds after bringup are not steady state: the costmap is
        # filling and MPPI has not settled. Measuring there flatters nothing
        # but it is not what a run would see either.
        time.sleep(10)

        detected = hg.detect_world()
        samples = []
        for _ in range(windows):
            rtf = hg.measure_rtf(detected, window=5.0)
            if rtf is not None:
                samples.append(rtf)

        if not samples:
            print('no RTF samples; is gz-sim publishing /world/<name>/stats?')
            return 1

        where = 'container' if os.path.exists('/.dockerenv') else 'native  '
        lo, hi = min(samples), max(samples)
        mean = sum(samples) / len(samples)
        native = NATIVE.get(world)

        print(f'world            {world}')
        print(f'windows          {len(samples)} x 5 s')
        print(f'RTF {where}    {mean:.4f}  ({lo:.4f} to {hi:.4f})')
        if native is not None:
            print(f'RTF recorded     {native:.4f}  '
                  f'(docs/known-limitations.md)')
            print(f'difference       {mean - native:+.4f}')
        print(f'harness floor    {MIN_RTF:.2f}  '
              f'-> {"clears" if mean >= MIN_RTF else "MISSES"}')
        if mean < MIN_RTF:
            print()
            print('Below the floor. Guarded trials abort here, so validation '
                  'runs will not produce results.')
        return 0
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            proc.kill()
        # hg.cleanup() rather than a pkill: terminating `ros2 launch` does not
        # reap the gz-sim server it spawned, and a survivor competes with the
        # next run for the same CPU. An earlier version of this script used
        # `pkill -f "gz sim"` and left one behind, which then starved the
        # following measurement until it never came up at all.
        hg.cleanup(fail_exit=False)


if __name__ == '__main__':
    sys.exit(main())
