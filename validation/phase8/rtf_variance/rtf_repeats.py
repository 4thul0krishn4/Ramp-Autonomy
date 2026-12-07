#!/usr/bin/env python3
"""Measure the real-time factor many times over, with the host state beside it.

For issue #36. Three runs said construction_site varies by 0.0376 with nothing
changed, which straddles harness_guard's hard 0.95 gate. Three runs cannot say
what the distribution is, and they carried no record of what the host was doing
at the time, so there was nothing to test a cause against.

Each run is a fresh launch: clean the host, bring the stack up, let it settle,
sample, tear it down. Host state is read at every window, since the obvious
suspects - thermal throttling and frequency scaling - change within a run as
easily as between runs.

Usage: rtf_repeats.py <world> <runs> <out.csv>
"""
import csv
import os
import statistics
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'harness'))
import harness_guard as hg  # noqa: E402

READY = 'Managed nodes are active'
READY_TIMEOUT_S = 180
# The first seconds after bringup are not steady state: the costmap is filling
# and MPPI has not settled.
SETTLE_S = 10.0
WINDOWS = 3
WINDOW_S = 5.0
PKG_TEMP = '/sys/class/thermal/thermal_zone10/temp'   # x86_pkg_temp
AC_ONLINE = '/sys/class/power_supply/ACAD/online'


def read_first(path, cast=float, default=None):
    """One value out of a sysfs file, or default if it is not readable."""
    try:
        with open(path) as handle:
            return cast(handle.read().strip())
    except (OSError, ValueError):
        return default


def cpu_mhz():
    """Mean reported clock across cores, which is what frequency scaling moves."""
    total, count = 0.0, 0
    try:
        for line in open('/proc/cpuinfo'):
            if line.startswith('cpu MHz'):
                total += float(line.split(':')[1])
                count += 1
    except OSError:
        return None
    return total / count if count else None


def host_state():
    """Temperature, load, clock and power state, read at this instant."""
    temp = read_first(PKG_TEMP)
    return {
        'temp_c': round(temp / 1000.0, 1) if temp is not None else None,
        'load1': round(os.getloadavg()[0], 2),
        'cpu_mhz': round(cpu_mhz() or 0),
        'ac': read_first(AC_ONLINE, int),
    }


def launch(world, run):
    """Start the stack headless; returns the process and its log path."""
    log_path = f'/tmp/rtf_repeats_{world}_{run}.log'
    log = open(log_path, 'w')
    proc = subprocess.Popen(
        ['ros2', 'launch', 'ramp_autonomy_bringup',
         'ramp_autonomy_bringup.launch.py', f'world:={world}',
         'headless:=true'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    return proc, log_path


def wait_ready(path, timeout=READY_TIMEOUT_S):
    """Block until the lifecycle manager reports the managed nodes up."""
    end = time.time() + timeout
    while time.time() < end:
        try:
            if READY in open(path, errors='replace').read():
                return True
        except FileNotFoundError:
            pass
        time.sleep(2)
    return False


def one_run(world, run, writer, handle):
    """One clean launch-sample-teardown cycle; returns its RTF samples."""
    hg.cleanup(fail_exit=False)
    proc, log_path = launch(world, run)
    try:
        if not wait_ready(log_path):
            print(f'run {run}: never reported ready, see {log_path}')
            return []
        time.sleep(SETTLE_S)
        # Record the world actually measured, not the one asked for. They can
        # differ, and detect_world returns None rather than guessing when a
        # second simulator is up (#39).
        detected = hg.detect_world()
        if detected is None:
            print(f'run {run}: no single world publishing stats, skipping')
            return []
        if detected != world:
            print(f'run {run}: asked for {world}, measuring {detected}')
        samples = []
        for window in range(WINDOWS):
            before = host_state()
            rtf = hg.measure_rtf(detected, window=WINDOW_S)
            if rtf is None:
                continue
            row = {'run': run, 'world': detected, 'window': window,
                   'rtf': round(rtf, 4), 't_wall': round(time.time()), **before}
            writer.writerow(row)
            handle.flush()
            samples.append(rtf)
        return samples
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            proc.kill()
        # Terminating `ros2 launch` does not reap the gz-sim server it spawned,
        # and a survivor competes with the next run for the same CPU.
        hg.cleanup(fail_exit=False)


def main():
    """Repeat the measurement and summarise the distribution."""
    if len(sys.argv) != 4:
        raise SystemExit('usage: rtf_repeats.py <world> <runs> <out.csv>')
    world, runs, out_path = sys.argv[1], int(sys.argv[2]), sys.argv[3]

    fields = ['run', 'world', 'window', 'rtf', 'temp_c', 'load1', 'cpu_mhz',
              'ac', 't_wall']
    with open(out_path, 'w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        per_run = []
        for run in range(1, runs + 1):
            samples = one_run(world, run, writer, handle)
            if not samples:
                print(f'run {run:2d}: no samples')
                continue
            mean = sum(samples) / len(samples)
            per_run.append(mean)
            print(f'run {run:2d}: {mean:.4f}  '
                  f'({min(samples):.4f}-{max(samples):.4f})  '
                  f'{"clears" if mean >= hg.MIN_RTF else "MISSES"} {hg.MIN_RTF}')

    if per_run:
        median = statistics.median(per_run)
        print(f'\n{world}: {len(per_run)} runs, median {median:.4f}, '
              f'range {min(per_run):.4f}-{max(per_run):.4f}, '
              f'spread {max(per_run) - min(per_run):.4f}')
        print(f'runs below {hg.MIN_RTF}: '
              f'{sum(1 for m in per_run if m < hg.MIN_RTF)} of {len(per_run)}')
    print(f'wrote {out_path}')


if __name__ == '__main__':
    main()
