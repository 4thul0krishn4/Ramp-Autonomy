#!/usr/bin/env python3
"""Count the MPPI optimizer resets a run spends on HALT churn.

For issue #9, continuing section 5 of this directory's README: the slip-driven
loop was fixed, the stall-driven one was left open.

Nav2's MPPI controller resets its optimizer on any parameter-set event, so
every profile push nav2_param_switcher_node makes costs one reset. The node
exists to push a profile when the robot changes ramp state. This counts how
many of its pushes are that, and how many are HALT entering and leaving.

Reads the launch log rather than the run CSV because the CSV samples at about
1 Hz, far too coarse to see a HALT that lasts 0.1 s.

Usage: profile_churn.py <run_launch.log> [run_launch.log ...]
"""
import re
import sys
from collections import Counter

PUSH_RE = re.compile(
    r'\[(\d+\.\d+)\].*nav2_param_switcher\]: '
    r'confirmed MPPI profile "(\w+)" applied')
TRIGGER_RE = re.compile(
    r'\[(\d+\.\d+)\].*ramp_state_machine\]:\s*(.*?)\s*->\s*HALT')
SLIP_RE = re.compile(r'slip ([\d.]+)')

# The two profiles HALT moves between. Everything else is the switcher doing
# the job it was written for.
CHURN = {'halt_mode', 'flat_mode'}
# A HALT held at least this long is the motion-stall detector's clear window
# (10 s), not a transient.
LONG_HALT_S = 5.0
# Consecutive pushes closer together than this are one flap, not two
# independent decisions. /ramp_state publishes at 10 Hz.
FLAP_GAP_S = 0.5


def parse(log_path):
    """Profile pushes and HALT triggers, in the order the log records them."""
    pushes, triggers = [], []
    for line in open(log_path, errors='replace'):
        m = PUSH_RE.search(line)
        if m:
            pushes.append((float(m.group(1)), m.group(2)))
            continue
        m = TRIGGER_RE.search(line)
        if m:
            text = m.group(2).lower()
            kind = ('slip' if 'slip' in text else
                    'stall' if 'stall' in text else 'margin')
            value = SLIP_RE.search(m.group(2))
            triggers.append((float(m.group(1)), kind,
                             float(value.group(1)) if value else None))
    return pushes, triggers


def halt_bands(pushes):
    """Each halt_mode push and how long it held, as (entry, held)."""
    bands = []
    for i, (when, profile) in enumerate(pushes):
        if profile != 'halt_mode':
            continue
        later = [p for p in pushes[i + 1:] if p[1] != 'halt_mode']
        if later:
            bands.append((when, later[0][0] - when))
    return bands


def report(log_path):
    """Print one run's push breakdown, HALT relapses and flap bursts."""
    pushes, triggers = parse(log_path)
    if not pushes:
        print(f'{log_path}: no confirmed profile pushes in this log')
        return
    t0 = pushes[0][0]
    counts = Counter(p for _, p in pushes)
    churn = sum(n for p, n in counts.items() if p in CHURN)

    print(f'=== {log_path} ===')
    print(f'run length          {pushes[-1][0] - t0:.0f} s')
    print(f'profile pushes      {len(pushes)}  '
          + '  '.join(f'{p}={n}' for p, n in sorted(counts.items())))
    print(f'HALT churn          {churn} of {len(pushes)} pushes '
          f'({100.0 * churn / len(pushes):.0f}%)')
    print(f'ramp-state changes  {len(pushes) - churn}')

    bands = halt_bands(pushes)
    long_halts = [b for b in bands if b[1] >= LONG_HALT_S]
    print(f'\nHALT entries        {len(bands)}  '
          f'({len(long_halts)} held >= {LONG_HALT_S:.0f} s, '
          f'{len(bands) - len(long_halts)} shorter)')

    # Does leaving a long HALT put the robot straight back into one?
    print(f'\nWhat follows each HALT held >= {LONG_HALT_S:.0f} s:')
    relapses = 0
    for entry, held in long_halts:
        left = entry + held
        after = [t for t in triggers if t[0] > left - 0.6 and t[1] == 'slip']
        if not after:
            print(f'  t+{entry - t0:7.2f}  held {held:5.2f} s  -> nothing')
            continue
        relapses += 1
        when, _, value = after[0]
        print(f'  t+{entry - t0:7.2f}  held {held:5.2f} s  -> slip HALT '
              f'{when - left:+.3f} s from the exit'
              + (f', metric {value:.2f}' if value is not None else ''))
    if long_halts:
        print(f'  {relapses} of {len(long_halts)} relapse into a slip HALT')

    # A flap is several pushes inside the time one HALT decision takes.
    bursts, current = [], [pushes[0]]
    for before, after in zip(pushes, pushes[1:]):
        if after[0] - before[0] < FLAP_GAP_S:
            current.append(after)
        else:
            if len(current) > 2:
                bursts.append(current)
            current = [after]
    if len(current) > 2:
        bursts.append(current)
    print(f'\nFlap bursts         {len(bursts)} '
          f'(3+ pushes under {FLAP_GAP_S} s apart)')
    for burst in bursts:
        print(f'  t+{burst[0][0] - t0:7.2f}  {len(burst):2d} pushes in '
              f'{burst[-1][0] - burst[0][0]:4.2f} s  '
              + '/'.join(p[0] for _, p in burst))


def main():
    """Report on every launch log named on the command line."""
    if len(sys.argv) < 2:
        raise SystemExit('usage: profile_churn.py <run_launch.log> ...')
    for i, path in enumerate(sys.argv[1:]):
        if i:
            print()
        report(path)


if __name__ == '__main__':
    main()
