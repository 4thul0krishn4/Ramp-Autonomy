#!/usr/bin/env python3
"""Weigh debouncing the halt_mode push against what leaving a HALT costs.

For issue #9. profile_churn.py counts the optimizer resets HALT churn spends;
this asks whether suppressing the short ones is safe to do.

Two numbers per hold band. How many of those HALTs a debounce of that length
would stop pushing a profile for, and how often a fresh slip HALT follows the
exit - because velocity_smoother runs OPEN_LOOP, so the halt_mode push is
also what winds it down to zero while the robot stops. Withhold the push and
HALT exit hands back the pre-HALT command in one tick.

Pass the launch logs to treat as one arm; the README says which runs make up
the post-fix set and why mixing arms is misleading.

Usage: halt_exit_risk.py <run_launch.log> [run_launch.log ...]
"""
import sys

import profile_churn as pc

# Hold bands, in seconds. 0.3 s is the shortest debounce worth considering:
# /ramp_state publishes at 10 Hz, so anything below it is within a tick or
# two of the HALT itself.
BANDS = ((0.0, 0.3), (0.3, 1.0), (1.0, 5.0), (5.0, float('inf')))
# Debounce lengths to sweep.
DEBOUNCES = (0.3, 0.5, 1.0, 2.0, 3.0)
# A fresh slip HALT this soon after an exit is counted as following it. The
# small negative start absorbs log-ordering jitter around the exit itself.
RELAPSE_WINDOW_S = (-0.05, 3.0)


def holds(log_paths):
    """Every HALT with a measurable hold, as (held, seconds to next slip)."""
    out = []
    for path in log_paths:
        pushes, triggers = pc.parse(path)
        if not pushes:
            continue
        slips = sorted(t[0] for t in triggers if t[1] == 'slip')
        for entry, held in pc.halt_bands(pushes):
            left = entry + held
            after = [t - left for t in slips if t - left > RELAPSE_WINDOW_S[0]]
            out.append((held, after[0] if after else None))
    return out


def pushes(log_paths):
    """Total confirmed profile pushes and how many are HALT churn."""
    total = churn = 0
    for path in log_paths:
        pushed, _ = pc.parse(path)
        total += len(pushed)
        churn += sum(1 for _, profile in pushed if profile in pc.CHURN)
    return total, churn


def report(log_paths):
    """Print the push split, the per-band relapse rate and the sweep."""
    total, churn = pushes(log_paths)
    if not total:
        print('no confirmed profile pushes in these logs')
        return
    bands = holds(log_paths)
    print(f'logs {len(log_paths)}   pushes {total}   '
          f'HALT churn {churn} ({100.0 * churn / total:.0f}%)   '
          f'ramp-state {total - churn}')
    print(f'HALTs with a measurable hold {len(bands)}')

    print('\nDoes a fresh slip HALT follow the exit?')
    print(f'{"hold":>11}  {"n":>4}  {"<= 1 s":>11}  {"<= 3 s":>11}')
    for low, high in BANDS:
        rows = [b for b in bands if low <= b[0] < high]
        if not rows:
            continue
        name = f'< {high:g} s' if low == 0 else (
            f'>= {low:g} s' if high == float('inf') else f'{low:g} - {high:g} s')
        near = sum(1 for _, gap in rows if gap is not None and gap <= 1.0)
        far = sum(1 for _, gap in rows if gap is not None and gap <= 3.0)
        print(f'{name:>11}  {len(rows):4d}  '
              f'{near:4d} ({100.0 * near / len(rows):3.0f}%)  '
              f'{far:4d} ({100.0 * far / len(rows):3.0f}%)')

    long_halts = sum(1 for held, _ in bands if held >= pc.LONG_HALT_S)
    print('\nWhat a debounce would suppress '
          '(each HALT costs two pushes, halt_mode and the restore):')
    print(f'{"debounce":>9}  {"suppressed":>13}  {"pushes":>19}  '
          f'{"long HALTs kept":>15}')
    for window in DEBOUNCES:
        hit = sum(1 for held, _ in bands if held < window)
        removed = 2 * hit
        print(f'{window:7.1f} s  {hit:4d} of {len(bands):4d}  '
              f'{removed:5d} of {total} ({100.0 * removed / total:2.0f}%)  '
              f'{long_halts:9d} of {long_halts}')


def main():
    """Report on every launch log named on the command line."""
    if len(sys.argv) < 2:
        raise SystemExit('usage: halt_exit_risk.py <run_launch.log> ...')
    report(sys.argv[1:])


if __name__ == '__main__':
    main()
