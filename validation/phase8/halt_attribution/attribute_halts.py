#!/usr/bin/env python3
"""Attribute each HALT in a guarded run to the trigger that caused it.

For issue #32. The guarded-run CSV samples at roughly 0.5 s. The FSM logs
every HALT trigger as it fires, with the value that crossed. Lining the two up
says both which trigger explains each HALT band in the CSV and how much the
CSV misses.

The launch log is the ground truth here because it is written by the node that
made the decision. The CSV is the artefact under test.

Usage: attribute_halts.py <run_launch.log> <run.csv> [recorder.log]
"""
import csv
import re
import sys

# [state_machine_node-5] [WARN] [1790392064.343] [ramp_state_machine]: ... -> HALT
TRIGGER_RE = re.compile(
    r'\[(\d+\.\d+)\]\s*\[ramp_state_machine\]:\s*(.*?)\s*->\s*HALT')
SLIP_RE = re.compile(r'Wheel slip ([\d.]+) above threshold')
# cmd_vel_watchdog_node numbers every HALT it acts on, in process, with no
# blocking call in the path. That makes it the authority on how many HALTs
# happened, against which the recorder's own counter can be checked.
ENTRY_RE = re.compile(r'\[(\d+\.\d+)\].*?cmd_vel_watchdog\]: HALT #(\d+)')
# How far back of a HALT band's edges to look for the trigger that explains it.
ENTRY_WINDOW_S = 3.0
EXIT_WINDOW_S = 1.5
MARGIN_RE = re.compile(r'[Mm]argin ([\d.]+) below')


def triggers(log_path):
    """Every HALT trigger the FSM logged, as (wall_time, kind, value)."""
    found = []
    for line in open(log_path, errors='replace'):
        m = TRIGGER_RE.search(line)
        if not m:
            continue
        when, text = float(m.group(1)), m.group(2)
        slip, margin = SLIP_RE.search(text), MARGIN_RE.search(text)
        if slip:
            found.append((when, 'slip', float(slip.group(1))))
        elif margin:
            found.append((when, 'margin', float(margin.group(1))))
        elif 'stall' in text.lower():
            found.append((when, 'stall', None))
        else:
            found.append((when, 'other', None))
    return found


def halt_entries(log_path):
    """Every HALT the watchdog acted on, as (wall_time, its own count)."""
    found = []
    for line in open(log_path, errors='replace'):
        m = ENTRY_RE.search(line)
        if m:
            found.append((float(m.group(1)), int(m.group(2))))
    return found


def write_halt_entries(rows, entries, offset, out_path):
    """Reconstruct the halt_entries column onto a CSV recorded without it.

    Derived from the watchdog's log, not recorded by the harness. Written so
    the published example figure can show the HALTs its own state column is
    too coarse to draw. New runs carry the column themselves (#34).
    """
    columns = list(rows[0].keys())
    if 'halt_entries' not in columns:
        columns.append('halt_entries')
    with open(out_path, 'w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            when = float(row['t']) + offset
            seen = [n for t, n in entries if t <= when]
            row['halt_entries'] = max(seen) if seen else 0
            writer.writerow(row)
    return out_path


def halt_bands(rows):
    """Contiguous runs of state == HALT, as (first_index, last_index)."""
    bands, start = [], None
    for i, r in enumerate(rows):
        if r['state'] == 'HALT':
            if start is None:
                start = i
        elif start is not None:
            bands.append((start, i - 1))
            start = None
    if start is not None:
        bands.append((start, len(rows) - 1))
    return bands


def wall_clock_offset(rows, recorder_log):
    """Seconds to add to a CSV t to get the launch log's wall clock.

    Both files are written by different processes, so the only shared marks
    are the recorder's own leg-completion messages: each is logged with a wall
    timestamp and tagged in the CSV at the same moment. Several marks are
    averaged because the tag is written just before the log line.
    """
    tagged = [(float(r['t']), r['tag']) for r in rows
              if r['tag'].startswith('reached_x=')]
    if not tagged:
        return None, []
    offsets = []
    for line in open(recorder_log, errors='replace'):
        m = re.search(r'\[(\d+\.\d+)\].*?target_x.*?[:=]\s*([\d.]+)', line)
        if m:
            continue  # the pre-leg announcement, not the completion
        m = re.search(r'\[(\d+\.\d+)\].*?leg \d.*?odom_x=([\d.-]+)', line)
        if not m:
            continue
        when, odom_x = float(m.group(1)), float(m.group(2))
        best = min(tagged, key=lambda tv: abs(
            float(tv[1].split('=')[1]) - odom_x))
        if abs(float(best[1].split('=')[1]) - odom_x) < 0.5:
            offsets.append(when - best[0])
    if not offsets:
        return None, []
    return sum(offsets) / len(offsets), offsets


def main():
    """Print the attribution for one run, and what the CSV missed."""
    if len(sys.argv) < 3:
        raise SystemExit('usage: attribute_halts.py <run_launch.log> '
                         '<run.csv> [recorder.log]')
    log_path, csv_path = sys.argv[1], sys.argv[2]
    argv = [a for a in sys.argv[3:] if not a.startswith('--')]
    recorder_log = argv[0] if argv else None
    reconstruct = next((a.split('=', 1)[1] for a in sys.argv[3:]
                        if a.startswith('--write-halt-entries=')), None)

    fired = triggers(log_path)
    rows = list(csv.DictReader(open(csv_path)))
    bands = halt_bands(rows)

    kinds = {}
    for _, kind, _ in fired:
        kinds[kind] = kinds.get(kind, 0) + 1

    print(f'=== {csv_path} ===')
    print(f'CSV rows                {len(rows)}')
    print(f'CSV HALT bands          {len(bands)}')
    print(f'FSM HALT triggers       {len(fired)}')
    entries = halt_entries(log_path)
    if entries:
        print(f'HALT entries acted on   {max(n for _, n in entries)} '
              f'(cmd_vel_watchdog_node)')
    for kind in sorted(kinds):
        print(f'  {kind:<20}  {kinds[kind]}')

    slips = [v for _, k, v in fired if k == 'slip']
    if slips:
        print(f'slip values that fired  min {min(slips):.2f} '
              f'max {max(slips):.2f} (threshold 0.5)')
    col = [float(r['slip']) for r in rows if r['slip'] not in ('', None)]
    if col:
        print(f'slip column in the CSV  min {min(col):.2f} max {max(col):.2f}')
    peak = [float(r['slip_peak']) for r in rows if r.get('slip_peak')]
    if peak:
        print(f'slip_peak in the CSV    min {min(peak):.2f} '
              f'max {max(peak):.2f}')
    else:
        print('slip_peak in the CSV    not recorded')

    if not recorder_log:
        return
    offset, samples = wall_clock_offset(rows, recorder_log)
    if offset is None:
        print('\nno shared time marks; cannot align the two files')
        return
    spread = max(samples) - min(samples)
    print(f'\ntime alignment          offset {offset:.2f} s from '
          f'{len(samples)} marks, spread {spread:.2f} s')

    print('\nper-band attribution:')
    print('A HALT band is entered on the trigger that fired just before the')
    print('first HALT sample, and left on whatever fired at the last one.')
    print(f'{"band":>4}  {"CSV t":>17}  {"entered on":>24}  {"left on":>24}')
    claimed = set()
    for n, (a, b) in enumerate(bands, start=1):
        t0, t1 = float(rows[a]['t']), float(rows[b]['t'])
        lo, hi = t0 + offset, t1 + offset
        # The FSM enters HALT between samples, so the trigger that caused it
        # sits before the first HALT sample, and whatever ends the episode
        # sits before the last one. Both windows look backwards only, and are
        # sized from the gaps actually measured on run12_regression: entry
        # 1.28 to 2.52 s, exit 0.39 to 1.39 s. Nothing is attributed to a
        # trigger that fired after the band it is credited to.
        entry = [f for f in fired if lo - ENTRY_WINDOW_S <= f[0] <= lo]
        exit_ = [f for f in fired if hi - EXIT_WINDOW_S <= f[0] <= hi
                 and f not in entry]
        claimed.update(id(f) for f in entry + exit_)

        def label(group):
            if not group:
                return 'nothing in window'
            return ', '.join(
                k + (f' {v:.2f}' if v is not None else '') for _, k, v in group)
        print(f'{n:>4}  {t0:7.2f}-{t1:7.2f}  {label(entry):>24}  '
              f'{label(exit_):>24}')

    outside = [f for f in fired if id(f) not in claimed]
    if reconstruct:
        path = write_halt_entries(rows, entries, offset, reconstruct)
        print(f'\nwrote {path} with halt_entries derived from the '
              f'watchdog log')

    print(f'\ntriggers no CSV HALT band accounts for: {len(outside)} of '
          f'{len(fired)}')
    print('These are HALT entries the sampler never saw: the FSM entered and')
    print('left HALT between two samples, so the state column never showed it.')
    for when, kind, value in outside:
        near = min(rows, key=lambda r: abs(float(r['t']) - (when - offset)))
        print(f'  t={when - offset:7.2f}  {kind}'
              + (f' {value:.2f}' if value is not None else '     ')
              + f'   nearest sample t={float(near["t"]):.2f} '
              f'state={near["state"]} slip={near["slip"]}')


if __name__ == '__main__':
    main()
