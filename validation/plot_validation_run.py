#!/usr/bin/env python3
"""Plot one guarded validation-run CSV as a diagnostic timeline."""
import argparse
import csv
import math
from pathlib import Path

try:
    import matplotlib
except ModuleNotFoundError as exc:
    raise SystemExit(
        'matplotlib is required; on Ubuntu run: '
        'sudo apt install python3-matplotlib'
    ) from exc

matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch


REQUIRED_COLUMNS = {
    't', 'state', 'margin', 'slip',
    'odom_x', 'odom_y', 'gz_x', 'gz_y',
}
# Added by issue #32. Runs recorded before it do not have these columns, so
# they stay optional rather than breaking every CSV already on disk.
#
# 'slip' is the instantaneous value at sample time and cannot explain a HALT:
# the metric is zero whenever the wheels are not commanded to move, which is
# exactly what HALT forces. 'slip_peak' is the peak since the previous sample
# and is what attribution uses when it is present. See
# validation/phase8/halt_attribution.
#
# 'halt_entries' is the recorder's own cumulative count of HALT entries,
# incremented on the state edge and read at the next sample. The state column
# cannot show a HALT shorter than the sample interval; the count still can.
# See issue #34.
OPTIONAL_COLUMNS = {'stalled', 'slip_peak', 'halt_entries'}
# How many samples after a rise in halt_entries its own HALT band may start.
# The FSM enters HALT between samples and the band's first HALT sample lands
# 1.3 to 2.5 s later on run12_regression, which is two to three samples there.
HALT_ENTRY_LOOKAHEAD = 4
MARGIN_HALT = 0.15
SLIP_HALT = 0.5
STATE_COLORS = {
    'APPROACH': '#4C78A8',
    'ASCENT': '#F58518',
    'TRANSITION': '#EEC943',
    'DESCENT': '#54A24B',
    'EXIT': '#B279A2',
    'HALT': '#E45756',
}


def _number(row, column, row_number):
    raw_value = row.get(column)
    if raw_value is None:
        raise ValueError(f'row {row_number}: missing value for {column}')
    value = raw_value.strip()
    if not value:
        return math.nan
    try:
        number = float(value)
    except ValueError as exc:
        raise ValueError(
            f'row {row_number}: {column} must be numeric, got {value!r}'
        ) from exc
    if math.isinf(number):
        raise ValueError(f'row {row_number}: {column} must be finite or blank')
    return number


def load_run(csv_path):
    with csv_path.open(newline='', encoding='utf-8-sig') as stream:
        reader = csv.DictReader(stream, strict=True)
        columns = set(reader.fieldnames or [])
        missing = sorted(REQUIRED_COLUMNS - columns)
        if missing:
            raise ValueError('missing required columns: ' + ', '.join(missing))

        has_stalled = 'stalled' in columns
        has_slip_peak = 'slip_peak' in columns
        has_halt_entries = 'halt_entries' in columns
        rows = []
        for row_number, row in enumerate(reader, start=2):
            if row.get(None):
                raise ValueError(f'row {row_number}: too many values')
            raw_state = row.get('state')
            if raw_state is None:
                raise ValueError(f'row {row_number}: missing value for state')
            rows.append({
                't': _number(row, 't', row_number),
                'state': raw_state.strip() or 'UNKNOWN',
                'margin': _number(row, 'margin', row_number),
                'slip': _number(row, 'slip', row_number),
                'slip_peak': (_number(row, 'slip_peak', row_number)
                              if has_slip_peak else math.nan),
                'odom_x': _number(row, 'odom_x', row_number),
                'odom_y': _number(row, 'odom_y', row_number),
                'gz_x': _number(row, 'gz_x', row_number),
                'gz_y': _number(row, 'gz_y', row_number),
                'stalled': (_number(row, 'stalled', row_number)
                            if has_stalled else math.nan),
                'halt_entries': (_number(row, 'halt_entries', row_number)
                                 if has_halt_entries else math.nan),
            })

    if len(rows) < 2:
        raise ValueError('CSV must contain at least two data rows')
    if any(not math.isfinite(row['t']) for row in rows):
        raise ValueError('time column t must contain a number on every row')
    if any(rows[i]['t'] < rows[i - 1]['t'] for i in range(1, len(rows))):
        raise ValueError('time column t must be in nondecreasing order')

    if rows[-1]['t'] == rows[0]['t']:
        raise ValueError('time column t must span a positive duration')

    signal_columns = ('margin', 'slip', 'odom_x', 'odom_y', 'gz_x', 'gz_y')
    empty = [
        column for column in signal_columns
        if not any(math.isfinite(row[column]) for row in rows)
    ]
    if empty:
        raise ValueError('columns contain no usable values: ' + ', '.join(empty))

    start = rows[0]['t']
    for row in rows:
        row['t'] -= start
    return rows


def state_segments(rows):
    segments = []
    segment_start = rows[0]['t']
    state = rows[0]['state']
    for row in rows[1:]:
        if row['state'] != state:
            segments.append((segment_start, row['t'], state))
            segment_start = row['t']
            state = row['state']

    if rows[-1]['t'] > segment_start:
        segments.append((segment_start, rows[-1]['t'], state))
    return segments


def halt_triggers(rows, segments):
    """Which trigger explains each HALT, from the last sample before it.

    The FSM has three: margin below 0.15, slip above 0.5, and motion stall.
    Naming the one that fired is the first thing anyone asks of the figure.
    """
    labelled = []
    for start, end, state in segments:
        if state != 'HALT':
            continue
        before = [row for row in rows if row['t'] < start]
        if not before:
            labelled.append((start, end, 'no prior sample'))
            continue
        row = before[-1]
        causes = []
        if math.isfinite(row['margin']) and row['margin'] < MARGIN_HALT:
            causes.append('margin')
        # slip_peak covers the whole interval before the HALT; plain slip is
        # one instant in it, and the one the HALT has already zeroed.
        slip = row['slip_peak'] if math.isfinite(row['slip_peak']) \
            else row['slip']
        if math.isfinite(slip) and slip > SLIP_HALT:
            causes.append('slip')
        if math.isfinite(row['stalled']) and row['stalled'] >= 1:
            causes.append('stall')
        if not causes:
            unrecorded = [
                name for name, present in
                (('stall', math.isfinite(row['stalled'])),
                 ('slip peak', math.isfinite(row['slip_peak'])))
                if not present
            ]
            causes.append('unexplained' if not unrecorded
                          else ' / '.join(unrecorded) + ' not recorded')
        labelled.append((start, end, '+'.join(causes)))
    return labelled


def unseen_halt_entries(rows, lookahead=HALT_ENTRY_LOOKAHEAD):
    """HALT entries the state column cannot show, as (time, how_many).

    The recorder counts an entry the moment the FSM makes it and the plotter
    reads that count at the next sample, so a HALT that began and ended
    between two samples still raises the count even though no sample ever
    read 'HALT'. Those are the episodes no band can be drawn for.

    An entry is only accounted for by a band if that band begins at or shortly
    after the interval the count rose in. The FSM enters HALT between samples,
    so the rise reliably lands one or two samples before its own band starts,
    and checking the interval's own endpoints for 'HALT' misses that.
    """
    starts = [index for index, row in enumerate(rows)
              if row['state'] == 'HALT'
              and (index == 0 or rows[index - 1]['state'] != 'HALT')]
    claimed = set()
    unseen = []
    for index, (previous, current) in enumerate(zip(rows, rows[1:]), start=1):
        if not (math.isfinite(previous['halt_entries'])
                and math.isfinite(current['halt_entries'])):
            continue
        rise = int(current['halt_entries'] - previous['halt_entries'])
        if rise <= 0:
            continue
        window = [start for start in starts
                  if start not in claimed
                  and index - 1 <= start <= index + lookahead]
        for start in window[:rise]:
            claimed.add(start)
        missed = rise - len(window[:rise])
        if missed > 0:
            unseen.append(((previous['t'] + current['t']) / 2, missed))
    return unseen


def align_position_origins(rows, truth_key, estimate_key):
    """Shift the estimate onto the truth's initial origin, preserving drift."""
    truth = [row[truth_key] for row in rows]
    estimate = [row[estimate_key] for row in rows]
    for truth_value, estimate_value in zip(truth, estimate):
        if math.isfinite(truth_value) and math.isfinite(estimate_value):
            offset = truth_value - estimate_value
            return truth, [
                value + offset if math.isfinite(value) else value
                for value in estimate
            ]
    raise ValueError(
        f'{truth_key} and {estimate_key} have no row with paired values'
    )


def plot_run(csv_path, output_path):
    rows = load_run(csv_path)
    time_s = [row['t'] for row in rows]
    truth_x, estimate_x = align_position_origins(rows, 'gz_x', 'odom_x')
    truth_y, estimate_y = align_position_origins(rows, 'gz_y', 'odom_y')

    has_stall = any(math.isfinite(row['stalled']) for row in rows)
    if has_stall:
        figure, axes = plt.subplots(
            4, 1, figsize=(12, 10.5), sharex=True,
            gridspec_kw={'height_ratios': [3, 2, 2, 1]})
        position_ax, margin_ax, slip_ax, stall_ax = axes
    else:
        figure, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
        position_ax, margin_ax, slip_ax = axes
        stall_ax = None

    position_ax.plot(time_s, truth_x,
                     label='Ground truth x', color='#1F77B4')
    position_ax.plot(time_s, estimate_x,
                     label='EKF x (initial offset removed)', color='#FF7F0E')
    position_ax.plot(time_s, truth_y,
                     label='Ground truth y', color='#1F77B4', linestyle='--')
    position_ax.plot(time_s, estimate_y,
                     label='EKF y (initial offset removed)', color='#FF7F0E',
                     linestyle='--')
    position_ax.set_ylabel('Baseline-aligned position (m)')
    position_legend = position_ax.legend(loc='upper left', ncols=2)

    margin_ax.plot(time_s, [row['margin'] for row in rows],
                   label='Stability margin', color='#2CA02C')
    margin_ax.axhline(0.15, color='#D62728', linestyle=':',
                      label='HALT threshold (0.15)')
    margin_ax.set_ylabel('Stability margin')
    margin_ax.legend(loc='upper left')

    if any(math.isfinite(row['slip_peak']) for row in rows):
        slip_ax.plot(time_s, [row['slip_peak'] for row in rows],
                     label='Wheel slip (peak since last sample)',
                     color='#9467BD')
        slip_ax.plot(time_s, [row['slip'] for row in rows],
                     label='Wheel slip (at sample)', color='#C5B0D5',
                     linewidth=0.9)
    else:
        slip_ax.plot(time_s, [row['slip'] for row in rows],
                     label='Wheel slip', color='#9467BD')
    slip_ax.axhline(0.5, color='#D62728', linestyle=':',
                    label='HALT threshold (0.5)')
    slip_ax.set_ylabel('Wheel slip')
    slip_ax.legend(loc='upper left')

    if stall_ax is not None:
        stall_ax.step(time_s, [row['stalled'] for row in rows], where='post',
                      label='Motion stalled', color='#8C564B')
        stall_ax.set_ylim(-0.15, 1.15)
        stall_ax.set_yticks([0, 1])
        stall_ax.set_ylabel('Stalled')
        stall_ax.legend(loc='upper left')
    (stall_ax or slip_ax).set_xlabel('Elapsed time (s)')

    states = []
    fallback_colors = plt.get_cmap('tab20').colors
    for start, end, state in state_segments(rows):
        if state not in states:
            states.append(state)
        color = STATE_COLORS.get(
            state,
            fallback_colors[states.index(state) % len(fallback_colors)],
        )
        alpha = 0.18 if state == 'HALT' else 0.08
        for axis in axes:
            axis.axvspan(start, end, color=color, alpha=alpha, linewidth=0)

    for start, end, cause in halt_triggers(rows, state_segments(rows)):
        position_ax.annotate(
            cause, xy=((start + end) / 2, 1.005), xycoords=('data', 'axes fraction'),
            ha='center', va='bottom', fontsize=7.5, color='#E45756', rotation=90)

    state_handles = [
        Patch(
            facecolor=STATE_COLORS.get(
                state,
                fallback_colors[index % len(fallback_colors)],
            ),
            alpha=0.35,
            label=state,
        )
        for index, state in enumerate(states)
    ]
    position_ax.legend(
        handles=state_handles,
        title='FSM state',
        loc='upper right',
        ncols=min(3, len(state_handles)),
    )
    position_ax.add_artist(position_legend)

    for when, missed in unseen_halt_entries(rows):
        for axis in axes:
            axis.axvline(when, color='#E45756', linestyle=(0, (1, 2)),
                         linewidth=1.0, alpha=0.85)
        position_ax.annotate(
            f'{missed} HALTs, no band' if missed > 1 else 'HALT, no band',
            xy=(when, -0.02), xycoords=('data', 'axes fraction'),
            ha='center', va='top', fontsize=6.5, color='#E45756',
            rotation=90)

    for axis in axes:
        axis.grid(True, color='#D9D9D9', linewidth=0.6, alpha=0.7)
        axis.set_axisbelow(True)

    title = f'Validation run: {csv_path.name}'
    total = max((row['halt_entries'] for row in rows
                 if math.isfinite(row['halt_entries'])), default=None)
    if total is not None:
        drawn = sum(1 for _, _, state in state_segments(rows)
                    if state == 'HALT')
        title += (f'  -  {int(total)} HALT entries recorded, '
                  f'{drawn} long enough to draw')
    figure.suptitle(title)
    figure.tight_layout()
    figure.savefig(output_path, format='png', dpi=150, bbox_inches='tight')
    plt.close(figure)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Plot ground truth, EKF, safety signals, and FSM states.'
    )
    parser.add_argument('csv_path', type=Path, help='guarded-run CSV to plot')
    parser.add_argument(
        '-o', '--output', type=Path,
        help='output PNG path (default: CSV path with a .png suffix)',
    )
    args = parser.parse_args(argv)
    output_path = args.output or args.csv_path.with_suffix('.png')
    if not output_path.suffix:
        output_path = output_path.with_suffix('.png')
    elif output_path.suffix.lower() != '.png':
        parser.error('output path must use a .png suffix')

    try:
        plot_run(args.csv_path, output_path)
    except (csv.Error, OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f'wrote {output_path}')


if __name__ == '__main__':
    main()
