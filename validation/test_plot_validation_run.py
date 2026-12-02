import csv
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from validation.plot_validation_run import (
    align_position_origins, halt_triggers, load_run, state_segments,
    unseen_halt_entries)


ROOT = Path(__file__).resolve().parent
SCRIPT = ROOT / 'plot_validation_run.py'
COLUMNS = ['t', 'tag', 'state', 'pitch', 'margin', 'slip', 'odom_x',
           'odom_y', 'gz_x', 'gz_y', 'gz_z']
ROWS = [
    [0.0, 'loaded', 'APPROACH', 0.0, 1.0, 0.02,
     0.0, 0.0, 1.0, 0.0, 0.0],
    [1.0, 'loaded', 'ASCENT', 8.0, 0.72, 0.10,
     0.9, 0.0, 1.85, 0.01, 0.1],
    [2.0, 'loaded', 'ASCENT', 16.0, 0.46, 0.18,
     1.8, 0.0, 2.70, 0.02, 0.2],
    [3.0, 'loaded', 'HALT', 16.0, 0.12, 0.62,
     2.0, 0.0, 2.82, 0.03, 0.2],
    [4.0, 'loaded', 'DESCENT', -8.0, 0.50, 0.22,
     1.2, 0.0, 2.05, 0.04, 0.1],
    [5.0, 'loaded', 'EXIT', 0.0, 0.90, 0.05,
     0.1, 0.0, 1.02, 0.02, 0.0],
]


class PlotValidationRunTest(unittest.TestCase):
    def write_csv(self, directory, columns=COLUMNS, rows=ROWS):
        path = Path(directory) / 'run.csv'
        with path.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(rows)
        return path

    def test_cli_writes_png_for_guarded_run_schema(self):
        with tempfile.TemporaryDirectory() as directory:
            csv_path = self.write_csv(directory)
            result = subprocess.run(
                [sys.executable, str(SCRIPT), str(csv_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            png_path = csv_path.with_suffix('.png')

            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn(str(png_path), result.stdout)
            self.assertTrue(png_path.exists())
            self.assertGreater(png_path.stat().st_size, 10_000)
            self.assertEqual(png_path.read_bytes()[:8], b'\x89PNG\r\n\x1a\n')

    def test_position_origins_are_aligned_without_removing_drift(self):
        rows = [
            {'gz_x': 1.0, 'odom_x': 0.0},
            {'gz_x': 2.0, 'odom_x': 0.8},
            {'gz_x': 3.0, 'odom_x': 1.7},
        ]

        truth, estimate = align_position_origins(rows, 'gz_x', 'odom_x')

        self.assertEqual(truth, [1.0, 2.0, 3.0])
        self.assertEqual(estimate, [1.0, 1.8, 2.7])
        self.assertEqual(truth[0] - estimate[0], 0.0)
        self.assertAlmostEqual(truth[-1] - estimate[-1], 0.3)

    def test_cli_reports_missing_columns_without_a_traceback(self):
        with tempfile.TemporaryDirectory() as directory:
            csv_path = self.write_csv(
                directory,
                columns=['t', 'state', 'margin'],
                rows=[[0.0, 'APPROACH', 1.0]],
            )
            result = subprocess.run(
                [sys.executable, str(SCRIPT), str(csv_path)],
                capture_output=True,
                text=True,
                check=False,
            )

            self.assertNotEqual(result.returncode, 0)
            self.assertIn('missing required columns', result.stderr)
            self.assertNotIn('Traceback', result.stderr)

    def test_cli_reports_truncated_row_without_a_traceback(self):
        with tempfile.TemporaryDirectory() as directory:
            csv_path = self.write_csv(
                directory,
                rows=[ROWS[0][:-2], ROWS[1]],
            )
            result = subprocess.run(
                [sys.executable, str(SCRIPT), str(csv_path)],
                capture_output=True,
                text=True,
                check=False,
            )

            self.assertNotEqual(result.returncode, 0)
            self.assertIn('missing value for gz_y', result.stderr)
            self.assertNotIn('Traceback', result.stderr)

    def test_cli_rejects_series_with_no_usable_values(self):
        with tempfile.TemporaryDirectory() as directory:
            rows = [
                [0.0, 'loaded', 'APPROACH', 0.0, '', '', '', '', '', '', ''],
                [1.0, 'loaded', 'ASCENT', 1.0, '', '', '', '', '', '', ''],
            ]
            csv_path = self.write_csv(directory, rows=rows)
            result = subprocess.run(
                [sys.executable, str(SCRIPT), str(csv_path)],
                capture_output=True,
                text=True,
                check=False,
            )

            self.assertNotEqual(result.returncode, 0)
            self.assertIn('columns contain no usable values', result.stderr)
            self.assertNotIn('Traceback', result.stderr)

    def test_state_bands_change_at_observed_sample_times(self):
        rows = [
            {'t': 0.0, 'state': 'APPROACH'},
            {'t': 1.0, 'state': 'ASCENT'},
            {'t': 10.0, 'state': 'HALT'},
            {'t': 11.0, 'state': 'HALT'},
        ]
        self.assertEqual(
            state_segments(rows),
            [
                (0.0, 1.0, 'APPROACH'),
                (1.0, 10.0, 'ASCENT'),
                (10.0, 11.0, 'HALT'),
            ],
        )

    def test_output_path_is_normalized_or_rejected_as_png(self):
        with tempfile.TemporaryDirectory() as directory:
            csv_path = self.write_csv(directory)
            bare_output = Path(directory) / 'figure'
            result = subprocess.run(
                [sys.executable, str(SCRIPT), str(csv_path),
                 '--output', str(bare_output)],
                capture_output=True,
                text=True,
                check=False,
            )

            png_output = bare_output.with_suffix('.png')
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn(str(png_output), result.stdout)
            self.assertTrue(png_output.exists())

            result = subprocess.run(
                [sys.executable, str(SCRIPT), str(csv_path),
                 '--output', str(Path(directory) / 'figure.jpg')],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('output path must use a .png suffix', result.stderr)
            self.assertNotIn('Traceback', result.stderr)


class UnseenHaltEntryTest(unittest.TestCase):
    """HALTs shorter than the sample interval leave no band (#34)."""

    def write(self, directory, columns, rows):
        path = Path(directory) / 'run.csv'
        with path.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(rows)
        return path

    def parse(self, rows, columns):
        with tempfile.TemporaryDirectory() as directory:
            return load_run(self.write(directory, columns, rows))

    def test_a_halt_between_two_samples_is_reported(self):
        columns = COLUMNS + ['halt_entries']
        # The count rises across the interval but neither end reads HALT:
        # the FSM entered and left between the two samples.
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.8, 0.0, 3.0, 0.0, 3.0, 0.0, 0.1, 0],
            [1.0, '', 'DESCENT', -8.0, 0.8, 0.0, 2.0, 0.0, 2.0, 0.0, 0.1, 1],
            [2.0, '', 'EXIT', 0.0, 0.9, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 1],
        ]
        self.assertEqual(unseen_halt_entries(self.parse(rows, columns)),
                         [(0.5, 1)])

    def test_a_halt_the_sampler_caught_is_not_double_counted(self):
        columns = COLUMNS + ['halt_entries']
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.8, 0.0, 3.0, 0.0, 3.0, 0.0, 0.1, 0],
            [1.0, '', 'HALT', -8.0, 0.8, 0.0, 2.0, 0.0, 2.0, 0.0, 0.1, 1],
            [2.0, '', 'EXIT', 0.0, 0.9, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 1],
        ]
        self.assertEqual(unseen_halt_entries(self.parse(rows, columns)), [])

    def test_several_entries_in_one_interval_report_the_remainder(self):
        columns = COLUMNS + ['halt_entries']
        # Four entries, one of which the sampler saw as a band.
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.8, 0.0, 3.0, 0.0, 3.0, 0.0, 0.1, 0],
            [1.0, '', 'HALT', -8.0, 0.8, 0.0, 2.0, 0.0, 2.0, 0.0, 0.1, 4],
            [2.0, '', 'EXIT', 0.0, 0.9, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 4],
        ]
        self.assertEqual(unseen_halt_entries(self.parse(rows, columns)),
                         [(0.5, 3)])

    def test_an_entry_is_credited_to_a_band_that_starts_just_after_it(self):
        columns = COLUMNS + ['halt_entries']
        # What run12_regression looks like: the FSM enters HALT between
        # samples, so the count rises two samples before the band's first
        # HALT sample. That band is the entry, not a missed one.
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.8, 0.0, 4.0, 0.0, 4.0, 0.0, 0.1, 0],
            [1.0, '', 'DESCENT', -8.0, 0.8, 0.0, 3.0, 0.0, 3.0, 0.0, 0.1, 1],
            [2.0, '', 'DESCENT', -8.0, 0.8, 0.0, 2.5, 0.0, 2.5, 0.0, 0.1, 1],
            [3.0, '', 'HALT', -8.0, 0.8, 0.0, 2.0, 0.0, 2.0, 0.0, 0.1, 1],
            [4.0, '', 'EXIT', 0.0, 0.9, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 1],
        ]
        self.assertEqual(unseen_halt_entries(self.parse(rows, columns)), [])

    def test_every_entry_is_either_drawn_as_a_band_or_reported(self):
        columns = COLUMNS + ['halt_entries']
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.8, 0.0, 5.0, 0.0, 5.0, 0.0, 0.1, 0],
            [1.0, '', 'DESCENT', -8.0, 0.8, 0.0, 4.0, 0.0, 4.0, 0.0, 0.1, 3],
            [2.0, '', 'HALT', -8.0, 0.8, 0.0, 3.0, 0.0, 3.0, 0.0, 0.1, 3],
            [3.0, '', 'DESCENT', -8.0, 0.8, 0.0, 2.0, 0.0, 2.0, 0.0, 0.1, 5],
            [4.0, '', 'EXIT', 0.0, 0.9, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0, 5],
        ]
        parsed = self.parse(rows, columns)
        drawn = sum(1 for _, _, state in state_segments(parsed)
                    if state == 'HALT')
        reported = sum(count for _, count in unseen_halt_entries(parsed))
        self.assertEqual(drawn + reported, 5)

    def test_runs_without_the_column_report_nothing(self):
        self.assertEqual(unseen_halt_entries(self.parse(ROWS, COLUMNS)), [])


if __name__ == '__main__':
    unittest.main()


class StallColumnTest(unittest.TestCase):
    """The stalled column is optional, and HALTs name their trigger (#32)."""

    def write(self, directory, columns, rows):
        path = Path(directory) / 'run.csv'
        with path.open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(rows)
        return path

    def test_runs_without_the_column_still_load(self):
        with tempfile.TemporaryDirectory() as directory:
            rows = load_run(self.write(directory, COLUMNS, ROWS))
            self.assertTrue(all(math.isnan(row['stalled']) for row in rows))
            self.assertTrue(all(math.isnan(row['slip_peak']) for row in rows))

    def test_halt_is_attributed_to_the_trigger_that_fired(self):
        columns = COLUMNS + ['stalled']
        # Margin and slip stay clear of their thresholds throughout, so only
        # the stall flag can explain the HALT.
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.80, 0.01, 3.0, 0.0, 3.0, 0.0, 0.1, 0],
            [1.0, '', 'DESCENT', -8.0, 0.80, 0.01, 2.0, 0.0, 2.0, 0.0, 0.1, 1],
            [2.0, '', 'HALT', -8.0, 0.80, 0.01, 2.0, 0.0, 2.0, 0.0, 0.1, 1],
            [3.0, '', 'EXIT', 0.0, 0.90, 0.01, 1.0, 0.0, 1.0, 0.0, 0.0, 0],
        ]
        with tempfile.TemporaryDirectory() as directory:
            parsed = load_run(self.write(directory, columns, rows))
            triggers = halt_triggers(parsed, state_segments(parsed))
            self.assertEqual([t[2] for t in triggers], ['stall'])

    def test_halt_without_the_column_says_so_rather_than_guessing(self):
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.80, 0.01, 3.0, 0.0, 3.0, 0.0, 0.1],
            [1.0, '', 'HALT', -8.0, 0.80, 0.01, 2.0, 0.0, 2.0, 0.0, 0.1],
            [2.0, '', 'EXIT', 0.0, 0.90, 0.01, 1.0, 0.0, 1.0, 0.0, 0.0],
        ]
        with tempfile.TemporaryDirectory() as directory:
            parsed = load_run(self.write(directory, COLUMNS, rows))
            triggers = halt_triggers(parsed, state_segments(parsed))
            self.assertEqual([t[2] for t in triggers],
                             ['stall / slip peak not recorded'])

    def test_slip_peak_explains_a_halt_the_instant_value_cannot(self):
        # What run12_regression actually looks like: slip reads 0.0 at the
        # sample because the HALT has already zeroed the command, while the
        # peak since the previous sample is what crossed the threshold.
        # See validation/phase8/halt_attribution.
        columns = COLUMNS + ['slip_peak', 'stalled']
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.80, 0.0, 3.0, 0.0, 3.0, 0.0, 0.1,
             0.02, 0],
            [1.0, '', 'DESCENT', -8.0, 0.80, 0.0, 2.0, 0.0, 2.0, 0.0, 0.1,
             0.97, 0],
            [2.0, '', 'HALT', -8.0, 0.80, 0.0, 2.0, 0.0, 2.0, 0.0, 0.1,
             0.0, 0],
            [3.0, '', 'EXIT', 0.0, 0.90, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0,
             0.01, 0],
        ]
        with tempfile.TemporaryDirectory() as directory:
            parsed = load_run(self.write(directory, columns, rows))
            triggers = halt_triggers(parsed, state_segments(parsed))
            self.assertEqual([t[2] for t in triggers], ['slip'])

    def test_slip_peak_is_preferred_over_the_instant_value(self):
        # slip_peak covers the interval, so it wins when the two disagree.
        columns = COLUMNS + ['slip_peak', 'stalled']
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.80, 0.90, 3.0, 0.0, 3.0, 0.0, 0.1,
             0.10, 0],
            [1.0, '', 'HALT', -8.0, 0.80, 0.90, 2.0, 0.0, 2.0, 0.0, 0.1,
             0.10, 0],
            [2.0, '', 'EXIT', 0.0, 0.90, 0.01, 1.0, 0.0, 1.0, 0.0, 0.0,
             0.01, 0],
        ]
        with tempfile.TemporaryDirectory() as directory:
            parsed = load_run(self.write(directory, columns, rows))
            triggers = halt_triggers(parsed, state_segments(parsed))
            self.assertEqual([t[2] for t in triggers], ['unexplained'])

    def test_margin_and_slip_are_still_named_when_they_fire(self):
        columns = COLUMNS + ['stalled']
        rows = [
            [0.0, '', 'DESCENT', -8.0, 0.80, 0.01, 3.0, 0.0, 3.0, 0.0, 0.1, 0],
            [1.0, '', 'DESCENT', -8.0, 0.10, 0.90, 2.0, 0.0, 2.0, 0.0, 0.1, 0],
            [2.0, '', 'HALT', -8.0, 0.10, 0.90, 2.0, 0.0, 2.0, 0.0, 0.1, 0],
            [3.0, '', 'EXIT', 0.0, 0.90, 0.01, 1.0, 0.0, 1.0, 0.0, 0.0, 0],
        ]
        with tempfile.TemporaryDirectory() as directory:
            parsed = load_run(self.write(directory, columns, rows))
            triggers = halt_triggers(parsed, state_segments(parsed))
            self.assertEqual([t[2] for t in triggers], ['margin+slip'])
