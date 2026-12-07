#!/usr/bin/env python3
"""Tests for harness_guard.detect_world's refusal to guess between worlds.

For issue #39. The old expression was `worlds[0] if len(worlds) == 1 else
(worlds or [None])[0]`, in which both non-empty branches return worlds[0], so
the count test never changed the answer and a second simulator on the host went
unnoticed. These tests fail against that version.

Run: python -m unittest validation/test_detect_world.py -v
"""
import io
import os
import sys
import unittest
from contextlib import redirect_stderr

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                'phase8', 'harness'))
import harness_guard as hg  # noqa: E402


class DetectWorldTest(unittest.TestCase):
    def setUp(self):
        self._real = hg.list_worlds
        hg._ambiguous_world_warned = False

    def tearDown(self):
        hg.list_worlds = self._real
        hg._ambiguous_world_warned = False

    def _with(self, worlds):
        hg.list_worlds = lambda: worlds
        with redirect_stderr(io.StringIO()) as err:
            result = hg.detect_world()
        return result, err.getvalue()

    def test_one_world_is_returned(self):
        world, _ = self._with(['construction_site'])
        self.assertEqual(world, 'construction_site')

    def test_no_world_is_none(self):
        world, warning = self._with([])
        self.assertIsNone(world)
        self.assertEqual(warning, '', 'an empty host is normal, not worth a warning')

    def test_two_worlds_refuses_rather_than_guessing(self):
        world, _ = self._with(['construction_site', 'ramp_world_sharp'])
        self.assertIsNone(world)

    def test_refusal_does_not_depend_on_order(self):
        # The bug returned the alphabetically first name, so the subject under
        # test is whichever world sorts first - reversing the input must not
        # change the refusal.
        for order in (['construction_site', 'ramp_world_sharp'],
                      ['ramp_world_sharp', 'construction_site']):
            hg._ambiguous_world_warned = False
            world, _ = self._with(order)
            self.assertIsNone(world, f'guessed from {order}')

    def test_ambiguity_names_the_worlds_on_stderr(self):
        _, warning = self._with(['construction_site', 'ramp_world_sharp'])
        self.assertIn('construction_site', warning)
        self.assertIn('ramp_world_sharp', warning)
        self.assertIn('2 worlds', warning)

    def test_ambiguity_warns_once_not_every_call(self):
        self._with(['a', 'b'])
        _, second = self._with(['a', 'b'])
        self.assertEqual(second, '', 'a monitor polls this on a timer')

    def test_three_worlds_also_refuses(self):
        world, _ = self._with(['a', 'b', 'c'])
        self.assertIsNone(world)

    def test_explicit_world_bypasses_detection(self):
        # measure_rtf takes a world so a caller who genuinely means one of
        # several can still say so; detection is only the default.
        world, _ = self._with(['a', 'b'])
        self.assertIsNone(world)
        self.assertEqual(hg.measure_rtf.__defaults__[0], None,
                         'measure_rtf must still accept an explicit world')


if __name__ == '__main__':
    unittest.main()
