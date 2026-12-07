# What the real-time factor actually is, over ten runs per world (2026-12-06)

Answers [#36](https://github.com/skunal3318/Ramp-Autonomy/issues/36), which asked for enough repeats to say what the distribution is instead of
three runs, and for the variance to be chased to a cause if that was cheap.

Tool: `rtf_repeats.py <world> <runs> <out.csv>`. Each run is a fresh launch - clean the host, bring the stack up headless, settle 10 s, take
three 5 s windows, tear down, clean up again. Host state is read at every window, not once per run, because the suspects move inside a run as
easily as between runs. Data: `sharp_repeats.csv`, `construction_site_repeats.csv`, 30 windows each.

## The distributions

| world | median | range over 10 runs | run-to-run sd | spread | runs below `MIN_RTF` 0.95 |
|---|---|---|---|---|---|
| `sharp` | **0.9987** | 0.9975-0.9993 | 0.0006 | 0.0018 | 0 of 10 |
| `construction_site` | **0.9755** | 0.9691-0.9818 | 0.0035 | 0.0127 | 0 of 10 |

**The variance is the world's, not the host's.** The expensive world is seven times less repeatable than the cheap one, which is what #36
suspected from `sharp` reading 0.997 on both of two occasions.

**0.9428 did not recur.** The figure `known-limitations.md` carried for the construction site was one draw and the low one; ten runs put the
median 0.033 above it. The spread that prompted #36 was 0.0376 across three runs, which ten runs do not reproduce either - the real spread is
0.0127. Both documents have been corrected, and the gap between the two worlds is 0.023 rather than the 0.053 that was being quoted.

## Thermal and frequency scaling are not the cause

Both were obvious enough to be worth ruling out: the governor on this host is `powersave` and the package idles around 53 C. Over the 30
construction-site windows:

| | range | correlation with RTF |
|---|---|---|
| package temperature | 69-84 C | r = +0.11 |
| mean core clock | 1689-3536 MHz | r = -0.18 |
| 1-minute load | 1.88-4.34 | r = +0.05 |

At n = 30, |r| would have to reach about 0.36 to mean anything. The simulator held 0.9639-0.9871 through a 15 C swing and a doubling of clock
speed, so neither explains the residual 0.0127. Every window was on mains.

## What is still open

**Where the 0.0127 comes from.** Ruled out, not explained.

**A competitor control that did not work.** The one 0.9410 reading looked like it might have come from a leftover simulator competing for CPU,
which would have made the variance self-inflicted. Two attempts to show that produced incoherent results - in one, adding a competitor appeared
to make the subject *faster*, which cannot be true - so the hypothesis is neither supported nor refuted here. Both attempts are recorded as
failures rather than dropped, because the second one did surface something real:

**`harness_guard.detect_world()` used to pick alphabetically when two worlds published stats, and say nothing.** It returned `worlds[0]`
whenever the count was not exactly one, so a measurement taken while any second simulator was up could silently be of the wrong world. Filed as
[#39](https://github.com/skunal3318/Ramp-Autonomy/issues/39) and fixed: it now returns `None` and names both worlds on stderr, and
`rtf_repeats.py` records the world it measured rather than the one it was asked for. Verified against two live simulators - a bare
`measure_rtf()` returns `None` instead of a number, while `measure_rtf('construction_site')` still works for a caller who means one of them.

## `MIN_RTF`

#36 asked whether a hard gate against a noisy quantity should be a soft warning. On this evidence, leave it: the gate is at 0.95 and the worse
of the two worlds sits 0.025 above it with a 0.0035 run-to-run sd, so it is not close to firing by chance here. The weakness worth fixing was the
one above, reading the wrong world's stats, and that is now fixed; relaxing the threshold would have hidden it rather than fixed it.
