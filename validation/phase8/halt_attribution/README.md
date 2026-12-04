# Why the robot stopped: attributing every HALT in run12

Answers [#32](https://github.com/skunal3318/Ramp-Autonomy/issues/32).

**All seven HALTs in the published example run are motion stalls.** Each one is
entered on a confirmed stall, held for exactly 10 s, and left on a slip
excursion that the restart itself produces. The run is pre-persistence-gate
data; see the note below for what changed. The issue offered two
explanations and the answer is a third: the CSV's `slip` column cannot report
a slip HALT at all, for a structural reason rather than an unlucky one.

No new run was needed. The FSM logs every trigger as it fires, with the value
that crossed, so `run12_regression/rt_loaded_launch.log` already carried the
attribution. It just had never been read against the CSV.

## The count the CSV shows, and the count that happened

| | |
|---|---|
| HALT triggers the FSM logged | **41** |
| HALT state entries (recorder's live counter) | **20** |
| HALT bands visible in the 0.5 s CSV | **7** |

By trigger: **30 wheel slip, 11 motion stall, 0 stability margin.**

The figure drew seven bands because seven is what a 0.5 s sampler can see. It
is not what the robot did.

## The seven bands

```
./attribute_halts.py <run_launch.log> <run.csv> [recorder.log]
```

The two files are written by different processes, so the script aligns them on
the recorder's own leg-completion messages, which carry a wall timestamp in
the log and a tag in the CSV at the same moment. Three marks agree to 0.01 s.

| band | CSV t | entered on | left on | held |
|---|---|---|---|---|
| 1 | 48.01 - 56.01 | stall | slip 0.99 | 8.0 s |
| 2 | 125.50 - 134.50 | stall | slip 0.95 | 9.0 s |
| 3 | 140.51 - 150.51 | stall | slip 0.95 | 10.0 s |
| 4 | 155.51 - 165.51 | stall | slip 1.00 | 10.0 s |
| 5 | 199.34 - 209.34 | stall | slip 0.65 | 10.0 s |
| 6 | 214.84 - 224.35 | stall | slip 0.57 | 9.5 s |
| 7 | 230.36 - 239.86 | stall | slip 0.59, 0.91 | 9.5 s |

Seven for seven, same shape every time. The windows look backwards only and
are sized from the measured gaps - entry 1.28 to 2.52 s, exit 0.39 to 1.39 s -
so nothing is credited to a trigger that fired after the band it explains.

The 10 s is not a coincidence. `motion_stall_detector_node` held each of these
seven stalls latched for 10.04, 10.08, 10.01, 10.04, 10.08, 10.05 and 10.00 s
before clearing. The band length is the detector's clear window, and the slip
at the end is the robot starting to move again.

So the sequence, seven times: **stall confirmed, HALT, cmd_vel ramped to zero,
10 s later the scan shows displacement so the stall clears, the robot pulls
away from rest, and the onset slip of that pull-away crosses 0.5 and fires a
slip HALT.** That restart artefact is the mechanism
`SLIP_HALT_PERSIST_S`'s own comment describes.

**run12 predates the persistence gate.** It was recorded on the morning of
2026-09-26; `SLIP_HALT_PERSIST_S` was added that afternoon in the `halt_loop`
session, whose README opens by carrying this very loop forward from
`fsm_multiramp`. So the slip HALT in this run is immediate, with nothing to
filter the onset artefact. On the fixed code the restart no longer re-HALTs:
across 142 long HALTs in 126 runs, zero relapse
(`halt_loop/profile_churn.py`, section 6 of that README). Everything else
here is independent of which state machine was installed - the `slip` column
reads 0.0 during HALT because the metric is skipped below
`MIN_COMMANDED_SPEED_RAD_S`, and the recorder undercounts because it samples
at about 1 Hz.

## The unloaded arm, independently

`rt_unloaded` is the same round trip with no payload, run back to back with the
loaded one. It was not used to form the account above.

| | loaded | unloaded |
|---|---|---|
| HALT triggers logged | 41 | 38 |
| of which slip | 30 | 25 |
| of which motion stall | 11 | 13 |
| of which stability margin | 0 | 0 |
| HALT bands in the CSV | 7 | 10 |
| `slip` column maximum | 0.97 | 1.52 |

Eight of its ten bands are the same shape, stall in and slip out, with exit
slip 0.61 to 1.00. The other two are single-sample bands where a stall and a
slip trigger land inside one interval, and one band at t=319 holds a cluster of
seven triggers. Same mechanism, same undercount.

## How many HALTs the run actually had

Three counters see this run, and they do not agree, which is the point.

| counter | loaded | unloaded |
|---|---|---|
| triggers the FSM logged | 41 | 38 |
| HALTs `cmd_vel_watchdog_node` acted on | **21** | **21** |
| HALT entries the recorder counted live | 20 | 21 |
| bands the CSV's `state` column can show | **7** | **10** |

The watchdog numbers each HALT it acts on, in process, with nothing blocking
the path, so it is the authority here. Triggers exceed entries because a
trigger that fires while already in HALT does not re-enter it.

**The recorder undercounted by one on the loaded arm.** That is one event in
21, and the unloaded arm agrees at 21. A plausible mechanism is that
`get_gz_pose()` runs `subprocess.run(..., timeout=2)` on the same thread as
the executor, so a slow poll can stall callback delivery while `/ramp_state`
queues against a depth of 10. **This is not confirmed** - it is the first
explanation that fits, not a measured one, and one event is thin evidence.
Worth knowing before treating the recorder's counter as exact.

![run12 loaded round trip](run12_rt_loaded.png)

The figure above is `rt_loaded.csv` with a `halt_entries` column reconstructed
from the watchdog's log by `attribute_halts.py --write-halt-entries=`. Seven
bands are drawn, fourteen entries are marked as having no band, and 7 + 14
accounts for all 21. The run was recorded before the column existed, so this
is derived data rather than harness output; new runs carry it themselves.

## Why the slip column reads 0.0 at every one of them

The issue noted slip 0.0 at all seven and reasoned the real excursions must
have fallen between samples. The excursions are real - they ranged 0.52 to
2.53 - but that is not why the column reads zero.

`stability_monitor_node._compute_wheel_slip` computes
`|commanded - actual| / |commanded|` and skips any wheel whose commanded speed
is below `MIN_COMMANDED_SPEED_RAD_S`, returning 0.0 if all four are skipped.
HALT ramps `cmd_vel` to zero through `cmd_vel_watchdog_node`. So inside a HALT
band there is no command, and the metric is **0.0 by construction**.

**The HALT erases its own cause.** Sampling faster would not have helped; the
column is zero for as long as the state it is meant to explain persists.

The numbers that follow from this:

| | |
|---|---|
| `slip` column, max over the run | 0.97 |
| `slip` column, samples reading exactly 0.0 | 350 of 411 |
| slip values that actually fired a HALT | 0.52 to 2.53 |
| recorder's live max, every message seen | **5.02** |

The CSV saw 19% of the peak the recorder saw on the same run.

## The 26 triggers no band accounts for

Twenty-six of the 41 fired without the CSV ever showing `HALT` in the `state`
column, because the FSM entered and left HALT between two samples. Five
confirmed stalls cleared in 0.01, 0.22, 0.22, 1.08 and 1.19 s against the
seven that held 10 s, and the slip HALTs cluster tighter still - four triggers
inside 0.31 s at t=291, seven inside 3.2 s at t=316.

`state` is sampled like everything else, so a HALT shorter than the sample
interval leaves no trace at all. This is a separate gap from the one #32
raised and it is not fixed by adding columns.

## Margin was never involved

Zero of 41 triggers were `margin_unsafe`. The minimum margin observed anywhere
in the run was 0.463 against a threshold of 0.15. The 0.745 the issue saw at
every HALT is simply the level-ground value, and every HALT band sits on a
flat slab. The margin panel is correct and the trigger is idle.

## What changed as a result

`arc_turn_followpath_test_ekf.py` now records `slip_peak`, the peak since the
previous sample, alongside the instantaneous `slip`. `slip_peak` is the column
that can explain a slip HALT; `slip` is kept because it is what the controller
saw at that instant.

`plot_validation_run.py` prefers `slip_peak` for attribution when it is
present, draws both traces, and treats the column as optional so runs already
on disk still load.

`stalled` was already added for this issue and is the one signal of the three
that a 0.5 s sampler reads reliably straight off the wire: a confirmed stall
holds for seconds, where a slip excursion lasts a tenth of one.

## Reproducing

```
cd validation/phase8/fsm_multiramp/run12_regression
A=../../halt_attribution
$A/attribute_halts.py rt_loaded_launch.log rt_loaded.csv rt_loaded.log \
    --write-halt-entries=$A/run12_rt_loaded_reconstructed.csv
python3 ../../../plot_validation_run.py \
    $A/run12_rt_loaded_reconstructed.csv -o $A/run12_rt_loaded.png
```

`run12_rt_loaded.txt` and `run12_rt_unloaded.txt` hold the output as read.

## Limits

One regression, both its arms. The pattern is `construction_site`'s, at 100 kg
and at zero.

The alignment between the two files rests on three shared marks. They agree to
0.01 s, which is far tighter than the 1.3 to 2.5 s entry gaps the attribution
depends on, so the band assignments do not turn on it.

`attribute_halts.py` reads the FSM's log text. If the wording of those WARN
messages changes, the regexes need changing with it.

Brief HALT episodes still cannot be drawn as bands. `halt_entries` reports that
they happened and the figure marks them, which is [#34](https://github.com/skunal3318/Ramp-Autonomy/issues/34),
but a mark is not a band: it carries no duration and no signal values, because
no sample was taken inside the episode. Seven triggers fired inside 3.2 s at
t=316 and the figure can only say that three HALTs occurred there.

The recorder's own HALT counter is not proven exact, per the one-event
discrepancy above. Where the two disagree, the watchdog's count is the one
used here.
