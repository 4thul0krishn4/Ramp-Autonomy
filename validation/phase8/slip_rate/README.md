# What actually costs the real-time factor

`harness_guard.py` needs 0.95. `known-limitations.md` said the full stack holds
0.91 to 0.93 and blocks every guarded trial including
[#28](https://github.com/skunal3318/Ramp-Autonomy/issues/28).

That entry has now been wrong twice. It first blamed this project's own nodes,
"dominated by one unthrottled publisher". When that was measured and failed, it
blamed `controller_server`. Measured, neither is it.

**The floor is cleared on the ramp worlds and missed on the construction site.
It is not a property of the stack, it is a property of the scene.**

## The stack on a ramp world clears the floor comfortably

Real bringup, `world:=sharp`, three 12 s windows per condition.

| condition | RTF | range |
|---|---|---|
| idle | 0.9961 | 0.9947 - 0.9968 |
| MPPI optimizing throughout | 0.9950 | 0.9938 - 0.9969 |
| MPPI plus the ground-truth poller | 0.9947 | 0.9914 - 0.9971 |

All nine samples fall in one band. MPPI costs about 0.001 and the poller about
0.0003, both inside the noise. Killing `controller_server`, `velocity_smoother`,
`lifecycle_manager` and `nav2_param_switcher_node` in place recovered 0.0031.

So Nav2 is not the answer, and neither is the "heavy probe" that
`known-limitations.md` and `construction_site_design.md` both mention. Running
the real poller at its real cadence changed nothing measurable.

## The construction site does not clear the floor

Same bringup, `world:=construction_site`, idle:

| | RTF | range |
|---|---|---|
| construction site, full stack, idle | **0.9428** | 0.9402 - 0.9464 |
| sharp, full stack, idle | 0.9961 | 0.9947 - 0.9968 |

0.053 apart, on the same host minutes apart, with the same nodes.

## It is not the world either, it is what runs on it

Adding one layer at a time:

| | construction site | sharp |
|---|---|---|
| world alone, no robot, no nodes | 1.0000 | 0.9976 |
| plus the robot and its sensors | 0.9963 | 0.9965 |
| plus the bridge | 0.9904 | 0.9984 |
| plus perception | 0.9715 | 1.0000 |

The world on its own is free on both, which is what the existing ablation in
`known-limitations.md` already said and got right. The cost appears only once
something is processing the scene.

`ramp_classifier_node` on its own, three samples per condition:

| world | off | on | cost |
|---|---|---|---|
| construction site | 0.9724 [0.9683 - 0.9780] | 0.9541 [0.9500 - 0.9602] | **0.0183** |
| sharp | 0.9975 [0.9944 - 0.9992] | 0.9940 [0.9923 - 0.9972] | 0.0035 |

On the construction site the two bands do not overlap. On sharp they do, so
that 0.0035 is not separated from noise.

The node runs piecewise least-squares fits on every scan, and the construction
site puts props in front of the LiDARs where the ramp world leaves open space.
That is the obvious mechanism but it is **not measured here** - an attempt to
count finite returns per scan failed and is not reported as a result. What is
measured is that the same node costs five times more on the denser scene.

Perception does not account for all of the 0.053 on its own. The remaining
nodes together cost about 0.025 on sharp (`attribute_rtf.py`), and the full
stack figure of 0.9428 is consistent with them costing more on this world too,
but they were not separated individually.

## What this changes

- **#28 is not blocked on a ramp world.** The guard passes there at 0.995.
- [**#5**](https://github.com/skunal3318/Ramp-Autonomy/issues/5) owns this. It
  asks what Floor 2 costs in real-time factor: 0.053 against the ramp worlds,
  and the largest single identified contributor is perception, not the world
  geometry it was framed around.
- **Guarded trials on the construction site cannot pass `verify()`**, which
  gates at `MIN_RTF` 0.95 with no environment override. That blocks the
  re-record [#32](https://github.com/skunal3318/Ramp-Autonomy/issues/32) needs.
- Earlier figures in this directory, and in `attribute_rtf.py`, were all taken
  on `ramp_world_sharp`. They are correct for that world and were being read as
  though they described the stack generally.

## Scripts

```
./rtf_premise.py [seconds] [repeats] [world]   # idle / MPPI / MPPI+probe
./nav2_rtf_share.py [seconds]                  # kill node groups in place
./attribute_rtf.py [seconds]                   # the per-node ladder, sharp
./measure_slip_cost.py [seconds]               # the slip chain alone
```

`rtf_premise.py` and `nav2_rtf_share.py` deliberately skip `hg.verify()`, which
aborts below 0.95 and so cannot be used to measure a stack that is below 0.95.
Both still run `preflight()`.

## Limits

Deltas below about 0.003 are inside the run-to-run spread and should not be
read as real. One ladder per world, cumulative, so ordering may carry an
effect. The ladder measurements park the robot; nodes whose cost depends on
motion are understated there, though perception runs on scans either way. The
construction-site figure is idle, with no FollowPath goal.

## Two things worth recording

`/joint_states` runs at roughly 1480 Hz on the gz side, above the 936 Hz in the
existing note, so figures quoted for it should carry a date.

`/wheel_slip` measures about twice the ROS-side `/joint_states` rate, which does
not follow from the code, where slip publishes once per joint state callback.
Unexplained, harmless at this cost, and not to be quoted as a known rate until
someone works out why.
