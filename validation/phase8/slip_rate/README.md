# Is the slip publication rate what costs real-time factor?

**No.** `stability_monitor_node` costs 0.0001 RTF. The suspicion was wrong and
the cost is somewhere else in the stack.

## Why it was suspected

`harness_guard.py` enforces `MIN_RTF = 0.95` and the full stack holds about 0.91
to 0.93, which blocks every guarded trial including #28. `stability_monitor_node`
publishes `/wheel_slip` once per `/joint_states` message, gz-sim ignores the
joint state publisher's `update_rate`, and two nodes wake on every slip message.
That looked like the obvious culprit.

## Measurement

Same world and robot, sensors system loaded so the LiDARs run, bridge up, no
Nav2 and no FSM. RTF sampled over 10 s windows with and without the monitor.

| | |
|---|---|
| `/joint_states` on gz | 1479.8 Hz |
| `/joint_states` on ros | 1000.0 Hz |
| `/wheel_slip` on ros | 1990.2 Hz |
| RTF without monitor | 0.9996 |
| RTF with monitor | 0.9995 |
| **cost** | **0.0001** |

```
./measure_slip_cost.py [seconds_per_condition]
```

## What this leaves

Robot, sensors, bridge and the slip pipeline together hold 0.9995. The
documented full-stack figure is 0.91 to 0.93, so roughly 0.07 RTF is spent by
what this test leaves out: `controller_server` and the rest of Nav2, the FSM,
perception, the descent brake, the watchdog and the parameter switcher.

Attributing that is the next step, and it matters because clearing 0.95 is what
unblocks #28 and every other guarded trial.

## Two things worth recording

`/joint_states` runs at roughly 1480 Hz on the gz side, well above the ~936 Hz
in the existing notes. The rate is not fixed, so figures quoted for it should
say when they were taken.

`/wheel_slip` measures about twice the ROS-side `/joint_states` rate, which does
not follow from the code, where slip is published once per joint state callback.
Unexplained, and harmless given the cost above, but it should not be quoted as a
known rate until someone works out why.

## Caveat

Measured with the robot stationary. A moving robot does more contact solving, so
these are a floor rather than a worst case.
