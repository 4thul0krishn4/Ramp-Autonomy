# What actually costs the real-time factor

`harness_guard.py` needs 0.95 and the full stack holds 0.91 to 0.93, which
blocks every guarded trial including #28. `known-limitations.md` attributed that
to this project's own nodes, "dominated by one unthrottled publisher", meaning
the `/joint_states` to `/wheel_slip` chain.

Measured, that is not where the cost is.

## The slip chain is cheap

`measure_slip_cost.py` runs the same world and robot with and without
`stability_monitor_node`, bridge up, sensors system loaded.

| | |
|---|---|
| `/joint_states` on gz | 1479.8 Hz |
| `/joint_states` on ros | 1000.0 Hz |
| `/wheel_slip` on ros | 1990.2 Hz |
| RTF without monitor | 0.9996 |
| RTF with monitor | 0.9995 |

The chain runs at full rate and costs 0.0001. Note this is the mechanism the
existing note blames, running exactly as described, with the robot parked.

## Attributing the rest

`attribute_rtf.py` adds the remaining nodes one at a time, with the robot driven
back and forth throughout. Parked, slip stays near zero and these nodes never
execute the paths in question, so an idle measurement proves little.

| after adding | RTF | delta |
|---|---|---|
| world + robot | 0.9995 | |
| + bridge | 0.9963 | -0.0032 |
| + stability_monitor | 0.9938 | -0.0025 |
| + state_machine | 0.9933 | -0.0005 |
| + motion_stall_detector | 0.9893 | -0.0040 |
| + cmd_vel_watchdog | 0.9907 | +0.0014 |
| + perception | 0.9814 | -0.0093 |
| + descent_brake | 0.9748 | -0.0067 |

```
./measure_slip_cost.py [seconds]
./attribute_rtf.py [seconds]
```

## What this says

Every node this project owns comes to about **0.025** together, and the stack
still sits at **0.9748**, comfortably over the 0.95 floor. Nav2 is not in this
test, so the remaining **0.045** of the documented 0.07 deficit belongs to
`controller_server` and the rest of it.

The ranking is also the other way round from the existing note.
`stability_monitor_node`, the one blamed, is the smallest real contributor at
0.0025. `ramp_classifier_node` costs 0.0093, nearly four times as much, which is
unsurprising given it runs piecewise least-squares fits on every scan.

That matters for #28. If the shortfall is mostly MPPI, it cannot be tuned away
without changing the controller under test, so either the floor is wrong for
this stack or those trials run documented as unguarded.

## Limits

One run per condition, no repeats. Deltas around 0.001 to 0.002 are inside the
noise, and one of them is positive, so only `perception` and `descent_brake`
are clearly separated from it. Conditions are cumulative, so ordering may carry
some effect. Nav2 is absent throughout, and the robot is driven by direct
`cmd_vel` rather than by MPPI.

Confirming Nav2 as the remainder needs the full bringup, which is the next step.

## Two things worth recording

`/joint_states` runs at roughly 1480 Hz on the gz side, above the 936 Hz in the
existing note, so figures quoted for it should carry a date.

`/wheel_slip` measures about twice the ROS-side `/joint_states` rate, which does
not follow from the code, where slip publishes once per joint state callback.
Unexplained, harmless at this cost, and not to be quoted as a known rate until
someone works out why.
