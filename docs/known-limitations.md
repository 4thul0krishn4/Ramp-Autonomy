# Known limitations

Current, not historical - the story behind each fixed item is in `retrospective.md`. This list reflects the project's own "closed for this
round" status as of 2026-09-20, plus later items opened since.

## Open investigations

- **Why turning in place on the curved world's crest geometry displaces the chassis 0.2-1.3 m sideways** is documented and understood well
  enough to route around (turn on flat ground instead - see `retrospective.md`'s turn-harness section), but the mechanism itself was never
  investigated further. Whether it still matters now that the crest geometry step is fixed was not re-tested.
- **No onboard ascent verification.** The ascent physical-reality gate (comparing Gazebo ground-truth displacement against odometry) exists only
  in the test harness. The robot itself has no equivalent check - it would need an exteroceptive floor-motion sensor this project does not
  model.
- **The guarded-run CSV cannot explain a HALT from its own `slip` column, and shows about a sixth of the HALTs that happen.**
  `/wheel_slip` is `|commanded - actual| / |commanded|`, and `stability_monitor_node` skips any wheel commanded below
  `MIN_COMMANDED_SPEED_RAD_S`, so the metric is 0.0 whenever the robot is not being told to move. HALT ramps `cmd_vel` to zero, so inside a HALT
  band the signal that caused it reads zero: the HALT erases its own cause. On `run12_regression`'s loaded round trip the FSM logged **41** HALT
  triggers (30 slip, 11 motion stall, 0 margin) and entered HALT **20** times, while the CSV shows **7** bands. The `slip` column's maximum over
  that run is 0.97 against the 5.02 the recorder saw live, and the triggers that fired ranged 0.52 to 2.53.

  All seven visible bands are motion stalls: each is entered on a confirmed stall, held the detector's 10 s clear window, and left on the onset
  slip of the robot pulling away from rest. The recorder now also writes `slip_peak`, the peak since the previous sample, which is the column
  that can report a slip HALT; `stalled` was added in the same pass. The remaining gap is that `state` is sampled too, so a HALT shorter than the
  interval leaves no band at all - 26 of the 41 triggers are invisible for that reason. The unloaded arm of the same regression replicates
  it: 38 triggers, 10 bands, 8 of them stall in and slip out. The recorder now also counts HALT entries on the state edge and the plotter marks
  the ones no band can be drawn for, so the figure reports 21 entries against the 7 it can draw rather than implying seven stops. A mark is not a
  band - it carries no duration and no signal values, because no sample was taken inside the episode. Full working in
  `validation/phase8/halt_attribution/`.

- **The HALT/recovery push loop.** Every state change while the robot is moving pushes a new MPPI parameter profile and resets the optimizer.
  Under load, a HALT recovery can trigger a state change that re-triggers the condition that caused the HALT, observed once as a 75-HALT thrash
  (84 `halt_mode`/`flat_mode` push pairs in one run). Understood, not fixed.
- **The real-time factor deficit is the construction site, not the stack.** `harness_guard.py`'s `MIN_RTF` is a hard gate of 0.95, checked before
  every guarded trial. Measured on a 12-core laptop with an RTX 3050, on mains power, with the real bringup:
  - `world:=sharp`, full stack, MPPI optimizing throughout: **0.9950** (0.9938-0.9969 over three windows). Idle, **0.9961**.
  - `world:=construction_site`, full stack, idle: **0.9428** (0.9402-0.9464).

  So the floor is cleared on the ramp worlds and missed on the construction site, 0.053 apart on the same host.

  **Two earlier versions of this entry were wrong about why.** The first blamed this project's own nodes, "dominated by one unthrottled
  publisher", meaning the `/joint_states` to `/wheel_slip` chain. The second, after that was measured and failed, blamed `controller_server`.
  Neither survives measurement: removing all four Nav2 nodes in place recovers **0.0031**, MPPI optimizing costs about **0.001**, and the
  ground-truth poller that guarded trials carry costs about **0.0003**. Full working in `validation/phase8/slip_rate/`.

  The world itself is free on both (**1.0000** on the construction site with no robot and no nodes), which the earlier version of this entry
  already had right. The cost appears only once something processes the scene. `ramp_classifier_node` costs **0.0183** on the construction site against
  **0.0035** on sharp, measured three samples per condition with non-overlapping bands on the former and overlapping bands on the latter. It
  runs piecewise least-squares fits on every scan, and the construction site puts props in front of the LiDARs where the ramp world leaves
  open space - that mechanism is the obvious reading but was not itself measured. Perception does not account for all 0.053 alone; the other
  nodes were not separated individually on that world.

  The practical consequences: guarded trials pass on the ramp worlds, including [#28](https://github.com/skunal3318/Ramp-Autonomy/issues/28);
  guarded trials on the construction site cannot pass `verify()` at all, since `MIN_RTF` is a module constant with no environment override,
  which blocks the re-record [#32](https://github.com/skunal3318/Ramp-Autonomy/issues/32) needs. [#5](https://github.com/skunal3318/Ramp-Autonomy/issues/5)
  is the issue that owns the remedy, and it is framed around making the world cheaper when the largest identified contributor is a subscriber.

  Note that every earlier figure in `validation/phase8/slip_rate/`, including `attribute_rtf.py`'s per-node ladder, was taken on
  `ramp_world_sharp`. Those numbers are correct for that world and were being read as though they described the stack generally.

  Two things that do **not** fix it, both tried: `HG_LOW_RTF`, which relaxes only the health monitor's in-run clause while `MIN_RTF` is a
  separate module constant; and adding `<update_rate>` to the joint state publisher plugin, which gz-sim appears to ignore (`/joint_states`
  stayed at 758 Hz and the real-time factor did not move). Note also that `/joint_states` measured roughly **1480 Hz** on a later run rather
  than 936 Hz: the rate is not fixed, so any figure quoted for it should say when it was taken.

  Note that `architecture.md` describes the HALT triggers as checked "every IMU callback (~20 Hz)". That holds for the margin path. The slip
  path runs roughly fifty times faster than that.

  **Power state matters more than any of this.** The same machine on battery, with the governor at `powersave` and the cores held near 1 GHz
  against a 4.4 GHz maximum, runs the full stack at **0.48-0.51**. If you report a real-time factor, say whether the machine was plugged in.

## Standing scope boundaries

Not open questions - documented properties of this project as scoped, with no plan to close them within this phase of work.

- **No sim-to-real bridge.** This has been a simulation project throughout; hardware validation is explicitly a later phase, not an oversight.
- **No `planner_server`, `bt_navigator`, AMCL, or map.** There is no waypoint-following goal source. Every test in this project drives the robot
  with a manual `/cmd_vel` publish or a hand-built `FollowPath` goal.
- **The stability margin model is pitch-axis-only.** A real 3D support-polygon model accounting for roll simultaneously is a documented next
  step, not implemented.
- **`/odom` drifts under real wheel slip or when the robot is stuck.** Fixed for the controller's own localization by EKF fusion (see
  `retrospective.md`), but raw wheel odometry itself remains unreliable under slip - anything that trusts `/odom` directly, rather than
  `/odometry/filtered`, inherits this.
- **No signal in this project can detect a chassis that's genuinely jammed while its wheels keep rotating near their commanded rate, except the
  motion stall detector's LiDAR scan-consistency check** - see `retrospective.md`'s slip-metric section for why `/wheel_slip` and
  `/stability_margin` both structurally cannot see this failure mode.
- **The motion stall detector false-latches on straight travel**, roughly 12 times per session. No purely inertial signal can distinguish
  steady straight motion from a genuinely blocked chassis, and this project's simulated IMU has no sensor noise to even partially compensate
  for with a bias-subtraction scheme (a real gyro would need one; a 0.05 rad/s simulated bias was shown to mask real freezes in testing).
- **`cmd_vel_watchdog_node.py` is a single point of failure for stopping the robot.** If it stops running, nothing publishes the robot's
  actuation topic at all - the robot holds its last command rather than actively stopping. A real answer needs a heartbeat/liveness pattern
  between it and whatever would need to replace it; not implemented.
- **`/cmd_vel_scale` (from `state_machine_node.py`) has no consumer.** The MPPI profile switch provides an equivalent, planner-enforced speed
  limit per state, so this may be redundant rather than needing its own wiring - an open question for whenever planning work resumes, not a gap
  in what exists today.
- **The loaded leg-4 return-drive lateral drift is wide and characterized, not bounded.** 8 independent trials gave a range of 0.526-2.535 m
  with no active lateral correction on that leg (open-loop once the arc-turn hands off). This is why three props near the gate were removed
  permanently rather than margined against a single worst case - see `results.md`.
- **No tuning pass on `ramp_mode`/`transition_mode`'s exact speed and heading-tolerance numbers** beyond what's needed to prove the
  profile-switching mechanism itself works. The numbers are reasonable placeholders, not validated against a stated requirement.
