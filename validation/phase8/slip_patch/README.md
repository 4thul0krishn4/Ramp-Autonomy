# Testing the descent brake against real slip

Answers [#28](https://github.com/skunal3318/Ramp-Autonomy/issues/28).

**Result: null.** The brake's intervention branch now executes, and executes
fully, and the descent is indistinguishable from the unbraked one.

This is the experiment the project's main claim was missing. It does not
support the claim.

## Why the existing low-friction worlds did not answer this

`ramp_world_sharp_mu025_TESTONLY.sdf` and `ramp_world_sharp_mu030_TESTONLY.sdf`
drop the friction of the **whole** ramp, which answers a different question. A
robot that never had traction will have a bad descent whatever the brake does.

The published `ax_max` result was taken on a run where slip never crossed
`SLIP_BRAKE_THRESHOLD`, so the brake correctly did nothing, and
`docs/development-log.md` records it as statistically indistinguishable from
doing nothing. That was a demonstration of harmlessness, not of effectiveness.
Two external reviewers reached that point independently within a day of the
project going public.

So the robot needs to enter the descent with normal traction and **then** meet
a patch.

## What was run

`make_patch_world.py` puts a 1.0 m patch of `mu` 0.35 on the ramp, 40% of the
way down from the crest, derived from the base world's own `zone_b_ramp` slab
rather than hardcoded. The ramp is `mu` 0.55.

`descent_run.py` spawns the robot on the exit platform at the top
(world x=9.0, z=1.23), turns it to face downhill on flat ground, and follows a
path 7 m down the ramp and out onto the approach slab.

**Descent only, with no ascent first.** The robot never has to climb the patch,
so the patch `mu` is free of the climbing floor that
[#3](https://github.com/skunal3318/Ramp-Autonomy/issues/3) brackets at
(0.35, 0.45]. That is why 0.35 is usable here and would not have been on a
full ascend-turn-descend cycle.

`run_pair.sh` runs the pair: brake enabled, then `descent_brake_node` killed,
everything else held constant.

## The runs

Three pairs, back to back on one host, on mains, guard clean throughout
(`rtf` 0.988 to 0.999, nothing starved, no lost nodes).

| pair | arm | traverse | peak slip | HALTs | ground truth end x | outcome |
|---|---|---|---|---|---|---|
| 1 | brake on | 19.21 s | 0.75 | 1 | 2.42 | reached goal |
| 1 | brake off | 28.20 s | 6.82 | 0 | 4.50 | **aborted, no progress** |
| 2 | brake on | 19.44 s | 0.64 | 1 | 2.41 | reached goal |
| 2 | brake off | 19.66 s | 0.68 | 1 | 2.38 | reached goal |
| 3 | brake on | 19.31 s | 1.04 | 1 | 2.41 | reached goal |
| 3 | brake off | 19.71 s | 0.82 | 1 | 2.39 | reached goal |

Peak slip is taken from every `/wheel_slip` message during the descent, not
from the CSV sampling.

## Reading it

**The brake intervened, and intervened to its limit.** All three braked runs
logged 17 ceiling changes and drove the acceleration ceiling from 100% down to
its floor of 20%, cutting `ax_max` from 2.0 to 0.4 m/s^2. Slip crossed
`SLIP_BRAKE_THRESHOLD` (0.25) in every run. That is new: the branch had never
executed in a published test.

**It changed nothing measurable.** Setting pair 1 aside, braked traverse was
19.21 / 19.44 / 19.31 s against unbraked 19.66 / 19.71 s, and peak slip was
0.75 / 0.64 / 1.04 against 0.68 / 0.82. The braked runs are marginally slower
with marginally more slip, which is noise, not an effect.

**Pair 1 is one occurrence and is not a result.** The unbraked arm hit slip
6.82, stopped at x=4.50 near the foot of the ramp, and `controller_server`
aborted with `Failed to make progress` after 28.2 s. It did not reproduce in
either later pair. It is recorded because it happened, not because it supports
anything. Establishing whether the brake prevents an occasional failure of that
kind needs many more runs than three.

An earlier draft of this file reported pair 1 as evidence that the brake works.
That draft existed because only one pair had been run.

## What this means

The brake does no harm, which the phase 7 `ax_max` result already showed. The
claim that it is "still there to intervene if slip does spike" is now tested
rather than believed, and at this sample size it is not supported: the
intervention runs at full strength and the descent is the same either way.

`descent_brake_node.py`'s own docstring carries that belief, marked "still
believed correct though not re-stressed by this particular run". It has now
been re-stressed.

## Reproducing

```
python3 make_patch_world.py \
    ../../../src/ramp_autonomy_gazebo/worlds/ramp_world_sharp.sdf \
    ../../../src/ramp_autonomy_gazebo/worlds/ramp_world_slippatch_TESTONLY.sdf
RAMP_WS=$(pwd)/../../.. ./run_pair.sh [outdir]
```

`run_pair.sh` copies the generated world into `install/`, since the launch
resolves worlds from the install share and it holds copies, not symlinks.

## Limits

Three pairs. Deltas under about 1 s of traverse and 0.2 of peak slip are inside
what these runs vary by on their own.

One patch, one position, one `mu`. A patch elsewhere on the ramp, or a steeper
one, may behave differently; nothing here says the brake cannot help under any
conditions, only that it did not help under these.

The descent is driven by a single straight FollowPath leg with no obstacles,
so this says nothing about the brake under steering load, which is what
`az_max` exists for.

Two bugs in this harness were found and fixed while producing these numbers,
both of which had produced a confident wrong answer first: the path was built
in world coordinates while `/odometry/filtered` is relative to the spawn point,
so the first run reported success without moving; and the descent-detection
metric used minimum pitch when descending reads positive on this IMU.
