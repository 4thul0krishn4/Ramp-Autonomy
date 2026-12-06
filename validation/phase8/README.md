# validation/phase8

Every phase 8 experiment, and the logs they produced. Closes
[#19](https://github.com/skunal3318/Ramp-Autonomy/issues/19).

Most directories here are one investigation each, with its own README stating
the question, the method and the answer. The rest are raw log sets, named after
the driver script that wrote them.

## How a run works

`harness/harness_guard.py` gates every guarded trial: it refuses a dirty host,
a second Gazebo instance, a missing `cmd_vel_watchdog_node`, or a real-time
factor under `MIN_RTF`. Call `verify()` before a trial and `cleanup()` after.

`validation_test_ekf_groundtruth.py` is the standard test cell: one
ascend, turn, descend cycle against whatever world, friction and payload the
sim was launched with. `validation_test.py` is the earlier version, kept as a
record only - it turns with the historical open-loop crest turn, which
displaces the chassis sideways on curved worlds in a way the EKF cannot see, so
its curved-world results are unconfirmed.

A `run_*.sh` driver sweeps cells and writes a `*_full.log` summary beside a
`*_logs/` directory holding per-cell launch and result logs.

| driver | summary | per-cell logs |
|---|---|---|
| `run_matrix.sh` | `matrix_full.log` | `matrix_logs/` |
| `run_matrix_ekf.sh` | `matrix_ekf_groundtruth_full.log` | `matrix_ekf_groundtruth_logs/` |
| `run_matrix_ekf_crosstrackfix.sh` | `matrix_ekf_crosstrackfix_full.log` | `matrix_ekf_crosstrackfix_logs/` |
| `run_matrix_regression_cleanhost.sh` | `matrix_regression_cleanhost_full.log` | `matrix_regression_cleanhost_logs/` |
| `run_regression_newdetector.sh` | `matrix_regression_newdetector_full.log` | `matrix_regression_newdetector_logs/` |
| `run_regression_scoped.sh` | `matrix_regression_scoped_full.log` | `matrix_regression_scoped_logs/`, `curved_unloaded_scoped_logs/` |
| `run_cell_repeat_curved_unloaded.sh` | - | `curved_unloaded_repeat_logs/` |
| `run_causal_arms.sh` | `curved_unloaded_causal_arms_analysis.txt` | `curved_unloaded_pause_logs/` |
| `run_closing_samples.sh` | `closing_samples_analysis.txt` | `cell_curved_mu045_*_scoped_logs/`, `curved_unloaded_scoped2_logs/` |

`matrix_corrected_logs/` and `matrix_corrected_full.log` predate the current
drivers and have no script in the tree.

## Investigations

Open, or still the current answer:

| | |
|---|---|
| `slip_rate/` | What actually costs the real-time factor, and who it belongs to |
| `halt_attribution/` | Which trigger explains each HALT, and what the CSV cannot show ([#32](https://github.com/skunal3318/Ramp-Autonomy/issues/32)) |
| `slip_patch/` | Testing the descent brake against real slip ([#28](https://github.com/skunal3318/Ramp-Autonomy/issues/28)) |
| `load_transfer/` | Whether the simulator reproduces braking load transfer ([#25](https://github.com/skunal3318/Ramp-Autonomy/issues/25)) |

Root-caused and fixed:

| | |
|---|---|
| `path_structural/` | The curved-world descent, final structural experiment |
| `crosstrack_diagnosis/` | Earlier cross-track work, superseded by `path_structural/` - read that first |
| `crest_freeze/` | The loaded robot's "cannot cross the crest" freeze |
| `fsm_multiramp/` | Multi-ramp state machine: root cause, fix, live verification |
| `halt_loop/` | The HALT/recovery self-reinforcement loop |
| `rtf_variance/` | What the real-time factor actually is over ten runs per world, and what the variance is not ([#36](https://github.com/skunal3318/Ramp-Autonomy/issues/36)) |
| `ekf_validation/` | EKF fusion against ground truth |
| `construction_site_descent/` | Descent and turnaround on `construction_site.sdf` |
| `delivery/` | Detach mechanism decision, and its real-time factor dry run |
| `perception_regression/` | Perception re-checks after the ramp-geometry fix |
| `corner_mount/` | LiDAR corner-mount relocation and re-calibration |
| `lidar_mount_fix/` | The floating-LiDAR visual bug |
| `payload_chute/` | Payload dispatch redesign to a side-mounted chute |
| `mesh_swap/` | Chassis mesh swap, verified cosmetic only |

## Directories without a README

Working data, kept for traceability. The script beside the data is the
description.

| | |
|---|---|
| `harness/` | The guard itself, plus two superseded copies |
| `stall_detector_control/` | Motion stall detector: injector, session runner, event analysis |
| `cmd_vel_watchdog/` | Watchdog A/B and stuck-reconfiguration results |
| `floor2/` | Floor 2 layout and clearance checks for the construction site |
| `curved_descent_diagnosis/` | Ground-truth timeline for one curved descent |
| `loaded_payload_diagnosis/` | Pose and wheel-margin traces from the loaded climb |
| `obstacle_lidar/` | One note on obstacle visibility to the LiDARs |
| `curved_unloaded_*_logs/` | Cell repeats and detector comparisons on the curved unloaded case |

Top-level `analyze_*.py` and `compare_detectors_curved_unloaded.py` read those
log sets and write the `*_analysis.txt` and `*_stats.txt` files beside them.
