#!/bin/bash
# Paired descent across the slip patch: brake on, then brake off.
# Issue #28. Everything but descent_brake_node is held constant.
#
# Usage: RAMP_WS=/path/to/ws ./run_pair.sh [outdir]
set -o pipefail
WS=${RAMP_WS:?set RAMP_WS to the workspace root}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT=${1:-$HERE/results}
mkdir -p "$OUT"

WORLD_ARG=slippatch_TESTONLY
WORLD_SDF=ramp_world_${WORLD_ARG}.sdf
GZ_WORLD=ramp_world_sharp          # the generated file keeps the base world's own <world name>

# Spawn on the exit platform at the top of the ramp, not at the gate:
# zone_c_exit's surface is z=1.10, and the gate spawn sits 0.13 above its slab.
SPAWN_X=9.0
SPAWN_Z=1.23

source /opt/ros/jazzy/setup.bash
cd "$WS"
source install/setup.bash

# The world is generated into src/; the launch resolves from install/share,
# which holds copies rather than symlinks.
cp "$WS/src/ramp_autonomy_gazebo/worlds/$WORLD_SDF" \
   "$WS/install/ramp_autonomy_gazebo/share/ramp_autonomy_gazebo/worlds/$WORLD_SDF" || exit 1

kill_stale() {
  ps aux | grep -E "gz sim|nav2_|ramp_autonomy|robot_state_publisher|parameter_bridge|ekf_node" \
    | grep -v grep | awk '{print $2}' | xargs -r kill -9
  sleep 3
}

run_one() {
  local label=$1 kill_brake=$2
  echo "=================================================="
  echo "RUN: $label   (descent_brake killed: $kill_brake)"
  echo "=================================================="
  kill_stale
  setsid nohup ros2 launch ramp_autonomy_bringup ramp_autonomy_bringup.launch.py \
      world:=$WORLD_ARG headless:=true spawn_x:=$SPAWN_X spawn_z:=$SPAWN_Z \
      > "$OUT/${label}_launch.log" 2>&1 < /dev/null &
  disown
  sleep 28
  local status
  status=$(ros2 lifecycle get /controller_server 2>&1)
  echo "controller_server: $status"
  if [[ "$status" != *"active"* ]]; then
    echo "ABORTED: controller_server never came up"
    kill_stale
    return 1
  fi
  if [[ "$kill_brake" == "yes" ]]; then
    pkill -f "[d]escent_brake_node" && echo "descent_brake_node killed"
    sleep 2
  fi
  timeout 300 python3 "$HERE/descent_run.py" "$label" "$OUT/$label" "$GZ_WORLD" \
      2>&1 | tee "$OUT/${label}_result.log"
  echo "exit: $?"
  kill_stale
}

run_one brake_on  no
run_one brake_off yes

echo
echo "=== pair summary ==="
python3 - "$OUT" <<'EOF'
import json, sys, pathlib
out = pathlib.Path(sys.argv[1])
rows = []
for name in ('brake_on', 'brake_off'):
    p = out / f'{name}.json'
    if p.exists():
        rows.append(json.load(p.open()))
if not rows:
    sys.exit('no results')
keys = ('traverse_s', 'max_slip_descent', 'halts', 'stall_latches', 'max_abs_gz_y')
print(f'  {"":<18}' + ''.join(f'{r["label"]:>14}' for r in rows))
for k in keys:
    print(f'  {k:<18}' + ''.join(f'{str(r.get(k)):>14}' for r in rows))
for r in rows:
    h = r.get('health') or {}
    print(f'  {r["label"]}: guard rtf {r.get("guard",{}).get("rtf")}, '
          f'health min_rtf {h.get("min_rtf")}, starved {h.get("starved")}, '
          f'why {r.get("why")}')
EOF
