#!/usr/bin/env bash
# One headless Gazebo trial on the simulation domain. Use a fresh output directory.
set -eo pipefail
cd "$(dirname "$0")/.."
unset ZENOH_CONFIG_OVERRIDE ZENOH_SESSION_CONFIG_URI
source scripts/environment.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 COOP_GUI=false PYTHONUNBUFFERED=1
mode=${1:?control mode}; load=${2:?empty, carry or turn}; out=$(realpath -m "${3:?output directory}")
case "$mode" in open_loop|closed_loop|tangent|legacy) ;; *) exit 2;; esac
case "$load" in empty|carry|turn) ;; *) exit 2;; esac
mkdir -p "$(dirname "$out")"
mkdir -p "$HOME/impedance_logs"
dc=(docker compose -p carry1215 -f "$PWD/docker/compose.yaml" -f "$PWD/docker/compare.yaml")
exec 9>/tmp/carry1215.trial.lock
flock -n 9 || exit 3
if [[ -n "$("${dc[@]}" ps -q)" ]] || pgrep -x rmw_zenohd >/dev/null; then
  echo 'Active simulator or Zenoh router, refusing to share domain'; exit 3
fi
mkdir "$out"
pids=()
cleanup(){
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  sleep 1
  for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
  "${dc[@]}" logs --tail 60 >"$out/docker.log" 2>&1 || true
  "${dc[@]}" down -t 4 >"$out/down.log" 2>&1 || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
printf '%s %s\n' "$mode" "$load" >"$out/case.txt"
"${dc[@]}" up -d --no-build >"$out/up.log" 2>&1
spawn(){
  local name=$1; shift
  setsid env --default-signal=INT "$@" 9>&- >"$out/$name.log" 2>&1 &
  pids+=($!)
}
cd mingi_control
if [[ $load == turn ]]; then set -- "$@" params:="$PWD/../src/coop_carry_bringup/config/base_rotation.yaml"; fi
if [[ $mode == legacy ]]; then
  spawn base ros2 run coop_carry_bringup base_move_node --ros-args -p align_mode:=steering -p start_floor:=true
else
  spawn base ros2 launch coop_carry_bringup base_move.launch.py control_mode:="$mode" trace_path:="$out/control.csv" "${@:4}"
fi
if [[ $load == carry ]]; then
  read -ra friction <<< "$(python3 - <<'PY'
import yaml
f = yaml.safe_load(open('../src/coop_carry_bringup/config/robots.yaml'))['joint_friction']
for side in 'rl':
    for tag,key in [('c','friction'),('b','damping')]:
        print('-p fric_'+tag+'_'+side+':='+str(f[side][key]).replace(' ',''),end=' ')
PY
)"
  for robot in robot1 robot2; do
    spawn "$robot" python3 impedance_node.py --ros-args -r __ns:=/"$robot" -p robot:="$robot" -p 'sides:=[r,l]' -p mode:=position -p log_dir:="$out" -p fric_ff:=true -p fric_src:=both "${friction[@]}"
  done
  spawn wrench python3 viz/hand_wrench_node.py --ros-args -p sample_path:="$out/samples.csv"
fi
sleep 13
ros2 run coop_carry_bringup robot_command --status >"$out/ready.log" 2>&1
for id in robot1 robot2; do
  grep -q "${id}_remote_swerve.*active" "$out/ready.log" || exit 4
done
if [[ $load == carry ]]; then
  timeout -k 10 1500 python3 grasp_sequence.py >"$out/grasp.log" 2>&1
  grep -q '완료: 임피던스' "$out/grasp.log"
fi
spawn record python3 stiffness/run/curve_rec.py "$out/run"
sleep 3
if [[ $load != carry ]]; then
  timeout 360 python3 base_error.py >"$out/run.log" 2>&1
  grep '상태:' "$out/run.log"
  grep -q '상태: DONE' "$out/run.log"
else
  timeout -k 10 2400 python3 transport_scenario.py --K_follower 40 40 837 --K_leader 531 180 837 >"$out/run.log" 2>&1 || rc=$?
  box=$(grep -o '/[^ ]*_carry_box.csv' "$out/run.log" | tail -1 || true)
  if [[ -f "$box" ]]; then
    cp "$box" "$out/run_box.csv"
    cp "${box%_box.csv}_events.csv" "$out/run_events.csv"
  fi
  grep '판정:' "$out/run.log" || true
  grep -q '— 성공' "$out/run.log" || exit 5
  exit "${rc:-0}"
fi
