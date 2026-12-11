#!/usr/bin/env bash
# One invocation runs all dynamic solver, geometry, and Isaac stages.
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=src:scripts OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export V61_OUTPUT=${V61_OUTPUT:-results/v61}
out=$V61_OUTPUT
planning=envs/planning/bin/python
geometry=envs/geometry/bin/python
isaac=${ISAAC_PYTHON:-/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh}
read -r -a gpus <<<"${V61_PLAN_GPUS:-0 1 2 3 1 2}"
"$geometry" scripts/v61_replay.py prepare
exec 8>"$out/.pipeline.lock"
flock -n 8
pids=()
stop_own_jobs() {
  for pid in "${pids[@]}"; do
    kill -TERM -- "-$pid" 2>/dev/null || true
  done
}
trap stop_own_jobs EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start() {
  local name=$1
  shift
  setsid "$@" >>"$out/$name.log" 2>&1 </dev/null &
  pids+=("$!")
}
for shard in 0 1 2 3 4 5; do
  if [[ ! -f "$out/planner_$shard.json" ]]; then
    start "planner_$shard" env CUDA_VISIBLE_DEVICES="${gpus[shard % ${#gpus[@]}]}" "$planning" -u scripts/v61_plan.py \
      --shard "$shard" --shards 6
  fi
done
if [[ ! -f "$out/audit_done.json" ]]; then
  start audit "$geometry" -u scripts/v61_audit.py --workers "${V61_AUDIT_WORKERS:-23}"
fi
if [[ ! -f "$out/process_done.json" ]]; then
  start process "$geometry" -u scripts/v61_process.py --jobs "${V61_PROCESS_JOBS:-4}" --threads "${V61_PROCESS_THREADS:-6}"
fi
if [[ ! -f "$out/profile_repair_done.json" ]]; then
  start profile_repair env CUDA_VISIBLE_DEVICES="${gpus[0]}" "$planning" -u scripts/v61_profile_repair.py
fi
start dispatch "$geometry" -u scripts/v61_replay.py dispatch
if [[ ! -f "$out/isaac/session/completed.json" ]]; then
  start isaac env CUDA_VISIBLE_DEVICES="${V61_ISAAC_GPU:-0}" ACCEPT_EULA=Y PRIVACY_CONSENT=Y "$isaac" \
    scripts/v55_isaac.py --queue "$out/replay_queue.json" --session "$out/isaac/session"
fi
while (("${#pids[@]}")); do
  active=()
  for pid in "${pids[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      active+=("$pid")
    elif ! wait "$pid"; then
      printf 'A stage failed. Logs and the latest committed tasks are in %s.\n' "$out" >&2
      exit 1
    fi
  done
  pids=("${active[@]}")
  if (("${#pids[@]}")); then sleep 1; fi
done
"$geometry" scripts/v61_replay.py summarize
