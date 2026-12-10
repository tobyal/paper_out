#!/usr/bin/env bash
# Run the fixed V6 cohort, resuming from the per-task manifests.
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=src:scripts OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
out=results/v6
planning=envs/planning/bin/python
geometry=envs/geometry/bin/python
isaac=${ISAAC_PYTHON:-/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh}
lm_gpu=${V6_LM_GPU:-1}
read -r -a gpu <<<"${V6_E1_GPUS:-0 1 2 3}"
mkdir -p "$out"
exec 8>"$out/.pipeline.lock"
flock -n 8
pids=()
stop_own_jobs() {
  if (("${#pids[@]}")); then
    kill "${pids[@]}" 2>/dev/null || true
  fi
}
trap stop_own_jobs EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start() {
  local name=$1
  shift
  "$@" >>"$out/$name.log" 2>&1 < /dev/null &
  pids+=("$!")
}

"$geometry" scripts/v6_replay.py --prepare
for shard in 0 1 2 3; do
  if [[ ! -f "$out/e1_done_$shard.json" ]]; then
    start "e1_$shard" env CUDA_VISIBLE_DEVICES="${gpu[shard % ${#gpu[@]}]}" "$planning" -u scripts/v6_e1.py \
      --shard "$shard" --shards 4
  fi
done
if [[ ! -f "$out/e2_done.json" ]]; then
  read -r -a lm_devices <<<"${V6_E2_GPUS:-1 2 3}"
  for shard in 0 1 2; do
    start "e2_$shard" env CUDA_VISIBLE_DEVICES="${lm_devices[shard % ${#lm_devices[@]}]}" \
      "$planning" -u scripts/v6_e2.py --shard "$shard" --shards 3
  done
fi
for shard in 0 1 2 3 4; do
  if [[ ! -f "$out/e3_done_$shard.json" ]]; then
    start "e3_$shard" env CUDA_VISIBLE_DEVICES="$lm_gpu" "$planning" -u scripts/v6_e3.py --shard "$shard" --shards 5
  fi
done
if [[ ! -f "$out/audit_done.json" ]]; then
  start audit "$geometry" -u scripts/v6_audit.py --workers "${V6_AUDIT_WORKERS:-23}"
fi
if [[ ! -f "$out/e1_geometry_done.json" ]]; then
  start e1_geometry "$geometry" -u scripts/v6_e1_geometry.py --workers "${V6_E1_GEOMETRY_WORKERS:-12}"
fi
for shard in 0 1; do
  if [[ ! -f "$out/rescue_plan_done_$shard.json" ]]; then
    start "rescue_$shard" env CUDA_VISIBLE_DEVICES="$lm_gpu" "$planning" -u scripts/v6_rescue.py \
      --shard "$shard" --shards 2
  fi
done
if [[ ! -f "$out/rescue_done.json" ]]; then
  start rescue_audit "$geometry" -u scripts/v6_rescue_audit.py
fi
if [[ ! -f "$out/final_selection.json" ]]; then
  start dispatch "$geometry" -u scripts/v6_replay.py
fi
if [[ ! -f "$out/isaac/session/completed.json" ]]; then
  start isaac env CUDA_VISIBLE_DEVICES="${V6_ISAAC_GPU:-0}" ACCEPT_EULA=Y PRIVACY_CONSENT=Y \
    "$isaac" scripts/v55_isaac.py --queue "$out/replay_queue.json" --session "$out/isaac/session"
fi
if ! test -f "$out/tests.log" || ! grep -q '25 passed' "$out/tests.log"; then
  start tests env CUDA_VISIBLE_DEVICES="$lm_gpu" RUN_UPSTREAM_TESTS=1 "$planning" -m pytest tests -q
fi

while (("${#pids[@]}")); do
  remaining=()
  for pid in "${pids[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      remaining+=("$pid")
    elif ! wait "$pid"; then
      printf 'A V6 stage exited early. See %s/*.log for its traceback.\n' "$out" >&2
      exit 1
    fi
  done
  pids=("${remaining[@]}")
  if (("${#pids[@]}")); then sleep 1; fi
done
"$geometry" scripts/v6_results.py
"$geometry" scripts/v6_videos.py
