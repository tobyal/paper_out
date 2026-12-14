#!/usr/bin/env bash
# Reuse V3 numerical and trained runs and V6 E1. Only new weights enter trial().
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=src:scripts OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
out=results/sec43_ikflow
py=envs/planning/bin/python
read -ra gpu <<<"${SECTION43_GPUS:-0 1 2 3}"
export CUDA_VISIBLE_DEVICES="${SECTION43_FK_GPU:-${gpu[0]}}"
mkdir -p "$out"
exec 9>"$out/.lock"
flock -n 9
snapshot() {
    nvidia-smi --query-gpu=timestamp,index,name,memory.free,utilization.gpu --format=csv
}
snapshot
if [[ ! -f "$out/seed0_init/weights_manifest.json" ]]; then
    "$py" -u scripts/sec43_experiment.py init > "$out/init.log" 2>&1
fi
if [[ ! -f "$out/fk/metrics.json" ]]; then
    echo "FK GPU $CUDA_VISIBLE_DEVICES"
    "$py" -u scripts/evaluate_ikflow.py --urdf assets/assumption_robot/robot.urdf \
      --checkpoint-root "$out/seed0_init" --output-root "$out/fk" --count 1000 \
      --ks 1 10 175 --steps 15 --refinement-batch-size 4096 --seed 20261127 \
      --test-data results/v3/fresh_fk_confirmation_20261129.npz --clamp-inset 1e-6 \
      --uniform-reference results/v3/fresh_evaluation_fast/v2_20k > "$out/fk.log" 2>&1
fi
for phase in pilot extend; do
    date -Is
    snapshot
    echo "$phase GPUs ${gpu[*]}"
    pids=()
    for shard in 0 1 2 3; do
        CUDA_VISIBLE_DEVICES="${gpu[shard % ${#gpu[@]}]}" "$py" -u scripts/sec43_experiment.py "$phase" \
          --shard "$shard" --shards 4 >> "$out/${phase}_$shard.log" 2>&1 &
        pids+=("$!")
    done
    failure=0
    for pid in "${pids[@]}"; do wait "$pid" || failure=1; done
    if [[ "$failure" != 0 ]]; then exit 1; fi
    "$py" -c "from sec43_experiment import gate; gate('$phase')"
done
snapshot
date -Is
