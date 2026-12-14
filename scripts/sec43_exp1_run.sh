#!/usr/bin/env bash
# Only the zero-update model is evaluated. All training and V3 inputs are read-only.
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH=src:scripts OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_NUM_THREADS=1
export CUDA_VISIBLE_DEVICES="${CUDA_VISIBLE_DEVICES:-3}"
out=results/sec43_exp1
py=envs/planning/bin/python
mkdir -p "$out"
exec 9>"$out/.lock"
flock -n 9
"$py" - <<'PY'
from sec43_experiment import INIT, WEIGHTS, OLD, ROOT, read, sha
a = read(INIT/"weights_manifest.json")
b = read(WEIGHTS/"weights_manifest.json")
cfg = read(OLD/"config.json")
assert a["seed"] == a["steps"] == a["training_examples_seen"] == 0
assert a["network"] == b["network"] and a["two_initializations_identical"]
assert sha(INIT/"best_weights.pkl") == a["weights_sha256"] != b["weights_sha256"]
assert sha(WEIGHTS/"best_weights.pkl") == b["weights_sha256"] == cfg["weights_sha256"]
assert sha(ROOT/"scripts/evaluate_ikflow.py") == cfg["source_hash"]
assert sha(ROOT/cfg["test_data"]) == cfg["dataset_sha256"]
print("Verified step-zero manifest, architecture, weight files, test data, evaluator.")
PY
if [[ ! -e "$out/untrained" ]]; then
    date -Is
    nvidia-smi -i "$CUDA_VISIBLE_DEVICES" --query-gpu=index,name,memory.free,utilization.gpu --format=csv
    "$py" -u scripts/evaluate_ikflow.py \
        --urdf assets/assumption_robot/robot.urdf \
        --checkpoint-root results/sec43_ikflow/seed0_init \
        --test-data results/v3/fresh_fk_confirmation_20261129.npz \
        --uniform-reference results/v3/fresh_evaluation_fast/v2_20k \
        --count 1000 --ks 1 10 175 --steps 15 --refinement-batch-size 4096 \
        --seed 20261127 --clamp-inset 1e-6 --output-root "$out/untrained" \
        > "$out/evaluate.log" 2>&1
    date -Is
fi
test -f "$out/untrained/metrics.json"
echo "Untrained evaluation available. Numerical and Ours are from V3."
