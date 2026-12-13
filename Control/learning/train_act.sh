#!/usr/bin/env bash
# Train a LeRobot ACT imitation-learning policy natively on Apple Silicon (M4 Pro MPS)
# using episodes recorded from Control/sim/teleop_record.py (MuJoCo + compiled C++17 firmware).
set -euo pipefail

REPO_ROOT="$(git rev-parse --show-toplevel)"
LEROBOT_TRAIN="${REPO_ROOT}/.armothy-runtime/venv/bin/lerobot-train"
if [[ ! -x "${LEROBOT_TRAIN}" ]]; then
  echo "ERROR: Missing ${LEROBOT_TRAIN}. Run: python3.12 plugins/armothy/install.py" >&2
  exit 1
fi

DATASET_ROOT="${1:-datasets/armothy_workbench}"
REPO_ID="${2:-local/armothy_workbench}"
OUT_DIR="${3:-outputs/train/act_armothy_mps}"
STEPS="${4:-200}"

echo "Training LeRobot ACT on Apple Silicon MPS..."
echo "  Dataset : ${DATASET_ROOT} (${REPO_ID})"
echo "  Output  : ${OUT_DIR}"
echo "  Steps   : ${STEPS}"

"${LEROBOT_TRAIN}" \
  --policy.type=act \
  --policy.device=mps \
  --policy.push_to_hub=false \
  --dataset.repo_id="${REPO_ID}" \
  --dataset.root="${DATASET_ROOT}" \
  --output_dir="${OUT_DIR}" \
  --steps="${STEPS}" \
  --batch_size=4 \
  --num_workers=0
