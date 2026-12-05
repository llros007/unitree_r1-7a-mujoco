#!/usr/bin/env bash
set -euo pipefail

task_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Extra CLI arguments override these defaults through real_keyboard.py.
exec "${PYTHON:-$task_dir/.venv/bin/python}" "$task_dir/real_keyboard.py" \
  --mode sync --hardware \
  --port "${ARM_PORT:-/dev/ttyUSB0}" \
  --calib "$task_dir/r1-7a_sdk/config/joint_calib.txt" \
  --motor-config "$task_dir/motor_config.real_tuned_all.json" \
  --leader-port "${LEADER_PORT:-/dev/serial/by-id/usb-1a86_USB_Single_Serial_5AB9065350-if00}" \
  --leader-python "${LEADER_PYTHON:-$HOME/workspace/lerobot/lerobot/.venv/bin/python}" \
  --leader-calib "${LEADER_CALIB:-$HOME/.cache/huggingface/lerobot/calibration/teleoperators/so_leader/so101_5AB9065350_recal.json}" \
  --leader-mapping absolute --joint-speed 60 \
  "$@"
