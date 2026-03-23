#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT_DIR"

CONFIG_FILE="config.yaml"
if [[ ! -f "$CONFIG_FILE" ]]; then
  CONFIG_FILE="config.yml"
fi

if [[ ! -f "$CONFIG_FILE" ]]; then
  echo "[RMultipleCarsDance] config file not found: config.yaml or config.yml" >&2
  exit 1
fi

# Read YAML values (supports both naming variants):
# - camera_index or camera
# - ap_port or port
CAMERA_ID="$(
  awk -F': *' '
    $1 ~ /^(camera_index|camera)$/ { gsub(/"/, "", $2); print $2; exit }
  ' "$CONFIG_FILE"
)"

PORT="$(
  awk -F': *' '
    $1 ~ /^(ap_port|port)$/ { gsub(/"/, "", $2); print $2; exit }
  ' "$CONFIG_FILE"
)"

if [[ -z "${CAMERA_ID}" ]]; then
  echo "[RMultipleCarsDance] camera id not found in ${CONFIG_FILE} (need camera_index/camera)" >&2
  exit 1
fi

if [[ -z "${PORT}" ]]; then
  echo "[RMultipleCarsDance] port not found in ${CONFIG_FILE} (need ap_port/port)" >&2
  exit 1
fi

echo "[RMultipleCarsDance] camera_id=${CAMERA_ID}, port=${PORT}"

python "$ROOT_DIR/microMVP_refine/qt_gui.py" --camera_id "$CAMERA_ID" --port "$PORT"

