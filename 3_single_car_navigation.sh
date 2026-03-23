#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
config_path="${script_dir}/config.yaml"

if [[ ! -f "$config_path" ]]; then
  echo "Error: config.yaml not found at: $config_path" >&2
  exit 1
fi

camera_index="$(awk -F': ' '/^camera_index:/{print $2}' "$config_path" || true)"
ap_port="$(awk -F': ' '/^ap_port:/{print $2}' "$config_path" || true)"

if [[ -z "${camera_index:-}" ]]; then
  echo "Error: cannot read camera_index from $config_path" >&2
  exit 1
fi
if [[ -z "${ap_port:-}" ]]; then
  echo "Error: cannot read ap_port from $config_path" >&2
  exit 1
fi

exec python "${script_dir}/micromvp_v4/examples/test_new_real_push.py" \
  --camera "$camera_index" \
  --serial-port "$ap_port"
