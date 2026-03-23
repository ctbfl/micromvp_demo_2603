#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 <car_id>" >&2
  exit 1
fi

car_id="$1"
if [[ ! "$car_id" =~ ^[0-9]+$ ]]; then
  echo "Error: car_id must be a positive integer" >&2
  exit 1
fi

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

config_path="$script_dir/config.yaml"
ap_port="$(awk -F': ' '/^ap_port:/{print $2}' "$config_path" || true)"
if [[ -z "${ap_port:-}" ]]; then
  echo "Error: cannot read ap_port from $config_path" >&2
  exit 1
fi

exec python "$script_dir/micromvp_v4/tests/test_new_car_connection.py" "$car_id" --port "$ap_port"

