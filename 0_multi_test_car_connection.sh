#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 <car_id> [car_id ...]" >&2
  echo "Example: $0 1 2 3 4 5" >&2
  echo "Example: $0 1,2,3,4,5" >&2
  exit 1
fi

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
config_path="$script_dir/config.yaml"
ap_port="$(awk -F': ' '/^ap_port:/{print $2}' "$config_path" || true)"
if [[ -z "${ap_port:-}" ]]; then
  echo "Error: cannot read ap_port from $config_path" >&2
  exit 1
fi

export MULTI_TEST_AP_PORT="$ap_port"

exec python - "$@" <<'PY'
#!/usr/bin/env python3
from __future__ import annotations

import argparse
import os
import time

import serial  # type: ignore[import-not-found]


HDR0 = 0xAA
HDR1 = 0x55
PAYLOAD_LEN = 32
CARS_PER_LEVEL = 10
FULL_THRUST = 127
RUN_THRUST = 0.3 * FULL_THRUST


def encode_thrust(thrust: int | float) -> int:
    mag = min(abs(int(thrust)), 127)
    if thrust < 0:
        return 0x80 | mag
    return mag


def level_and_slots(car_id: int) -> tuple[int, int, int]:
    if car_id <= 0:
        raise ValueError("car_id must be >= 1")

    level = (car_id - 1) // CARS_PER_LEVEL
    car_index = car_id - level * CARS_PER_LEVEL
    right_pos = 3 * car_index
    left_pos = right_pos - 1

    if not (0 <= left_pos < PAYLOAD_LEN and 0 <= right_pos < PAYLOAD_LEN):
        raise ValueError(f"car_id={car_id} maps out of payload range")

    return level, left_pos, right_pos


def build_frame(level: int, payload: bytes | bytearray) -> bytes:
    if len(payload) != PAYLOAD_LEN:
        raise ValueError("payload length must be 32 bytes")

    frame = bytearray()
    frame.append(HDR0)
    frame.append(HDR1)
    frame.append(level & 0xFF)
    frame.append(PAYLOAD_LEN)
    frame.extend(payload)

    checksum = 0
    checksum ^= level & 0xFF
    checksum ^= PAYLOAD_LEN
    for value in payload:
        checksum ^= value
    frame.append(checksum & 0xFF)
    return bytes(frame)


def build_cmd_frames(
    car_ids: list[int],
    left_thrust: int | float,
    right_thrust: int | float,
) -> dict[int, bytes]:
    payloads: dict[int, bytearray] = {}

    left_value = encode_thrust(left_thrust)
    right_value = encode_thrust(right_thrust)

    for car_id in car_ids:
        level, left_pos, right_pos = level_and_slots(car_id)
        payload = payloads.setdefault(level, bytearray(PAYLOAD_LEN))
        payload[left_pos] = left_value
        payload[right_pos] = right_value

    return {
        level: build_frame(level, payload)
        for level, payload in payloads.items()
    }


def hold_command(
    ser: serial.Serial,
    car_ids: list[int],
    left_thrust: int | float,
    right_thrust: int | float,
    duration_s: float,
    hz: float,
) -> None:
    dt = 1.0 / hz
    t_end = time.time() + duration_s
    frames = build_cmd_frames(car_ids, left_thrust, right_thrust)

    while time.time() < t_end:
        for level in sorted(frames):
            ser.write(frames[level])
        time.sleep(dt)


def parse_car_ids(raw_values: list[str]) -> list[int]:
    parsed: list[int] = []
    seen: set[int] = set()

    for raw in raw_values:
        for piece in raw.split(","):
            piece = piece.strip()
            if not piece:
                continue
            if not piece.isdigit():
                raise argparse.ArgumentTypeError(
                    f"invalid car id '{piece}', expected positive integers"
                )
            car_id = int(piece)
            if car_id <= 0:
                raise argparse.ArgumentTypeError("car ids must be >= 1")
            if car_id not in seen:
                parsed.append(car_id)
                seen.add(car_id)

    if not parsed:
        raise argparse.ArgumentTypeError("at least one car id is required")
    return parsed


def main() -> int:
    default_port = os.environ.get("MULTI_TEST_AP_PORT", "/dev/tty.usbmodem31301")

    ap = argparse.ArgumentParser(
        prog="0-multi-test-car-connection.sh",
        description="Serial packet test for Xiao AP: control multiple cars together"
    )
    ap.add_argument(
        "car_ids",
        nargs="+",
        help="car ids, e.g. '1 2 3 4 5' or '1,2,3,4,5'",
    )
    ap.add_argument("--port", default=default_port, help="serial port path")
    ap.add_argument("--baud", type=int, default=115200, help="serial baud rate")
    ap.add_argument("--hz", type=float, default=30.0, help="send rate while holding command")
    ap.add_argument("--left-seconds", type=float, default=3.0, help="left spin duration per cycle")
    ap.add_argument("--right-seconds", type=float, default=3.0, help="right spin duration per cycle")
    args = ap.parse_args()

    try:
        car_ids = parse_car_ids(args.car_ids)
    except argparse.ArgumentTypeError as exc:
        ap.error(str(exc))

    print(
        f"[test] open serial {args.port} @ {args.baud}, "
        f"car_ids={car_ids}, hz={args.hz}"
    )

    with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
        time.sleep(0.2)
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        hold_command(ser, car_ids, 0, 0, duration_s=0.2, hz=args.hz)

        print("[test] running infinite cycle for multiple cars: LEFT then RIGHT (Ctrl+C to stop)")
        cycle = 0
        try:
            while True:
                cycle += 1
                print(f"[test] cycle={cycle} LEFT {args.left_seconds:.2f}s ids={car_ids}")
                hold_command(
                    ser,
                    car_ids,
                    left_thrust=-RUN_THRUST,
                    right_thrust=+RUN_THRUST,
                    duration_s=args.left_seconds,
                    hz=args.hz,
                )

                print(f"[test] cycle={cycle} RIGHT {args.right_seconds:.2f}s ids={car_ids}")
                hold_command(
                    ser,
                    car_ids,
                    left_thrust=+RUN_THRUST,
                    right_thrust=-RUN_THRUST,
                    duration_s=args.right_seconds,
                    hz=args.hz,
                )

                print(f"[test] cycle={cycle} STOP 1s ids={car_ids}")
                hold_command(ser, car_ids, 0, 0, duration_s=1.0, hz=args.hz)
        except KeyboardInterrupt:
            print("\n[test] Ctrl+C received, sending STOP...")
        finally:
            hold_command(ser, car_ids, 0, 0, duration_s=0.4, hz=args.hz)

    print("[test] done")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
PY
