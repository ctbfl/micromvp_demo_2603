"""
Standalone workspace setup for NewRealPushEnv.

This process has exactly one source of truth for progress and completion:
the observer itself.

- Observer decides the current phase / progress.
- Observer decides when workspace is ready (locked).
- This script only renders preview, waits, and serializes the result.
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import os
import time

from micromvp.env import v3_config, v4_config
from micromvp.env.new_real_push_env.observer import ArucoObserver, ObserverConfig


def _workspace_to_json(observer: ArucoObserver) -> dict:
    ws = observer.get_workspace_estimate()
    return {
        "workspace": {
            "ready": ws.ready,
            "width_cm": ws.width_cm,
            "height_cm": ws.height_cm,
            "origin_cam_m": list(ws.origin_cam_m),
            "x_axis_cam": list(ws.x_axis_cam),
            "y_axis_cam": list(ws.y_axis_cam),
            "normal_cam": list(ws.normal_cam),
            "timestamp": ws.timestamp,
        },
        "car_id_list": observer.get_detected_car_ids(),
        "saved_at": time.time(),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Setup workspace for NewRealPushEnv")
    parser.add_argument("--car-version", type=int, default=4, choices=[3, 4])
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--warmup", type=int, default=30)
    parser.add_argument("--timeout", type=float, default=15.0)
    parser.add_argument("--output", type=str, required=True)
    parser.add_argument("--no-preview", action="store_true", default=False)
    args = parser.parse_args()

    base_config = v4_config if args.car_version == 4 else v3_config
    config = dataclasses.replace(
        base_config,
        camera_device=args.camera,
        warmup_frames=args.warmup,
        no_preview=args.no_preview,
    )

    observer = ArucoObserver(
        ObserverConfig(
            camera_device=config.camera_device,
            resolution=config.camera_resolution,
            fps=config.camera_fps,
            undistort=config.undistort,
            calibration_file=config.calibration_file,
            car_dict=config.car_dict,
            obstacle_dict=config.obstacle_dict,
            car_marker_size_mm=config.car_marker_size_mm,
            car_marker_height_cm=config.car_marker_height_cm,
            obstacle_marker_size_mm=config.obstacle_marker_size_mm,
            obstacle_marker_height_cm=config.obstacle_marker_height_cm,
            marker_center_to_wheel_center_offset_cm=config.marker_center_to_wheel_center_offset_cm,
            obstacle_marker_config_file=config.obstacle_marker_config_file,
            workspace_margin_cm=config.workspace_margin_cm,
            workspace_min_side_cm=config.workspace_min_side_cm,
            warmup_frames=config.warmup_frames,
            no_preview=config.no_preview,
            obstacle_detection_interval_sec=config.obstacle_detection_interval_sec,
        )
    )

    if not observer.start():
        print("[setup_workspace] Failed to start observer.")
        return 1

    try:
        print(f"[setup_workspace] Waiting for observer lock (timeout={args.timeout}s)...")
        t0 = time.time()
        last_log_t = 0.0

        while time.time() - t0 < args.timeout:
            observer.render()

            now = time.time()
            if now - last_log_t >= 0.5:
                last_log_t = now
                state = observer.get_workspace_lock_state()
                cur, total = observer.get_workspace_lock_progress()
                ws = observer.get_workspace_estimate()
                if ws.ready:
                    print(
                        "[setup_workspace] "
                        f"state={state} progress={cur}/{total} "
                        f"size={ws.width_cm:.1f} x {ws.height_cm:.1f} cm"
                    )
                else:
                    print(
                        "[setup_workspace] "
                        f"state={state} progress={cur}/{total} waiting for ready candidate"
                    )

            if observer.is_workspace_ready():
                payload = _workspace_to_json(observer)
                os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
                with open(args.output, "w", encoding="utf-8") as f:
                    json.dump(payload, f, indent=2)
                ws = payload["workspace"]
                print(
                    "[setup_workspace] Locked workspace "
                    f"{ws['width_cm']:.1f} x {ws['height_cm']:.1f} cm "
                    f"saved to {args.output}"
                )
                return 0

            time.sleep(0.03)

        print("[setup_workspace] Timed out before observer lock.")
        return 2
    finally:
        observer.stop()


if __name__ == "__main__":
    raise SystemExit(main())
