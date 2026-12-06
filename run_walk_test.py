"""Read-only walk vibration capture; one CSV, no motion interface.

Vision Y/Z are displacements from RetryC's initial reference marker, in um.
RMS is computed after subtracting each axis mean. host_s is elapsed host
frame-receipt time; RTDE values are the latest reads for that frame.
"""

import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import re
import sys
import time

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))

COLUMNS = (
    "host_s", "frame_id", "vision_valid", "vis_y_um", "vis_z_um",
    "rtde_y_mm", "rtde_z_mm", "tcp_vy_mm_s", "tcp_vz_mm_s",
)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--label", required=True, help="e.g. near_robot / near_camera")
    parser.add_argument("--duration", type=float, default=30.0, help="seconds (default: 30)")
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.label):
        parser.error("--label must contain only letters, digits, '_' or '-'")
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("--duration must be finite and greater than zero")

    import numpy as np
    from rtde_receive import RTDEReceiveInterface
    from h_group.vision_backend.tracker import RetryC, old, oldconfig

    config = read_json(ROOT / "configs/h_yz_config.json")
    site = read_json(ROOT / config["site_file"])
    selected = read_json(ROOT / "calibrations/selected.json")
    calibration_path = ROOT / selected["path"]
    calibration = read_json(calibration_path)
    if (calibration.get("plane") != "YZ" or calibration.get("base_axes") != ["Y", "Z"]
            or calibration.get("model") != "G" or not calibration.get("valid")
            or calibration.get("kind") != "field" or calibration.get("synthetic")):
        raise ValueError("Selected calibration must be a valid measured YZ field G model")
    g = np.asarray(calibration["G_visual_rows_robot_columns"], dtype=float)
    mm_per_pixel = float(calibration["visual_mm_per_pixel"])
    if g.shape != (2, 2) or not np.isfinite(g).all() or not math.isfinite(mm_per_pixel) or mm_per_pixel <= 0:
        raise ValueError("Invalid G matrix or saved pixel scale")
    pixel_to_base_um = np.linalg.inv(g) * mm_per_pixel * 1000.0

    camera_config = site["camera"]
    oldconfig.HIK_CAMERA_SERIAL = camera_config["serial"]
    oldconfig.HIK_MVS_IMPORT_PATH = camera_config["mvs_import_path"]
    oldconfig.HIK_EXPOSURE_US = camera_config["exposure_us"]
    oldconfig.HIK_GAIN = camera_config["gain"]
    oldconfig.HIK_FRAME_TIMEOUT_MS = camera_config["frame_timeout_ms"]
    tracker = RetryC()
    tracker.coordinate_settings = calibration.get("image_settings", {})
    tracker.planar_mapping = True
    reference_px = None

    output_dir = ROOT / "results/hardware/walk_vibration_tests"
    output_dir.mkdir(parents=True, exist_ok=True)
    output = output_dir / f"{datetime.now():%Y%m%d_%H%M%S_%f}_{args.label}.csv"
    source = old.HikCameraSource()
    receive = None
    samples = []
    frames = 0
    try:
        receive = RTDEReceiveInterface(
            site["robot"]["ip"], float(site["robot"].get("rtde_record_hz", 125.0))
        )
        source.__enter__()
        with output.open("x", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(COLUMNS)
            print(f"Calibration: {calibration_path}")
            print(f"CSV: {output}")
            start_ns = time.perf_counter_ns()
            packets = iter(source)
            while (time.perf_counter_ns() - start_ns) / 1e9 < args.duration:
                packet = next(packets)
                host_s = (packet.host_ns - start_ns) / 1e9
                if host_s >= args.duration:
                    break
                # Read the latest TCP values before doing vision processing.
                pose = receive.getActualTCPPose()
                speed = receive.getActualTCPSpeed()
                resolution = tracker.coordinate_settings.get("resolution_wh")
                if resolution and [packet.frame.shape[1], packet.frame.shape[0]] != resolution:
                    raise ValueError("Frame resolution differs from selected calibration")
                result = tracker.process(packet.frame, packet.host_ns / 1e9)
                yz = np.full(2, np.nan)
                if result.get("valid"):
                    marker = np.asarray(result.get("marker_px"), dtype=float)
                    reference = np.asarray(result.get("reference_marker_px"), dtype=float)
                    if marker.shape == (2,) and reference.shape == (2,) and np.isfinite([marker, reference]).all():
                        if reference_px is None:
                            reference_px = reference.copy()
                        yz = pixel_to_base_um @ (marker - reference_px)
                valid = bool(np.isfinite(yz).all())
                writer.writerow((
                    host_s, packet.frame_id, int(valid),
                    float(yz[0]) if valid else "", float(yz[1]) if valid else "",
                    float(pose[1]) * 1000.0, float(pose[2]) * 1000.0,
                    float(speed[1]) * 1000.0, float(speed[2]) * 1000.0,
                ))
                frames += 1
                if valid:
                    samples.append(yz.copy())
    except KeyboardInterrupt:
        print("\nCapture interrupted.")
    finally:
        try:
            source.close()  # Also releases a partially opened camera.
        finally:
            try:
                if receive is not None:
                    receive.disconnect()
            finally:
                print(f"Valid frames: {len(samples)}/{frames}")
                rms = ptp = np.full(2, np.nan)
                if samples:
                    values = np.asarray(samples)
                    rms = np.sqrt(np.mean((values - values.mean(axis=0)) ** 2, axis=0))
                    ptp = np.ptp(values, axis=0)
                print(f"Vision Y: RMS (mean removed)={rms[0]:.6f} um, peak-to-peak={ptp[0]:.6f} um")
                print(f"Vision Z: RMS (mean removed)={rms[1]:.6f} um, peak-to-peak={ptp[1]:.6f} um")


if __name__ == "__main__":
    main()
