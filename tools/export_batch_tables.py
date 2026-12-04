#!/usr/bin/env python3
"""Read-only, standalone H1/H2 batch table export (Python 3.9+, numpy).

Usage: python export_batch_tables.py BATCH_A [BATCH_B ...] -o OUTPUT
No h_group/device/UI imports. Inputs are never written. See summary_for_ai.md
for units, denominators, window definitions and missing-data limitations.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import re
import statistics
from collections import defaultdict
from pathlib import Path

import numpy as np


FILES = ("vision_frames.csv", "robot_states.csv", "ticks.csv", "metrics.json",
         "capture_health.json", "stop_summary.json")
CHANNELS = ("y", "z", "normal", "resultant")
WINDOWS = ("static", "steady", "corner")
BASE = ["batch", "trial_id", "name", "angle_deg", "speed_mm_s", "accel_m_s2",
        "blend_r_mm", "scale", "status", "warning_count", "warnings"]
QUALITY = ["frame_count", "actual_fps", "dropped_ratio", "valid_frame_ratio",
           "max_frame_age_ms", "rtde_gap_count", "vision_row_count",
           "valid_processed_ratio", "valid_frame_denominator", "frame_count_source",
           "fps_source", "dropped_ratio_source"]
FEATURES = [f"{w}_{c}_{stat}_um" for w in WINDOWS for c in CHANNELS
            for stat in ("rms", "peak_abs")]
FEATURES += [f"{w}_error_velocity_{stat}_mm_s" for w in WINDOWS
             for stat in ("rms", "peak_abs")]
FEATURES += [f"{c}_{suffix}" for c in CHANNELS for suffix in
             ("corner_peak_to_steady_rms", "post_corner_fft_hz",
              "post_corner_fft_amplitude_um", "settling_s")]
FEATURES += ["contour_90_rms_mm", "contour_90_peak_mm"]
EXTRA = ["batch_dir", "trial_dir", "family", "plane", "direction", "data_origin",
         "loaded", "total_mass_kg", "added_mass_kg", "condition_key", "points_mm",
         "bands", "parameter_source", "corner_geometry_turn_deg", "reference_ids",
         "event_count", "events", "segments", "sample_counts", "metric_sources",
         "missing_files", "read_issues", "calculation_notes"]
FIELDS = BASE + QUALITY + FEATURES + EXTRA
NUMERIC = ["warning_count"] + QUALITY[:9] + FEATURES
GROUP = ["batch", "data_origin", "plane", "loaded", "total_mass_kg", "added_mass_kg",
         "condition_key", "angle_deg", "direction", "speed_mm_s", "accel_m_s2",
         "blend_r_mm", "scale"]


def number(value):
    if isinstance(value, bool):
        return None
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (ValueError, TypeError, OverflowError):
        return None


def truth(value):
    return str(value).lower() in ("true", "1")


def first(*values):
    return next((v for v in values if v is not None and v != ""), None)


def obj(value):
    return value if isinstance(value, dict) else {}


def array(value):
    return value if isinstance(value, list) else []


def packed(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False,
                      separators=(",", ":"))


def read_json(path, issues):
    try:
        with path.open(encoding="utf-8-sig") as stream:
            value = json.load(stream, parse_constant=lambda _: None)
        if isinstance(value, dict):
            return value
        issues.append(f"{path.name}: expected JSON object")
    except FileNotFoundError:
        pass
    except (OSError, ValueError, UnicodeError) as exc:
        issues.append(f"{path.name}: {type(exc).__name__}")
    return {}


def read_csv(path, issues):
    rows = []
    try:
        with path.open(encoding="utf-8-sig", newline="") as stream:
            for row in csv.DictReader(stream):
                rows.append({k: v for k, v in row.items() if k is not None})
    except FileNotFoundError:
        pass
    except (OSError, ValueError, UnicodeError, csv.Error) as exc:
        issues.append(f"{path.name}: {type(exc).__name__}; retained {len(rows)} rows")
    return rows


def stamp(row, *keys):
    v = first(*(number(row.get(k)) for k in keys))
    return v / 1e9 if v is not None else None


def stats(values):
    values = [v for v in values if number(v) is not None]
    return (float(np.sqrt(np.mean(np.square(values)))), max(map(abs, values))) if values else (None, None)


def vector_points(raw):
    try:
        pts = np.asarray(raw, dtype=float)
        if pts.ndim == 2 and pts.shape[1] == 2 and np.isfinite(pts).all():
            return pts
    except (ValueError, TypeError):
        pass
    return np.empty((0, 2))


def discover(root, summary):
    """Union of plan, actual records and local trial folders; never invent 51 rows."""
    records = {}
    for trial in array(obj(summary.get("plan")).get("trials")):
        if isinstance(trial, dict) and trial.get("trial_id"):
            records[str(trial["trial_id"])] = {"planned": trial}
    for trial in array(summary.get("trials")):
        if isinstance(trial, dict) and trial.get("trial_id"):
            key = str(trial["trial_id"])
            records[key] = dict(records.get(key, {}), **trial)
    for parent in (root / "trials", root / "H1", root / "H1_runs", root):
        try:
            for folder in sorted(parent.iterdir()):
                if folder.is_dir() and any((folder / f).is_file() for f in (*FILES, "metadata.json")):
                    if folder.name not in records and parent.name != "H1_runs":
                        # session_N folders contain batch RTDE, not individual trials.
                        if not folder.name.startswith("session_"):
                            records[folder.name] = {"directory": str(folder)}
        except OSError:
            continue
    return records


def trial_folder(root, tid, record):
    candidates = [root / "trials" / tid, root / "H1" / tid, root / tid]
    declared = record.get("directory")
    if isinstance(declared, str) and declared:
        path = Path(declared)
        candidates += [path if path.is_absolute() else root / path]
        candidates += [root / "H1_runs" / path.name]
    for path in candidates:
        if path.is_dir() and any((path / f).is_file() for f in (*FILES, "metadata.json")):
            return path
    return candidates[0]


def parameters(summary, record, meta):
    plan = obj(summary.get("plan"))
    actual = obj(meta.get("trial"))
    declared = obj(record.get("planned"))
    trial = dict(declared, **actual)
    scale = number(first(meta.get("scale"), plan.get("scale"), record.get("scale")))
    points = vector_points(trial.get("points"))
    bands = array(trial.get("bands"))
    commands = array(obj(meta.get("main")).get("waypoints_si"))
    velocities, accelerations, radii = [], [], []
    if commands:
        for cmd in commands:
            if isinstance(cmd, list) and len(cmd) >= 9:
                velocities.append(number(cmd[6])); accelerations.append(number(cmd[7])); radii.append(number(cmd[8]))
        velocities = [v * 1000 for v in velocities if v is not None]
        radii = [v * 1000 for v in radii if v is not None]
        source = "metadata.main.waypoints_si (recorded command; not measured speed)"
    else:
        velocities = [number(b[0]) for b in bands if isinstance(b, list) and len(b) >= 2]
        accelerations = [number(b[1]) for b in bands if isinstance(b, list) and len(b) >= 2]
        source = "metadata.trial" if actual else "batch_summary planned (not runtime readback)"
    def uniform(values):
        finite = [v for v in values if v is not None]
        return finite[0] if finite and len(finite) == len(values) and len(set(finite)) == 1 else None
    name = first(record.get("name"), trial.get("name"))
    turns = []
    for a, b, c in zip(points, points[1:], points[2:]):
        u, v = b - a, c - b
        if np.linalg.norm(u) and np.linalg.norm(v):
            turns.append(float(np.degrees(np.arccos(np.clip(u @ v / np.linalg.norm(u) / np.linalg.norm(v), -1, 1)))))
    angle_match = re.search(r"(180|135|90|45)\s*(?:degree|deg|°|度)", str(name), re.I)
    angle = first(record.get("angle_deg"), trial.get("angle_deg"))
    if angle is None:
        angle = int(angle_match[1]) if angle_match else 180 if turns and all(abs(t - 180) < .1 for t in turns) else None
    blend = first(record.get("blend_r_mm"), trial.get("blend_r_mm"))
    if radii:
        blend = max(radii)
    elif blend is None and "blend_middle" in trial:
        blend = 2. if trial["blend_middle"] else 0.
        source += "; blend_middle maps to fixed 2mm/0mm command in this project"
    plane = first(meta.get("plane"), plan.get("plane"), summary.get("plane"))
    direction = None
    if len(points) >= 2 and plane in ("YZ", "XY"):
        d = points[1] - points[0]
        axes = ("Y", "Z") if plane == "YZ" else ("X", "Y")
        if abs(d[0]) > 0 and abs(d[1]) < 1e-9:
            direction = ("+" if d[0] > 0 else "-") + axes[0]
        elif abs(d[1]) > 0 and abs(d[0]) < 1e-9:
            direction = ("+" if d[1] > 0 else "-") + axes[1]
    out = dict(name=name, family=trial.get("family"), angle_deg=number(angle),
               speed_mm_s=uniform(velocities) if commands else first(number(record.get("speed_mm_s")), uniform(velocities)),
               accel_m_s2=uniform(accelerations) if commands else first(number(record.get("accel_m_s2")), uniform(accelerations)),
               blend_r_mm=number(blend), scale=scale, plane=plane, direction=direction,
               points_mm=points.tolist() if len(points) else None, bands=bands or None,
               corner_geometry_turn_deg=turns or None, parameter_source=source)
    out["condition_key"] = packed({k: out[k] for k in
                                   ("plane", "points_mm", "bands", "scale", "blend_r_mm", "angle_deg")})
    # If geometry is absent, names prevent unrelated unknown conditions merging.
    if not len(points):
        out["condition_key"] = packed(dict(unknown_geometry=name or record.get("trial_id"), speed=out["speed_mm_s"],
                                           accel=out["accel_m_s2"], scale=scale, blend=blend, plane=plane))
    return out, points, commands


def events_for(meta, metrics, points):
    timing = obj(meta.get("timing"))
    events = []
    for e in array(timing.get("waypoints")):
        if not isinstance(e, dict):
            continue
        waypoint, t = number(e.get("waypoint")), stamp(e, "host_ns")
        if waypoint is not None and t is not None and 1 <= waypoint < len(points) - 1:
            events.append(dict(t=t, waypoint=int(waypoint), source="metadata.timing.waypoints; geometric passage"))
    marker = obj(metrics.get("actual_reversal"))
    if not events and marker.get("status") == "observed" and stamp(marker, "host_ns") is not None:
        events.append(dict(t=stamp(marker, "host_ns"), waypoint=1, source="metrics.actual_reversal"))
    return sorted(events, key=lambda e: e["t"])


def robot_samples(rows, gap):
    samples, last_stamp = [], None
    for row in sorted(rows, key=lambda r: number(r.get("host_ns")) or -1):
        t = stamp(row, "host_ns")
        if t is None or row.get("stage") == "reset":
            continue
        cabinet = number(row.get("robot_timestamp_s"))
        if cabinet is not None and cabinet == last_stamp:
            continue
        if samples and t <= samples[-1]["t"]:
            continue
        samples.append(dict(t=t, cabinet=cabinet, row=row))
        last_stamp = cabinet
    count = sum(b["t"] - a["t"] > gap or
                (a["cabinet"] is not None and b["cabinet"] is not None and
                 (b["cabinet"] - a["cabinet"] > gap or b["cabinet"] <= a["cabinet"]))
                for a, b in zip(samples, samples[1:]))
    return samples, count if samples else None


def nearest_robot(samples, times, t, gap):
    j = bisect.bisect_left(times, t)
    indexes = [i for i in (j - 1, j) if 0 <= i < len(times)]
    if not indexes:
        return None
    i = min(indexes, key=lambda k: abs(times[k] - t))
    return samples[i]["row"] if abs(times[i] - t) <= gap else None


def make_samples(vision, robots, points, par, meta, summary, events, args):
    result = []
    rt = [r["t"] for r in robots]
    origin = first(meta.get("origin"), summary.get("origin"))
    geometric = par["plane"] == "YZ" and len(points) >= 2 and par["scale"] is not None
    pts = points * par["scale"] if geometric else points
    timing = obj(meta.get("timing"))
    start = stamp(timing, "send_ns")
    end = stamp(timing, "arrival_ns")
    for row in vision:
        t = stamp(row, "frame_host_ns", "source_frame_host_ns")
        if t is None or row.get("phase") == "reset":
            continue
        phase = row.get("phase", "")
        good = truth(row.get("valid"))
        y = number(row.get("base_y_um")) if good else None
        z = number(row.get("base_z_um")) if good else None
        segment, normal, contour = None, None, None
        p = None
        if geometric and good and y is not None and z is not None:
            ry, rz = number(row.get("reference_tcp_y_m")), number(row.get("reference_tcp_z_m"))
            if isinstance(origin, list) and len(origin) >= 3 and all(number(v) is not None for v in origin[1:3]) and ry is not None and rz is not None:
                p = np.array([(ry - float(origin[1])) * 1000 + y / 1000,
                              (rz - float(origin[2])) * 1000 + z / 1000])
            elif all(number(row.get(k)) is not None for k in ("aligned_base_y_um", "aligned_base_z_um")):
                p = np.array([float(row["aligned_base_y_um"]), float(row["aligned_base_z_um"])]) / 1000
            state = nearest_robot(robots, rt, t, args.rtde_gap_s)
            # A segment is known only from recorded passage timing, not planned duration.
            if phase in ("main", "nominal_round_trip", "post_motion") and (start is None or t >= start):
                passage = {e["waypoint"]: e["t"] for e in events}
                if all(i in passage for i in range(1, len(points) - 1)):
                    segment = min(sum(t >= passage[i] for i in passage), len(pts) - 2)
            if segment is not None and p is not None and state:
                actual = [number(state.get(k)) for k in ("actual_tcp_y", "actual_tcp_z")]
                transition = False
                if all(v is not None for v in actual) and isinstance(origin, list) and len(origin) >= 3:
                    actual = (np.asarray(actual) - np.asarray(origin[1:3], dtype=float)) * 1000
                    transition = any(np.linalg.norm(actual - v) <=
                                     (3. if par["blend_r_mm"] else .5) for v in pts[1:-1])
                else:
                    transition = True
                a, b = pts[segment:segment + 2]
                d = b - a
                if np.linalg.norm(d) > 0 and not transition:
                    unit = d / np.linalg.norm(d)
                    normal = float((p - a) @ np.array([-unit[1], unit[0]]) * 1000)
            if par["angle_deg"] == 90 and phase in ("main", "nominal_round_trip") and p is not None:
                distances = []
                for a, b in zip(pts, pts[1:]):
                    d = b - a
                    if d @ d > 0:
                        q = a + np.clip((p - a) @ d / (d @ d), 0, 1) * d
                        distances.append(float(np.linalg.norm(p - q)))
                contour = min(distances) if distances else None
        static = phase in ("static", "pre_motion", "pre_capture", "baseline")
        # An explicitly declared one-point static trial also covers H1 phase names.
        static = static or (len(points) == 1 and phase != "reset")
        moving = phase in ("main", "nominal_round_trip")
        corner = any(e["t"] - args.corner_before_s <= t <= e["t"] + args.corner_after_s for e in events)
        steady = moving and not corner and (start is None or t >= start + args.steady_guard_s) and (end is None or t <= end - args.steady_guard_s)
        result.append(dict(t=t, fid=number(row.get("frame_id")), ref=row.get("reference_id"),
                           phase=phase, segment=segment, y=y, z=z, normal=normal,
                           resultant=math.hypot(y, z) if y is not None and z is not None else None,
                           static=static, steady=steady, corner=corner, contour=contour,
                           valid=good, v=None))
    result.sort(key=lambda r: r["t"])
    for a, b in zip(result, result[1:]):
        if contiguous(a, b, args.max_gap_s) and a["segment"] == b["segment"] and a["normal"] is not None and b["normal"] is not None:
            b["v"] = (b["normal"] - a["normal"]) / (b["t"] - a["t"]) / 1000
    return result


def contiguous(a, b, max_gap):
    motion_phases = {"main", "nominal_round_trip", "post_motion"}
    same_phase = a["phase"] == b["phase"] or {a["phase"], b["phase"]} <= motion_phases
    return (a["valid"] and b["valid"] and a["ref"] == b["ref"] and
            same_phase and 0 < b["t"] - a["t"] <= max_gap and
            (a["fid"] is None or b["fid"] is None or b["fid"] == a["fid"] + 1))


def full_window(samples, channel, lo, hi, args):
    rows = [r for r in samples if lo <= r["t"] <= hi]
    if len(rows) < 8 or rows[0]["t"] - lo > args.max_gap_s or hi - rows[-1]["t"] > args.max_gap_s:
        return []
    if any(r[channel] is None for r in rows) or any(not contiguous(a, b, args.max_gap_s) for a, b in zip(rows, rows[1:])):
        return []
    return rows


def spectrum(rows, channel, args):
    if not rows:
        return None, None
    times = np.array([r["t"] for r in rows])
    dt = np.diff(times)
    median = float(np.median(dt))
    # Resample only a complete contiguous window; reject excessive timestamp jitter.
    if median <= 0 or np.max(abs(dt - median)) > args.fft_jitter_fraction * median:
        return None, None
    grid = np.linspace(times[0], times[-1], len(times))
    values = np.interp(grid, times, [r[channel] for r in rows])
    values -= np.mean(values)
    window = np.hanning(len(values))
    amplitudes = 2 * abs(np.fft.rfft(values * window)) / window.sum()
    if len(values) % 2 == 0:
        amplitudes[-1] /= 2
    if not np.any(amplitudes[1:] > 1e-12):
        return None, None
    k = 1 + int(np.argmax(amplitudes[1:]))
    return float(np.fft.rfftfreq(len(values), grid[1] - grid[0])[k]), float(amplitudes[k])


def settle(samples, channel, event, next_t, baseline, args):
    if baseline is None or baseline <= 0:
        return None
    end = min(event + args.settle_max_s, next_t)
    rows = [r for r in samples if event <= r["t"] < end]
    if not rows or rows[0]["t"] - event > args.max_gap_s:
        return None
    # Truncation at the first gap/invalid sample prevents claiming decay across it.
    continuous = []
    for row in rows:
        if row[channel] is None or (continuous and not contiguous(continuous[-1], row, args.max_gap_s)):
            break
        continuous.append(row)
    if not continuous:
        return None
    peak = max(range(len(continuous)), key=lambda i: abs(continuous[i][channel]))
    for i in range(peak, len(continuous)):
        tail = continuous[i:]
        if tail[-1]["t"] - tail[0]["t"] < args.settle_hold_s:
            break
        if all(abs(r[channel]) <= 2 * baseline for r in tail):
            return continuous[i]["t"] - event
    return None


def fill_features(out, samples, ticks, events, args):
    counts = {}
    velocity_sources = {}
    sample_times = [r["t"] for r in samples]
    for w in WINDOWS:
        chosen = [r for r in samples if r[w]]
        for channel in CHANNELS:
            values = [r[channel] for r in chosen if r[channel] is not None]
            out[f"{w}_{channel}_rms_um"], out[f"{w}_{channel}_peak_abs_um"] = stats(values)
            counts[f"{w}_{channel}"] = len(values)
        velocity = [r["v"] for r in chosen if r["v"] is not None]
        velocity_sources[w] = "normal finite difference, adjacent valid vision frames; no segment/reference/gap crossings" if velocity else None
        if not velocity:
            # H1 already records the error derivative. Keep its unfiltered raw value.
            for tick in ticks:
                t = stamp(tick, "frame_host_ns", "tick_read_ns", "tick_start_ns")
                v = number(tick.get("v_raw_m_s"))
                if t is None or v is None or not truth(tick.get("velocity_valid")):
                    continue
                if tick.get("phase") == "reset" or tick.get("row_kind", "tick") != "tick":
                    continue
                i = bisect.bisect_left(sample_times, t)
                indexes = [j for j in (i - 1, i) if 0 <= j < len(samples)]
                near = min((samples[j] for j in indexes), key=lambda r: abs(r["t"] - t), default=None)
                if near and abs(near["t"] - t) <= args.max_gap_s and near[w] and near["ref"] == tick.get("reference_id"):
                    velocity.append(v * 1000)
            if velocity:
                velocity_sources[w] = "ticks.v_raw_m_s where velocity_valid; raw error derivative (see plane/error_axis)"
        out[f"{w}_error_velocity_rms_mm_s"], out[f"{w}_error_velocity_peak_abs_mm_s"] = stats(velocity)
        counts[f"{w}_error_velocity"] = len(velocity)
    event_details = []
    for i, e in enumerate(events):
        end = events[i + 1]["t"] if i + 1 < len(events) else math.inf
        detail = dict(e, channels={})
        for channel in CHANNELS:
            baseline = out.get(f"steady_{channel}_rms_um")
            fft_rows = full_window(samples, channel, e["t"], e["t"] + 2., args) if end >= e["t"] + 2. else []
            hz, amplitude = spectrum(fft_rows, channel, args)
            seconds = settle(samples, channel, e["t"], end, baseline, args)
            detail["channels"][channel] = dict(fft_hz=hz, fft_amplitude_um=amplitude, settling_s=seconds,
                                                fft_samples=len(fft_rows))
        event_details.append(detail)
    for channel in CHANNELS:
        baseline, peak = out.get(f"steady_{channel}_rms_um"), out.get(f"corner_{channel}_peak_abs_um")
        out[f"{channel}_corner_peak_to_steady_rms"] = peak / baseline if peak is not None and baseline is not None and baseline > 0 else None
        spectra = [(e["channels"][channel]["fft_amplitude_um"], e["channels"][channel]["fft_hz"])
                   for e in event_details if e["channels"][channel]["fft_hz"] is not None]
        amp, hz = max(spectra) if spectra else (None, None)
        out[f"{channel}_post_corner_fft_hz"], out[f"{channel}_post_corner_fft_amplitude_um"] = hz, amp
        settles = [e["channels"][channel]["settling_s"] for e in event_details]
        out[f"{channel}_settling_s"] = max(settles) if settles and all(v is not None for v in settles) else None
    out["contour_90_rms_mm"], out["contour_90_peak_mm"] = stats([r["contour"] for r in samples if r["contour"] is not None])
    out.update(events=event_details, sample_counts=counts, event_count=len(events))
    return velocity_sources


def link_quality(out, vision, robots, ticks, health, metrics, args):
    acquired = first(number(health.get("acquired_frames")), number(health.get("frame_count")))
    count = acquired if acquired is not None else len(vision) if vision else None
    out.update(frame_count=count, vision_row_count=len(vision) if vision else None,
               frame_count_source="capture_health acquired_frames" if acquired is not None else "vision processed rows" if vision else None)
    valid = sum(truth(r.get("valid")) for r in vision)
    validity_known = bool(vision) and all(r.get("valid") not in (None, "") for r in vision)
    out["valid_frame_ratio"] = valid / count if validity_known and count else None
    out["valid_processed_ratio"] = valid / len(vision) if validity_known else None
    out["valid_frame_denominator"] = out["frame_count_source"]
    span = number(health.get("camera_span_s"))
    if acquired is not None and acquired > 1 and span is not None and span > 0:
        out["actual_fps"] = (acquired - 1) / span
        out["fps_source"] = "capture_health (acquired_frames-1)/camera_span_s"
    else:
        times = [stamp(r, "frame_host_ns") for r in vision]
        times = [t for t in times if t is not None]
        if len(times) >= 2 and max(times) > min(times):
            out["actual_fps"] = (len(times) - 1) / (max(times) - min(times))
            out["fps_source"] = "processed vision timestamp span; not acquisition fps"
    missing = number(health.get("missing_camera_frames"))
    if missing is not None and acquired is not None and acquired + missing > 0:
        out["dropped_ratio"] = missing / (acquired + missing)
        out["dropped_ratio_source"] = "capture_health missing/(acquired+missing)"
    else:
        out["dropped_ratio"] = number(first(health.get("dropped_ratio"), metrics.get("dropped_ratio")))
        out["dropped_ratio_source"] = "stored dropped_ratio" if out["dropped_ratio"] is not None else None
    ages = [number(r.get("frame_age_ms")) for r in ticks if r.get("phase") != "reset"]
    ages = [v for v in ages if v is not None]
    out["max_frame_age_ms"] = max(ages) if ages else number(obj(metrics.get("frame_age_ms")).get("max_ms"))
    out["rtde_gap_count"] = robot_samples(robots, args.rtde_gap_s)[1]


def extract(root, summary, tid, record, args, batch_issues):
    record = dict(record, trial_id=tid)
    folder = trial_folder(root, tid, record)
    issues = list(batch_issues)
    data = {f: read_json(folder / f, issues) for f in ("metrics.json", "capture_health.json", "stop_summary.json", "metadata.json")}
    vision, robot, ticks = [read_csv(folder / f, issues) for f in FILES[:3]]
    metrics, health, stop, meta = [data[f] for f in ("metrics.json", "capture_health.json", "stop_summary.json", "metadata.json")]
    par, points, commands = parameters(summary, record, meta)
    warning = first(record.get("warnings"), stop.get("warnings"))
    warning_count = number(record.get("warning_count"))
    if isinstance(warning, list):
        counts = [number(w.get("count", 1)) if isinstance(w, dict) else 1 for w in warning]
        warning_count = first(warning_count, sum(counts) if all(v is not None for v in counts) else None)
    registration = obj(summary.get("registration"))
    mode = first(stop.get("mode"), next((r.get("mode") for r in vision if r.get("mode")), None))
    synthetic = any(truth(r.get("synthetic")) for r in robot)
    out = dict(par, batch=first(summary.get("batch"), obj(summary.get("plan")).get("batch"), root.name),
               trial_id=tid, batch_dir=str(root), trial_dir=str(folder),
               status=first(record.get("status"), stop.get("outcome")), warning_count=warning_count,
               warnings=warning, loaded=registration.get("loaded"),
               total_mass_kg=number(registration.get("total_mass_kg")), added_mass_kg=number(registration.get("added_mass_kg")),
               data_origin="synthetic" if synthetic else mode or "unknown",
               missing_files=[f for f in FILES if not (folder / f).is_file()], read_issues=issues)
    events = events_for(meta, metrics, points)
    robots, _ = robot_samples(robot, args.rtde_gap_s)
    samples = make_samples(vision, robots, points, par, meta, summary, events, args)
    source = fill_features(out, samples, ticks, events, args)
    link_quality(out, vision, robot, ticks, health, metrics, args)
    out["reference_ids"] = sorted({r.get("reference_id") for r in vision if r.get("reference_id")})
    segments = []
    for i in range(max(0, len(points) - 1)):
        rows = [r for r in samples if r["segment"] == i and r["phase"] in ("main", "nominal_round_trip")]
        band = par["bands"][i] if par["bands"] and i < len(par["bands"]) else []
        band = band if isinstance(band, list) else []
        segment = dict(segment=i + 1, speed_mm_s=band[0] if len(band) >= 2 else None,
                       accel_m_s2=band[1] if len(band) >= 2 else None, samples=len(rows))
        if i < len(commands) and isinstance(commands[i], list) and len(commands[i]) >= 9:
            segment.update(speed_mm_s=number(commands[i][6]) * 1000 if number(commands[i][6]) is not None else None,
                           accel_m_s2=number(commands[i][7]))
        for channel in CHANNELS:
            segment[f"{channel}_rms_um"], segment[f"{channel}_peak_abs_um"] = stats([r[channel] for r in rows if r[channel] is not None])
        segments.append(segment)
    out["segments"] = segments
    out["metric_sources"] = dict(displacement="vision base_y_um/base_z_um; valid rows, reset excluded",
                                  normal="registered visual point vs signed left normal of timed straight segment; RTDE join required",
                                  error_velocity=source, contour="visual point to nearest finite unblended polyline segment")
    out["calculation_notes"] = []
    if not events and len(points) >= 3:
        out["calculation_notes"].append("no observed corner timing; corner/segment/FFT/settling metrics empty")
    if len(out["reference_ids"]) > 1:
        out["calculation_notes"].append("multiple visual references: displacement RMS combines reference-relative values; derivatives/FFT never cross reference changes")
    if par["blend_r_mm"]:
        out["calculation_notes"].append("90-degree contour uses original sharp polyline; includes intended blend geometry")
    return {k: out.get(k) for k in FIELDS}


def aggregate(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(packed(row.get(k)) for k in GROUP)].append(row)
    result = []
    for key in sorted(groups):
        members = groups[key]
        out = {k: members[0].get(k) for k in GROUP}
        out.update(n_trials=len(members), trial_ids=[r["trial_id"] for r in members],
                   names=sorted({r["name"] for r in members if r["name"]}))
        for field in NUMERIC:
            values = [number(r.get(field)) for r in members]
            values = [v for v in values if v is not None]
            out[field + "_n"] = len(values)
            out[field + "_mean"] = statistics.mean(values) if values else None
            out[field + "_std"] = statistics.stdev(values) if len(values) >= 2 else None
            out[field + "_min"] = min(values) if values else None
            out[field + "_max"] = max(values) if values else None
        result.append(out)
    return result


def write_csv(path, rows, fields):
    with path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows({k: packed(v) if isinstance(v, (dict, list)) else v for k, v in row.items()} for row in rows)


def display(value):
    if value is None or value == "":
        return "—"
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return f"{value:.5g}"
    return str(value).replace("|", "\\|").replace("\n", " ").replace("\r", " ")


def mean_sd(group, field):
    n = group.get(field + "_n", 0)
    return f"{display(group.get(field + '_mean'))} ± {display(group.get(field + '_std'))} (n={n})"


def markdown_table(headers, rows):
    return "\n".join(["| " + " | ".join(map(display, headers)) + " |",
                      "| " + " | ".join("---" for _ in headers) + " |"] +
                     ["| " + " | ".join(map(display, row)) + " |" for row in rows])


def summary_markdown(rows, groups, args, roots, input_issues):
    lines = ["# 离线客观数据对比", "", f"输入批次目录 {len(roots)} 个；明细 {len(rows)} 趟。趟数由输入记录决定，不补造 51 趟。",
             "", "来源：" + "；".join(str(p) for p in roots), "",
             "仅提取与计算数值。status、warnings 为源记录原文。CSV 空字段、JSON null、表中 — 均表示缺失/不可计算；不填零。",
             "数值单元为均值 ± 样本标准差（ddof=1），括号 n 为该指标有值的趟数；单趟 std 留空。不同批次、来源、载荷与完整几何/分段速度/加速度/缩放/圆角分别聚合，所有状态均保留。",
             "", "## 计算口径", "",
             "Y/Z 是视觉参考点相对位移（μm），含名义运动；合成位移为 hypot(Y,Z)。RMS 不去均值，峰值取绝对值。法向是配准到批次原点后的视觉点对直线段的有符号左法向偏离；不可把 Y/Z RMS 直接解释为振动误差。",
             "额外只读 metadata.json 用于运行命令、原点与实测几何到达时刻。缺少它时仅使用已记录的 actual_reversal；不按计划速度推算拐角时刻。angle_deg 优先保留工况声明角，corner_geometry_turn_deg 另记几何航向变化角；两者约定可能不同。",
             f"静止窗取 static/pre_motion/pre_capture/baseline；单点静止工况取非 reset 全窗。平稳窗取 main/nominal_round_trip，去掉运动首尾 {args.steady_guard_s:g}s 及拐角窗。拐角窗为每个已记录到达时刻前 {args.corner_before_s:g}s 至后 {args.corner_after_s:g}s 的并集。几何到达容差会带来时间偏差，不等同于精确换向零速时刻。",
             f"法向需要 YZ 平面、几何、缩放、视觉参考 TCP/批次原点、完整中间点到达事件及最近 RTDE（≤{args.rtde_gap_s:g}s）；r=0 距拐点≤0.5mm、r>0 距拐点≤3mm 时法向留空。静止单点没有路径法向。",
             f"误差速度优先取相邻有效帧法向差分（mm/s）；不跨段、参考、phase、帧号或>{args.max_gap_s:g}s 间隔。无法求法向速度时使用 ticks 中 velocity_valid 的 v_raw_m_s；来源随每趟保存。未使用 v_used、去噪或控制死区。",
             f"FFT 窗固定为拐角后2s，至少8帧，首尾覆盖容差各≤{args.max_gap_s:g}s，无无效帧/丢帧/参考切换，且不包含下一拐角；允许 main 与 post_motion 连续衔接，其他phase切换断开。时间步长偏差须≤中位步长的{args.fft_jitter_fraction:g}。仅在该窗内线性等间隔重采样、去均值、Hann窗，单边幅值按窗增益归一；频率取非DC最大谱峰。多拐角明细保存全部结果，主列取幅值最大的事件。法向在拐角过渡区未定义时，其完整窗FFT留空，Y/Z列可独立保留。",
             f"停稳耗时从拐角计时：在随后峰值之后，幅值进入平稳 RMS 的2倍内并保持至少{args.settle_hold_s:g}s，直到可观测连续窗结束；最长观察{args.settle_max_s:g}s，遇下一拐角截断。无完整保持证据或平稳RMS为0时为空；多拐角主列仅在每个事件均可求时取最大值。此为窗口定义，非安全或验收判断。",
             "90°轮廓偏离为主运动中配准视觉点到原始有限折线的最近距离（mm）；r=2mm 也以原始尖角折线为参照，数值包含预期圆角效应，不虚构圆弧。",
             f"frame_count 优先 capture_health.acquired_frames，缺少时退回已处理视觉行数并注明来源；fps 为(N−1)/跨度，退回视觉时仅表示识别帧率。dropped_ratio 只用已记录相机丢帧数/(采集+丢帧)或存储值，绝不把识别跳帧当采集丢帧。valid_frame_ratio=有效识别数/frame_count；valid_processed_ratio=有效识别数/已处理行数。帧龄取 ticks 或 metrics 的 max，不用识别耗时替代。RTDE间断按去重后相邻主机或柜端间隔>{args.rtde_gap_s:g}s/柜端倒退计数。链路质量涵盖文件记录范围（RTDE排除reset）；运动特征均排除reset。",
             "缺文件与解析问题逐趟写入 missing_files/read_issues；指标有效样本数、事件和分段结果以 JSON 单元格保存在明细CSV。硬件/合成/未知来源分开显示，来源未知不推定为实测。", ""]
    if input_issues:
        lines += ["输入读取记录：" + "；".join(input_issues), ""]
    context = lambda g: f"{g['batch']} / {g['data_origin']} / {g['plane']} / loaded={g['loaded']} / scale={g['scale']} / m={g['total_mass_kg']}kg"
    identity = lambda g: ",".join(g.get("names", [])) + " [" + ",".join(g["trial_ids"]) + "]"
    axes_summary = lambda g, suffix: "; ".join(c.upper() + ": " + mean_sd(g, f"{c}_{suffix}") for c in ("y", "z", "normal"))
    quality_rows, gradient_rows, angle_rows, mixed_rows = [], [], [], []
    for g in groups:
        points = vector_points(obj(json.loads(g["condition_key"])).get("points_mm"))
        if len(points) == 1 or any("static" in n.lower() for n in g["names"]):
            quality_rows.append([context(g), identity(g), g["n_trials"], mean_sd(g, "static_y_rms_um"), mean_sd(g, "static_z_rms_um"),
                                 mean_sd(g, "static_resultant_peak_abs_um"), mean_sd(g, "frame_count"), mean_sd(g, "actual_fps"),
                                 mean_sd(g, "dropped_ratio"), mean_sd(g, "valid_frame_ratio"), mean_sd(g, "max_frame_age_ms"), mean_sd(g, "rtde_gap_count")])
        if g["angle_deg"] == 180:
            gradient_rows.append([context(g), identity(g), g["direction"], g["speed_mm_s"], g["accel_m_s2"], mean_sd(g, "steady_normal_rms_um"),
                                  mean_sd(g, "corner_normal_peak_abs_um"), mean_sd(g, "corner_y_peak_abs_um"), mean_sd(g, "corner_z_peak_abs_um"),
                                  mean_sd(g, "corner_error_velocity_peak_abs_mm_s"), mean_sd(g, "normal_corner_peak_to_steady_rms"),
                                  axes_summary(g, "post_corner_fft_hz"), axes_summary(g, "post_corner_fft_amplitude_um"), axes_summary(g, "settling_s")])
        if g["angle_deg"] in (180, 135, 90, 45):
            angle_rows.append([context(g), identity(g), g["angle_deg"], g["speed_mm_s"], g["accel_m_s2"], g["blend_r_mm"],
                               mean_sd(g, "corner_normal_rms_um"), mean_sd(g, "corner_normal_peak_abs_um"), mean_sd(g, "corner_resultant_peak_abs_um"),
                               axes_summary(g, "post_corner_fft_hz"), axes_summary(g, "settling_s"), mean_sd(g, "contour_90_peak_mm")])
    for row in rows:
        if row["bands"] and len({packed(b) for b in row["bands"]}) > 1:
            for s in row["segments"]:
                mixed_rows.append([row["batch"], row["data_origin"], row["trial_id"], row["name"], row["scale"], s["segment"], s["speed_mm_s"], s["accel_m_s2"], s["samples"],
                                   *[s.get(f"{c}_{stat}_um") for c in CHANNELS for stat in ("rms", "peak_abs")]])
    lines += ["## ① 静止底噪与链路质量（空载/带载）", "", markdown_table(
        ["批次/来源/载荷/缩放", "工况/趟次", "N", "Y RMS μm", "Z RMS μm", "合成峰 μm", "帧数", "fps*", "丢帧比", "有效帧比", "最大帧龄 ms", "RTDE间断数"], quality_rows), "",
        "## ② 180°速度/加速度梯度（5/15/30/50 mm/s，+Y/+Z）", "", markdown_table(
        ["批次/来源/平面/载荷/缩放", "工况/趟次", "方向", "v mm/s", "a m/s²", "平稳法向RMS μm", "拐角法向峰 μm", "Y位移峰 μm", "Z位移峰 μm", "误差速度峰 mm/s", "法向峰/平稳RMS", "Y/Z/法向 主频 Hz", "Y/Z/法向 主峰幅 μm", "Y/Z/法向 停稳 s"], gradient_rows), "",
        "## ③ 多角度与圆角（180°/135°/90°/45°；90° r=0/2mm）", "", markdown_table(
        ["批次/来源/载荷/缩放", "工况/趟次", "声明角 °", "v mm/s", "a m/s²", "r mm", "法向RMS μm", "法向峰 μm", "合成位移峰 μm", "主频 Hz", "停稳 s", "90°轮廓峰 mm"], angle_rows), "",
        "## ④ 多烈度混合轨迹分段幅值", "", markdown_table(
        ["批次", "来源", "趟次", "工况", "scale", "段", "v mm/s", "a m/s²", "帧数", "Y RMS μm", "Y峰 μm", "Z RMS μm", "Z峰 μm", "法向RMS μm", "法向峰 μm", "合成RMS μm", "合成峰 μm"], mixed_rows), ""]
    # Pair only identical physical conditions and provenance. Do not invent loaded counterparts.
    paired = defaultdict(lambda: defaultdict(list))
    for g in groups:
        if g["batch"] in ("A", "B"):
            paired[(g["condition_key"], g["data_origin"])][g["batch"]].append(g)
    comparison = []
    compare_fields = [("static_y_rms_um", "静止Y RMS μm"), ("static_z_rms_um", "静止Z RMS μm"),
                      ("steady_normal_rms_um", "平稳法向 RMS μm"), ("corner_normal_peak_abs_um", "拐角法向峰 μm"),
                      ("corner_error_velocity_peak_abs_mm_s", "误差速度峰 mm/s"), ("normal_post_corner_fft_hz", "主频 Hz"),
                      ("normal_post_corner_fft_amplitude_um", "主峰幅 μm"), ("normal_settling_s", "停稳 s"),
                      ("contour_90_peak_mm", "90°轮廓峰 mm"), ("actual_fps", "fps*"), ("valid_frame_ratio", "有效帧比")]
    for key, batches in sorted(paired.items()):
        if not batches["A"] or not batches["B"]:
            continue
        for a in batches["A"]:
            for b in batches["B"]:
                for field, label in compare_fields:
                    comparison.append([identity(a) + " ↔ " + identity(b), key[1], f"{a['loaded']} / {a['total_mass_kg']}",
                                       f"{b['loaded']} / {b['total_mass_kg']}", label, mean_sd(a, field), mean_sd(b, field)])
    lines += ["## ⑤ 空载 A 与配重 B 同工况直接对比", "",
              markdown_table(["同几何/参数工况与趟次", "来源", "A loaded/kg", "B loaded/kg", "指标", "A 均值±std", "B 均值±std"], comparison), "",
              "未出现的工况或配对没有可用输入记录；不根据工况名称补造数据。完整指标及每项n见 condition_comparison.csv。", ""]
    return "\n".join(lines)


def export_batches(batch_dirs, output, args):
    roots = list(dict.fromkeys(Path(p).expanduser().resolve() for p in batch_dirs))
    output = Path(output).expanduser().resolve()
    # Keep generated tables outside source batches, including incomplete/missing inputs.
    for root in roots:
        if output == root or root in output.parents:
            raise ValueError("Output must be outside all input batch directories")
    rows, input_issues = [], []
    for root in roots:
        issues = []
        summary = read_json(root / "batch_summary.json", issues)
        if not (root / "batch_summary.json").is_file():
            issues.append("batch_summary.json: missing")
        input_issues.extend(f"{root}: {s}" for s in issues)
        for tid, record in discover(root, summary).items():
            rows.append(extract(root, summary, tid, record, args, issues))
    groups = aggregate(rows)
    output.mkdir(parents=True, exist_ok=True)
    write_csv(output / "all_trials_metrics.csv", rows, FIELDS)
    aggregate_fields = GROUP + ["n_trials", "trial_ids", "names"] + [f"{m}_{s}" for m in NUMERIC for s in ("n", "mean", "std", "min", "max")]
    write_csv(output / "condition_comparison.csv", groups, aggregate_fields)
    (output / "summary_for_ai.md").write_text(summary_markdown(rows, groups, args, roots, input_issues), encoding="utf-8")
    return len(rows), len(groups)


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch_dirs", nargs="+", type=Path)
    p.add_argument("-o", "--output", "--output-dir", required=True, type=Path)
    for flag, default in (("corner-before-s", .25), ("corner-after-s", .5), ("steady-guard-s", .25),
                          ("max-gap-s", .05), ("rtde-gap-s", .05), ("fft-jitter-fraction", .25),
                          ("settle-hold-s", .5), ("settle-max-s", 5.)):
        p.add_argument("--" + flag, type=float, default=default)
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    for key, value in vars(args).items():
        if isinstance(value, float) and (not math.isfinite(value) or value <= 0):
            p.error(f"{key} must be finite and positive")
    try:
        trials, groups = export_batches(args.batch_dirs, args.output, args)
    except (ValueError, OSError) as exc:
        p.error(str(exc))
    print(f"Exported {trials} trials / {groups} conditions to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
