"""One small offline fixture; imports no runtime or device code."""
import csv
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / "tools" / "export_batch_tables.py"
spec = importlib.util.spec_from_file_location("export_batch_tables", SCRIPT)
exporter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(exporter)


class OfflineExport(unittest.TestCase):
    def test_fake_csv_multibatch_metrics_missing_and_tables(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            def dump(path, data):
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(json.dumps(data), encoding="utf-8")
            def table(path, rows):
                with path.open("w", newline="", encoding="utf-8-sig") as stream:
                    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                    writer.writeheader(); writer.writerows(rows)
            def ns(t):
                return round((100 + t) * 1e9)
            for batch, multiplier in (("A", 1), ("B", 2)):
                trials = []
                for repeat in (1, 2):
                    tid = f"{batch}{repeat:02}"
                    planned = dict(trial_id=tid, name="90 degree", family="H2", repeat=repeat,
                                   points=[[0, 0], [10, 0], [10, 10]], bands=[[30, 1], [30, 1]], blend_middle=False)
                    folder = root / batch / "trials" / tid
                    dump(folder / "metadata.json", dict(trial=planned, plane="YZ", scale=1, origin=[0, 0, 0, 0, 0, 0],
                         timing=dict(send_ns=ns(0), arrival_ns=ns(6), waypoints=[dict(waypoint=1, host_ns=ns(3))])))
                    vision, robot, ticks = [], [], []
                    for i in range(801):
                        t = i / 100
                        phase = "pre_motion" if t < 0 else "main"
                        # Far from the geometric corner so signed normals are defined.
                        noise = multiplier * math.sin(2 * math.pi * 5 * t)
                        y = 5000 + noise if t < 3 else 10000 + noise
                        z = noise if t < 3 else 5000 + noise
                        vision.append(dict(frame_id=i, frame_host_ns=ns(t), phase=phase, valid=True, reference_id="ref1",
                                           base_y_um=y, base_z_um=z, reference_tcp_y_m=0, reference_tcp_z_m=0, mode="synthetic"))
                        robot.append(dict(host_ns=ns(t), robot_timestamp_s=t, stage="main", synthetic=True,
                                          actual_tcp_y=.005 if t < 3 else .01, actual_tcp_z=0 if t < 3 else .005))
                        ticks.append(dict(frame_host_ns=ns(t), frame_age_ms=4, row_kind="tick", phase=phase))
                    table(folder / "vision_frames.csv", vision); table(folder / "robot_states.csv", robot); table(folder / "ticks.csv", ticks)
                    dump(folder / "capture_health.json", dict(acquired_frames=801, camera_span_s=8, missing_camera_frames=2))
                    dump(folder / "stop_summary.json", dict(outcome="completed", warnings=[]))
                    trials.append(dict(trial_id=tid, planned=planned, status="completed", warnings=[dict(code="verbatim", count=2)]))
                # Unstarted trial is retained despite all missing files.
                trials.append(dict(trial_id=batch + "03", planned=dict(name="missing static", points=[[0, 0]], bands=[], blend_middle=False), status="not_started"))
                dump(root / batch / "batch_summary.json", dict(batch=batch, plan=dict(plane="YZ", scale=1),
                     registration=dict(loaded=batch == "B", total_mass_kg=1 if batch == "A" else 2), trials=trials))
            # A missing summary still discovers an orphan CSV; malformed JSON stays local.
            orphan = root / "C" / "trials" / "C01"
            orphan.mkdir(parents=True)
            table(orphan / "vision_frames.csv", [dict(frame_id=1, frame_host_ns=ns(1), valid=True, phase="static", base_y_um=3, base_z_um=4)])
            (orphan / "metrics.json").write_text("{", encoding="utf-8")
            out = root / "tables"
            self.assertEqual(exporter.main([str(root / b) for b in ("A", "B", "C")] + ["-o", str(out)]), 0)
            self.assertEqual({p.name for p in out.iterdir()}, {"all_trials_metrics.csv", "condition_comparison.csv", "summary_for_ai.md"})
            with (out / "all_trials_metrics.csv").open(encoding="utf-8-sig") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 7)
            a = rows[0]
            self.assertEqual(a["warning_count"], "2.0")
            self.assertEqual(float(a["frame_count"]), 801)
            self.assertAlmostEqual(float(a["actual_fps"]), 100)
            self.assertAlmostEqual(float(a["dropped_ratio"]), 2 / 803)
            self.assertAlmostEqual(float(a["steady_normal_rms_um"]), math.sqrt(.5), places=2)
            self.assertAlmostEqual(float(a["normal_post_corner_fft_hz"]), 5, delta=.05)
            self.assertAlmostEqual(float(a["normal_post_corner_fft_amplitude_um"]), 1, delta=.03)
            self.assertGreater(float(a["corner_error_velocity_peak_abs_mm_s"]), .02)
            self.assertAlmostEqual(float(a["contour_90_peak_mm"]), .001, places=6)
            self.assertEqual(rows[2]["static_y_rms_um"], "")
            self.assertEqual(rows[2]["warnings"], "")
            self.assertIn("vision_frames.csv", rows[2]["missing_files"])
            self.assertEqual(float(rows[-1]["static_resultant_rms_um"]), 5)
            self.assertIn("JSONDecodeError", rows[-1]["read_issues"])
            with (out / "condition_comparison.csv").open(encoding="utf-8-sig") as stream:
                groups = list(csv.DictReader(stream))
            g = next(g for g in groups if g["batch"] == "A" and g["n_trials"] == "2")
            self.assertEqual(float(g["steady_normal_rms_um_std"]), 0)
            self.assertEqual(g["steady_normal_rms_um_n"], "2")
            md = (out / "summary_for_ai.md").read_text(encoding="utf-8")
            for index in "①②③④⑤":
                self.assertIn(index, md)
            self.assertIn("A01,A02", md)
            self.assertIn("B01,B02", md)
            # Gaps must suppress FFT and settling, never bridge them.
            args = exporter.parser().parse_args([str(root / "A"), "-o", str(out)])
            samples = [dict(t=i / 100, valid=True, ref="r", phase="main", fid=i, normal=math.sin(2 * math.pi * 5 * i / 100)) for i in range(201)]
            samples[100]["valid"] = False
            self.assertEqual(exporter.full_window(samples, "normal", 0, 2, args), [])
            self.assertIsNone(exporter.settle(samples, "normal", 0, 2, 0, args))
            for i, row in enumerate(samples):
                row.update(valid=True, normal=3 if i < 75 else .2)
            self.assertAlmostEqual(exporter.settle(samples, "normal", 0, 2, .5, args), .75)
            samples[50]["valid"] = False
            self.assertIsNone(exporter.settle(samples, "normal", 0, 2, .5, args))


if __name__ == "__main__":
    unittest.main()
