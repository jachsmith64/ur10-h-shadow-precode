"""Compare an out-of-frame board against the current and frozen starting positions."""

from field_probes import HERE, make_plan, O
import json
import numpy as np
from h_group.frame_preflight import evaluate
from test_h2_characteristics import cal
from h_group.plane_calibration import MARKER, COORDINATES
c = cal()
c.update(plane='YZ', base_axes=['Y', 'Z'], camera_serial='DA8770877', model='G', G_visual_rows_robot_columns=[[1, 0], [0, 1]], visual_mm_per_pixel=0.3, calibration_id='only_for_offline_probe', placement_id='P', marker_definition=MARKER, pixel_coordinate_system=COORDINATES, image_settings={'resolution_wh': [512, 320]}, synthetic=True)
obs = dict(valid=True, resolution_wh=[512, 320], corners_px=[[24 + 10 * i, 80 + 10 * j] for j in range(8) for i in range(11)], horizontal_spacing_px=10.0, vertical_spacing_px=10.0, visual_mm_per_pixel=0.3)
p = np.array(O)
p[1] -= 0.0012
out = {}
for tag, pose in [('one_point_two_mm_below_nominal_Y', p), ('at_O', O)]:
    r = evaluate(make_plan('B', plane='YZ'), obs, c, actual_wh=(512, 320), camera_serial='DA8770877', placement_id='P', origin=O, guard_center=O, frame_pose=pose)
    out[tag] = {k: r.get(k) for k in ('status', 'reason', 'minimum_margin_px', 'board_box_px', 'frame_relative_to_O_mm')}
print(json.dumps(out))
(HERE / 'frame_probe.json').write_text(json.dumps(out, indent=2))
