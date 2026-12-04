"""Validate a saved version, then atomically change only the selected pointer."""
from pathlib import Path
from .common import ROOT,load_json,save_json,sha_file
from .configuration import Calibration

def select_field_calibration_file(path,*,root=ROOT,plane=None):
    path=Path(path).resolve(strict=True);root=Path(root).resolve();cal=Calibration(load_json(path));cal.require_field(plane)
    saved=path.relative_to(root).as_posix() if path.is_relative_to(root) else str(path)
    pointer=dict(path=saved,calibration_id=cal.id,model=cal.model,plane=cal.data.get('plane'),base_axes=cal.data.get('base_axes'),
        camera_serial=cal.data.get('camera_serial'),placement_id=cal.data.get('placement_id'),
        pixel_coordinate_system=cal.data.get('pixel_coordinate_system'),sha256=sha_file(path),synthetic=bool(cal.data.get('synthetic',False)))
    target=root/'calibrations/selected.json'
    try:previous=load_json(target)
    except (OSError,ValueError):previous=None
    if previous!=pointer:save_json(target,pointer)
    return cal
