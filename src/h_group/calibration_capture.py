"""Stationary image sampling only. This module never opens a robot interface."""
from __future__ import annotations
from contextlib import contextmanager
from pathlib import Path
import time
import cv2
import numpy as np
from .common import sha_file
from .vision_backend.tracker import old,ordered,coordinate_image,marker_gray
from .plane_calibration import MARKER,COORDINATES


def marker_observation(image,settings):
    cropped,crop_origin=coordinate_image(image,settings)
    gray=marker_gray(cropped,settings);origin=np.zeros(2)
    tracker=old.CheckerboardTracker();points,_,method=tracker._find_corners(gray)
    if points is None:return dict(valid=False,reason='棋盘角点缺测',marker_px=None)
    points=ordered(points)
    return dict(valid=True,marker_px=(points[12]+crop_origin+origin).tolist(),
        visual_mm_per_pixel=float(tracker._calculate_mm_per_pixel(points)),method=method,
        marker_definition=MARKER,pixel_coordinate_system=COORDINATES)


def ordered_corner_observation(image,settings):
    """Single-frame narrow interface; full-frame coordinates, one ROI/undistort."""
    cropped,crop_origin=coordinate_image(image,settings)
    gray=marker_gray(cropped,settings)
    points,_,method=old.CheckerboardTracker()._find_corners(gray)
    if points is None or np.asarray(points).size!=176:
        return dict(valid=False,reason='未识别到88个角点')
    points=ordered(points)+crop_origin
    grid=points.reshape(8,11,2)
    dx=float(np.median(np.linalg.norm(np.diff(grid,axis=1),axis=2)))
    dy=float(np.median(np.linalg.norm(np.diff(grid,axis=0),axis=2)))
    return dict(valid=True,corners_px=points.tolist(),marker_px=points[12].tolist(),
                horizontal_spacing_px=dx,vertical_spacing_px=dy,d_px=max(dx,dy),
                visual_mm_per_pixel=3./max(dx,dy),method=method,
                pixel_coordinate_system=COORDINATES,resolution_wh=list(image.shape[1::-1]))


def collect_packets(packets,settings,stop,*,limit=24,duration_s=2.,detector=marker_observation):
    observations=[];start=time.monotonic();shape=None;representative=None;error=None;packets=iter(packets)
    while not stop.is_set():
        try:packet=next(packets)
        except StopIteration:break
        except Exception as exc:error=repr(exc);break
        if stop.is_set():break
        image=np.asarray(packet.frame);current=list(image.shape[1::-1])
        if shape is None:shape=current
        if current!=shape:error='采样中图像分辨率变化；已取观测保留，请统一坐标系';break
        try:row=detector(image,settings)
        except Exception as exc:
            row=dict(valid=False,marker_px=None,reason=repr(exc));error=repr(exc)
        row.update(frame_id=getattr(packet,'frame_id',None),host_ns=getattr(packet,'host_ns',None))
        observations.append(row)
        if row['valid'] and representative is None:representative=image.copy()
        if len(observations)>=limit or time.monotonic()-start>=duration_s:break
    points=np.asarray([r['marker_px'] for r in observations if r['valid']],float)
    scales=[r['visual_mm_per_pixel'] for r in observations if r['valid']]
    return dict(marker_px=np.median(points,axis=0).tolist() if len(points) else None,
        valid_frames=len(points),total_frames=len(observations),missing_frames=len(observations)-len(points),
        scatter_px=dict(sample_std_xy=np.std(points,axis=0,ddof=1).tolist() if len(points)>1 else None,
                        min_xy=points.min(0).tolist() if len(points) else None,max_xy=points.max(0).tolist() if len(points) else None),
        visual_mm_per_pixel=float(np.median(scales)) if scales else None,
        resolution_wh=shape,frame_observations=observations,cancelled=stop.is_set(),acquisition_error=error),representative


def sample_images(paths,settings,stop,**kwargs):
    from types import SimpleNamespace
    def packets():
        for i,path in enumerate(paths):
            if stop.is_set():return
            image=cv2.imdecode(np.fromfile(str(path),dtype=np.uint8),cv2.IMREAD_GRAYSCALE)
            if image is None:raise ValueError('图像不可读：'+str(path))
            yield SimpleNamespace(frame=image,frame_id=i,host_ns=time.perf_counter_ns())
    result,image=collect_packets(packets(),settings,stop,**kwargs)
    result.update(acquisition='existing_images',image_sources=[dict(path=str(Path(p).resolve()),sha256=sha_file(p)) for p in paths],
                  actual_camera_serial=None,camera_identity_basis='operator registered; verified again by R4 before nominal run')
    return result,image


@contextmanager
def camera_source(site):
    # Write only camera settings. No bridge.apply(), motion switch or robot module.
    from sj_pretest.vendor_shim import vendor_module
    config=vendor_module('config');camera=vendor_module('camera');camera_cfg=site['camera']
    values=dict(HIK_CAMERA_SERIAL=camera_cfg['serial'],HIK_MVS_IMPORT_PATH=camera_cfg['mvs_import_path'],
                HIK_EXPOSURE_US=camera_cfg['exposure_us'],HIK_GAIN=camera_cfg['gain'],
                HIK_FRAME_TIMEOUT_MS=camera_cfg['frame_timeout_ms'])
    from .preview import camera_stream_lease
    with camera_stream_lease():
        previous={k:getattr(config,k) for k in values}
        source=None
        try:
            for k,v in values.items():setattr(config,k,v)
            source=camera.HikCameraSource()
            with source:yield source
        finally:
            try:
                if source is not None:source.close()  # includes a partially opened handle
            finally:
                for k,v in previous.items():setattr(config,k,v)


def sample_camera(site,settings,stop,*,source_factory=camera_source,**kwargs):
    with source_factory(site) as source:
        serial=source._device_serial(source.device_info)
        if not serial:raise ValueError('无法读取相机序列号；没有以登记值替代枚举值')
        if site['camera'].get('serial') and serial!=site['camera']['serial']:raise ValueError('实际枚举相机与登记不一致')
        result,image=collect_packets(iter(source),settings,stop,**kwargs)
        result.update(acquisition='camera_only_stationary',actual_camera_serial=serial,camera_identity_basis='enumerated camera')
        return result,image
