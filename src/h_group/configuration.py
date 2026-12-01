from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
import copy,math,numpy as np
from .common import ROOT,load_json,resolve,finite
from .a_mapping import ProbeGains,inverse_probe_matrix,visual_to_robot_xy

@dataclass
class Request:
    mode:str='practice'
    band:str='standard'
    config_path:str='configs/h_config.json'
    calibration_path:str=''
    replay_video:str=''
    replay_sidecar:str=''
    replay_robot_log:str=''
    replay_start_index:int=0
    replay_end_index:int|None=None
    output_root:str=''
    capture_only:bool=False

def read_config(path):
    cfg=load_json(resolve(path));defaults=load_json(ROOT/'configs/h_config.json');known=set(defaults)
    if cfg.get('schema_version')==1:
        cfg.setdefault('motion_evidence',defaults['motion_evidence'])
        cfg['plot'].setdefault('rtde_max_join_gap_s',defaults['plot']['rtde_max_join_gap_s'])
        cfg['schema_version']=2
    if set(cfg)!=known:raise ValueError('H配置字段不匹配；没有补偿发送开关。')
    if cfg['schema_version']!=2:raise ValueError('不支持的 H 配置版本')
    motion=cfg['motion_evidence']
    if (set(motion)!=set(defaults['motion_evidence']) or
        any(not finite(v) or isinstance(v,bool) or not isinstance(v,(int,float)) or v<=0 for v in motion.values()) or
        type(motion['stop_stationary_samples']) is not int or motion['stop_stationary_samples']<2 or
        motion['stop_worker_join_s']<=motion['stop_feedback_deadline_s']):
        raise ValueError('H 位姿、停稳或反馈阈值无效')
    for key in ('window_before_s','window_after_s','x_sign_threshold_m_s','max_join_gap_s','rtde_max_join_gap_s'):
        if not finite(cfg['plot'].get(key)) or float(cfg['plot'][key])<=0:raise ValueError('H 报告窗口或缺口阈值无效: '+key)
    if cfg['tick_period_s']!=.008:raise ValueError('H一期名义影子周期固定8ms')
    if not 0<float(cfg['max_frame_age_ms'])<10000:raise ValueError('帧龄阈值无效')
    if not finite(cfg['deadzone_m_s']) or cfg['deadzone_m_s']<0:raise ValueError('速度死区必须非负')
    if cfg['common_feedforward_n']!=0:raise ValueError('一期公共前馈固定0')
    if cfg['replay_rate']<=0:raise ValueError('回放倍率必须为正')
    p=cfg['controller']
    expected={'K_n_m':5000.,'linear_B_ns_m':3400.,'sfc_B0_ns_m':2474.341204290723,'mu':2*11067.865785030821,'n':1.5,'gamma':1.,'total_tangent_cap_ns_m':7500.,'reference_tangent_ns_m':3400.,'reset_ticks':8}
    if any(p.get(k)!=v for k,v in expected.items()):raise ValueError('控制律系数与一期指令不一致')
    from .locked_math import SOURCE_BUNDLE_SHA256
    verification=ROOT/'validation/locked_reference_validation.json'
    if not p.get('baseline_verified') or p.get('reference_bundle_sha256')!=SOURCE_BUNDLE_SHA256 or not verification.exists():raise ValueError('缺锁定源码逐拍核对回执')
    receipt=load_json(verification)
    from .common import sha_file
    if (not receipt.get('all_passed') or receipt.get('locked_math_sha256')!=sha_file(ROOT/'src/h_group/locked_math.py')
            or receipt.get('controller_wrapper_sha256')!=sha_file(ROOT/'src/h_group/control_math.py')):raise ValueError('锁定源码逐拍核对已失效，请重验')
    return cfg

class Calibration:
    def __init__(self,data):
        self.data=copy.deepcopy(data);self.id=str(data.get('calibration_id','UNCONFIGURED'));self.valid=False;self.reason='not_configured';self.gains=None
        if not data.get('valid'):return
        try:
            if data.get('input_units')!='visual_um' or data.get('output_units')!='base_um':raise ValueError('单位必须visual_um→base_um')
            if data.get('board_inner_corners')!=[11,8] or data.get('square_mm')!=3.:raise ValueError('棋盘格参数与E跟踪器不一致')
            g=np.asarray(data['G_visual_rows_robot_columns'],float)
            if g.shape!=(2,2) or not np.isfinite(g).all():raise ValueError('矩阵必须为有限2×2，空模板不是单位阵')
            self.gains=ProbeGains(gain={'X':{'x':g[0,0],'y':g[1,0]},'Y':{'x':g[0,1],'y':g[1,1]}})
            inverse_probe_matrix(self.gains)
            if np.linalg.cond(g)>min(10.,float(data.get('max_condition',10.))):raise ValueError('矩阵条件数超限')
            if not self.id or self.id=='UNCONFIGURED':raise ValueError('缺标定ID')
            self.valid=True;self.reason=''
        except (KeyError,TypeError,ValueError,RuntimeError) as exc:self.reason=str(exc)
    def convert(self,shift_mm):
        if not self.valid or shift_mm is None:return None
        arr=np.asarray(shift_mm,float)
        if arr.shape!=(2,) or not np.isfinite(arr).all():return None
        xy=visual_to_robot_xy({'x':float(arr[0])*1000.,'y':float(arr[1])*1000.},self.gains)
        return (xy['X'],xy['Y'])
    def require_field(self):
        if not self.valid or self.data.get('kind')!='field' or not all(self.data.get(k) for k in ['date','placement_id','camera_serial']):
            raise ValueError('正式硬件影子试次需要有效现场标定。填写configs/h_xy_calibration.json的G、ID、日期、相机/摆位；未标定可选硬件静止标定采集或离线模式。'+self.reason)
