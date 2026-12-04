from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
import copy,math,numpy as np
from .common import ROOT,load_json,resolve,finite
from .a_mapping import ProbeGains
from .plane_calibration import inverse_finite,project,pair,ACCURACY_NOTE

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
    if set(cfg)-{'experiment_plane','base_axes','batch_origin','save_trial_raw'}!=known or cfg.get('experiment_plane','XY') not in ('XY','YZ'):raise ValueError('H配置字段不匹配；没有补偿发送开关。')
    if 'save_trial_raw' in cfg and (cfg.get('experiment_plane')!='YZ' or type(cfg['save_trial_raw']) is not bool):
        raise ValueError('save_trial_raw 仅用于 H YZ，必须为布尔值')
    if 'batch_origin' in cfg and (cfg.get('experiment_plane')!='YZ' or len(cfg['batch_origin'])!=6 or not all(finite(v) for v in cfg['batch_origin'])):raise ValueError('批次O无效')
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

def yz_lightweight_capture(cfg, site):
    return cfg.get('experiment_plane')=='YZ' and (not cfg.get('save_trial_raw',False) or site['camera'].get('save_raw') is False)

def require_yz_binding(cfg,site,calibration=None,*,label='YZ现场配置',motion=True):
    if cfg.get('experiment_plane')!='YZ' or cfg.get('base_axes')!=['Y','Z']:
        raise ValueError(label+'：必须显式 experiment_plane=YZ、base_axes=[Y,Z]；旧配置仅供历史离线分析')
    if site.get('camera',{}).get('serial')!='DA8770877':raise ValueError(label+'：现场相机配置必须绑定DA8770877')
    if calibration is not None:
        cal=calibration if isinstance(calibration,Calibration) else Calibration(calibration)
        if motion:cal.require_field('YZ')
        elif any(cal.data.get(k)!=v for k,v in [('plane','YZ'),('base_axes',['Y','Z']),('camera_serial','DA8770877')]):raise ValueError(label+'：静止采集模板的平面/轴序/相机绑定不符')

class Calibration:
    def __init__(self,data):
        self.data=copy.deepcopy(data);self.id=str(data.get('calibration_id','UNCONFIGURED'));self.valid=False;self.reason='not_configured';self.gains=None
        self.model=data.get('model','G');self.accuracy_note=ACCURACY_NOTE;self.last_conversion_reason='';self.condition_number=None
        if not data.get('valid'):return
        try:
            expected='absolute_pixel' if self.model=='perspective' else 'visual_um'
            if self.model not in ('G','perspective'):raise ValueError('未知标定模型')
            if data.get('input_units')!=expected or data.get('output_units')!='base_um':raise ValueError('标定输入/输出单位与模型不一致')
            if data.get('board_inner_corners')!=[11,8] or data.get('square_mm')!=3.:raise ValueError('棋盘格参数与E跟踪器不一致')
            if self.model=='perspective' and not data.get('marker_definition'):raise ValueError('透视模型缺绝对像素标志定义')
            if data.get('marker_definition'):
                from .plane_calibration import MARKER,COORDINATES
                if data['marker_definition']!=MARKER or data.get('pixel_coordinate_system')!=COORDINATES:raise ValueError('未知绝对像素标志或坐标系，不能换算')
            if self.model=='perspective':
                matrix=np.asarray(data['H_pixel_to_base_mm'],float);inverse_finite(matrix,(3,3));self.h=matrix
            else:
                matrix=np.asarray(data['G_visual_rows_robot_columns'],float);self.inverse_g=inverse_finite(matrix,(2,2))
                self.gains=ProbeGains(gain={'X':{'x':matrix[0,0],'y':matrix[1,0]},'Y':{'x':matrix[0,1],'y':matrix[1,1]}})
                if data.get('marker_definition') and (not finite(data.get('visual_mm_per_pixel')) or data['visual_mm_per_pixel']<=0):raise ValueError('缺标志坐标对应的视觉尺度')
            condition=float(np.linalg.cond(matrix));self.condition_number=condition if np.isfinite(condition) else None
            if not self.id or self.id=='UNCONFIGURED':raise ValueError('缺标定ID')
            self.valid=True;self.reason=''
        except (KeyError,TypeError,ValueError,RuntimeError) as exc:self.reason=str(exc)
    def convert(self,shift_mm,*,marker_px=None,reference_px=None,image_shape=None):
        self.last_conversion_reason=''
        if not self.valid:self.last_conversion_reason=self.reason;return None
        if self.data.get('marker_definition'):
            from .plane_calibration import MARKER,COORDINATES
            if self.data['marker_definition']!=MARKER or self.data.get('pixel_coordinate_system')!=COORDINATES:
                self.last_conversion_reason='未知绝对标志/像素坐标系';return None
            settings=self.data.get('image_settings',{})
            if image_shape is not None and settings.get('resolution_wh') and list(image_shape[::-1])!=settings['resolution_wh']:
                self.last_conversion_reason='图像分辨率与标定坐标系不同，请重选或重标';return None
            current,reference=pair(marker_px),pair(reference_px)
            if current is None or reference is None:self.last_conversion_reason='缺当前或本趟参考的绝对像素标志';return None
            if self.model=='perspective':
                a,b=project(self.h,current),project(self.h,reference)
                if a is None or b is None:self.last_conversion_reason='投影分母为零或投影非有限';return None
                out=(a-b)*1000.
            else:out=self.inverse_g@((current-reference)*self.data['visual_mm_per_pixel']*1000.)
        else:
            arr=pair(shift_mm)
            if arr is None:self.last_conversion_reason='缺有限视觉位移';return None
            with np.errstate(over='ignore',invalid='ignore'):out=self.inverse_g@(arr*1000.)
        if not np.isfinite(out).all():self.last_conversion_reason='换算结果非有限';return None
        return tuple(float(v) for v in out)
    def require_field(self,plane=None):
        if plane=='YZ' and self.data.get('camera_serial')!='DA8770877':raise ValueError('YZ现场相机须为DA8770877；其他相机模型仅供历史分析')
        if plane and (self.data.get('plane')!=plane or self.data.get('base_axes')!=(['Y','Z'] if plane=='YZ' else ['X','Y'])):
            raise ValueError('现场标定平面/轴顺序不匹配；历史或缺plane模型不能用于新的YZ现场')
        if not self.valid or self.data.get('kind')!='field' or not all(self.data.get(k) for k in ['date','placement_id','camera_serial']):
            raise ValueError('正式硬件影子试次需要可计算的现场标定。请用“首次／重新标定”或选择同摆位已有现场标定；未标定可静止采集或离线演练。'+self.reason)
