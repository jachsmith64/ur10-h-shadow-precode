"""Offline coefficient fit from externally known relative X/Y displacements.
No hardware connection or motion implementation exists in this script.
"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent/'src'))
import argparse,numpy as np
from h_group.common import load_json,save_json,ROOT
from h_group.configuration import Calibration
def fit(data):
    s=data['samples'];base=np.array([r['base_um'] for r in s],float);visual=np.array([r['visual_shift_mm'] for r in s],float)*1000
    if base.ndim!=2 or base.shape[1]!=2 or len(base)<4 or visual.shape!=base.shape or not np.isfinite(base).all() or not np.isfinite(visual).all():raise ValueError('至少四份同参考X/Y已知位移样本，字段base_um[2]和visual_shift_mm[2]')
    if np.linalg.matrix_rank(base)<2:raise ValueError('缺独立X和Y方向样本，不能只用X直线拟合二维矩阵')
    g=np.linalg.lstsq(base,visual,rcond=None)[0].T
    out=load_json(ROOT/'configs/h_xy_calibration.json');out.update({k:data[k] for k in ['calibration_id','date','camera_serial','placement_id']});out.update(valid=True,G_visual_rows_robot_columns=g.tolist(),validated_known_displacements=s)
    c=Calibration(out)
    if not c.valid:raise ValueError(c.reason)
    out['fit_residual_visual_um']=float(np.sqrt(np.mean(np.sum((base@g.T-visual)**2,axis=1))));return out
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('samples');p.add_argument('--output',required=True);a=p.parse_args()
    target=Path(a.output)
    if target.exists():raise SystemExit('输出文件已存在，请另存并核对后手动替换现场标定文件。')
    save_json(target,fit(load_json(a.samples)));print(target)
