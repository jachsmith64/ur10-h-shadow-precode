import argparse,json
from .configuration import Request
from .runner import run_trial
from .common import ROOT,load_json
def main():
    p=argparse.ArgumentParser(description='H R4 SHADOW only; manual field-verified session recovery is available in the UI')
    p.add_argument('--ui',action='store_true');p.add_argument('--mode',choices=['practice','replay','hardware'],default='practice')
    p.add_argument('--band',choices=['standard','gentle'],default='standard');p.add_argument('--config',default='configs/h_config.json')
    p.add_argument('--calibration',default='');p.add_argument('--video',default='');p.add_argument('--sidecar',default='');p.add_argument('--robot-log',default='')
    p.add_argument('--replay-example',action='store_true');p.add_argument('--output-root',default='');p.add_argument('--capture-only',action='store_true')
    args=p.parse_args()
    if args.ui:
        from .ui import launch
        launch();return
    request=Request(mode=args.mode,band=args.band,config_path=args.config,calibration_path=args.calibration,replay_video=args.video,replay_sidecar=args.sidecar,replay_robot_log=args.robot_log,output_root=args.output_root,capture_only=args.capture_only)
    if args.replay_example:
        e=load_json(ROOT/'configs/h_replay_example.json');request.mode='replay';request.replay_video=e['video'];request.replay_sidecar=e['sidecar'];request.replay_robot_log=e['robot_log'];request.replay_start_index=e['start_index'];request.replay_end_index=e['end_index_exclusive']
    def confirm(prompt):return input(prompt+'\nType NOMINAL X to confirm: ').strip()=='NOMINAL X'
    result=run_trial(request,confirm=confirm);print(json.dumps(result,ensure_ascii=False,indent=2))
    if result['outcome']=='failed':raise SystemExit(1)
