import argparse,json
from .configuration import Request,read_config
from .runner import run_trial
from .common import ROOT,load_json
def main():
    p=argparse.ArgumentParser(description='H R4 SHADOW only; manual field-verified session recovery is available in the UI')
    p.add_argument('--ui',action='store_true');p.add_argument('--mode',choices=['practice','replay','hardware'],default='practice')
    p.add_argument('--offline-showcase',default='',help='Developer acceptance: fake devices only, save three home screenshots and exit')
    p.add_argument('--band',choices=['standard','gentle'],default='standard');p.add_argument('--config',default='')
    p.add_argument('--batch',choices=['A','B']);p.add_argument('--registration',default='')
    p.add_argument('--calibration',default='');p.add_argument('--video',default='');p.add_argument('--sidecar',default='');p.add_argument('--robot-log',default='')
    p.add_argument('--replay-example',action='store_true');p.add_argument('--output-root',default='');p.add_argument('--capture-only',action='store_true')
    args=p.parse_args()
    if args.offline_showcase:
        import runpy
        runpy.run_path(str(ROOT/'tools/auto_home_showcase.py'))['run'](args.offline_showcase);return
    if args.ui:
        from .ui import launch
        launch();return
    if not args.config:args.config='configs/h_yz_config.json' if args.mode=='hardware' or args.batch else 'configs/h_config.json'
    if (args.mode=='hardware' or args.batch) and read_config(args.config).get('experiment_plane')!='YZ':p.error('现场硬件入口使用YZ配置；旧XY仅供历史回放和离线配置回归')
    if args.batch:
        from .batch import field_context
        from .characteristic_batch import CharacteristicRunner
        if not args.registration or not args.calibration:p.error('YZ批次需要--registration和--calibration')
        context=field_context(args.config,args.calibration,args.output_root,motion=True)
        def notify(name,value):
            if name=='group_wait':
                print(value['button']+'\n'+value['detail'])
                if input('输入 RUN GROUP 仅授权本组：').strip()=='RUN GROUP':batch.authorize_group(value['index'],value['token'])
                else:batch.cancel()
        batch=CharacteristicRunner(context,args.batch,load_json(args.registration),grouped=True,notify=notify)
        try:
            batch.prepare()
            if batch.summary['state']!='ready':print(json.dumps(batch.summary,ensure_ascii=False));raise SystemExit(1)
            from .grouped_runs import group_display
            first=group_display(batch.plan,batch.groups[0]);print(first['button']+'\n'+first['detail'])
            if input('输入 RUN GROUP 仅授权第一组：').strip()!='RUN GROUP':batch.cancel();return
            batch.authorize_group(0,batch.group_gate.token);batch.approve();batch.run();print(json.dumps(batch.summary,ensure_ascii=False,indent=2))
        finally:batch.close_session()
        return
    request=Request(mode=args.mode,band=args.band,config_path=args.config,calibration_path=args.calibration,replay_video=args.video,replay_sidecar=args.sidecar,replay_robot_log=args.robot_log,output_root=args.output_root,capture_only=args.capture_only)
    if args.replay_example:
        e=load_json(ROOT/'configs/h_replay_example.json');request.mode='replay';request.replay_video=e['video'];request.replay_sidecar=e['sidecar'];request.replay_robot_log=e['robot_log'];request.replay_start_index=e['start_index'];request.replay_end_index=e['end_index_exclusive']
    def confirm(prompt):
        word='NOMINAL Y' if read_config(args.config).get('experiment_plane')=='YZ' else 'NOMINAL X'
        return input(prompt+'\nType '+word+' to confirm: ').strip()==word
    result=run_trial(request,confirm=confirm);print(json.dumps(result,ensure_ascii=False,indent=2))
    if result['outcome']=='failed':raise SystemExit(1)
