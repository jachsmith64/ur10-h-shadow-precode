import sys
sys.dont_write_bytecode=True
from runtime_location import prepare_runtime,storage_report
ROOT=prepare_runtime(__file__)
sys.path.insert(0,str(ROOT/'src'))
if '--storage-probe' in sys.argv:
    import json
    from h_group.configuration import read_config
    read_config('configs/h_yz_config.json')
    print(json.dumps(storage_report(),ensure_ascii=False,indent=2))
    raise SystemExit(0)
from h_group.cli import main
if __name__=='__main__':main()
