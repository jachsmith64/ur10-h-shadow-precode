from importlib import import_module
from pathlib import Path
from . import VENDOR_DIR
def vendor_module(name):
    if name not in ('camera','config','robot','calibration','analyze'): raise ValueError(name)
    module=import_module('.vendor.'+name,package=__package__)
    if Path(module.__file__).resolve().parent != VENDOR_DIR.resolve(): raise RuntimeError('wrong H-local vendor')
    return module
