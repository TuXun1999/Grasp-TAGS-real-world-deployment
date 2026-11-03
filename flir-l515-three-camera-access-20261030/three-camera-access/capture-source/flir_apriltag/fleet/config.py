"""Static inventory; factory intrinsics are not camera-to-fleet extrinsics."""
import json
import math
from pathlib import Path
from .common import ROOT,digest
from .geometry import normalize_calibration


def load(path=None):
    cfg=json.loads(Path(path or ROOT/'config/fleet-tracking.json').read_text())
    cfg.setdefault('cpu_temperature_limit_c',None)
    limit=cfg['cpu_temperature_limit_c']
    if limit is not None and (isinstance(limit,bool) or not isinstance(limit,(int,float)) or not math.isfinite(limit) or limit<=0):
        raise ValueError('cpu_temperature_limit_c must be null (disabled) or a finite positive number')
    for name,c in cfg['cameras'].items():
        p=Path(c['intrinsics_path']);p=p if p.is_absolute() else ROOT/p
        if p.exists():c['intrinsics']=normalize_calibration(json.loads(p.read_text()));c['intrinsics_id']=digest(p)
        elif 'intrinsics' not in c:raise ValueError('Missing intrinsics: '+str(p))
        c.setdefault('name',name)
    overrides=ROOT/'config/fleet-intrinsics-active.json'
    if overrides.exists() and not cfg.get('calibration_locked'):
        active=json.loads(overrides.read_text())
        for name,c in active.get('cameras',{}).items():
            if name in cfg['cameras']:
                cfg['cameras'][name]['intrinsics']=c['intrinsics'];cfg['cameras'][name]['intrinsics_id']=c['intrinsics_id']
    if cfg.get('target_registry'):
        from .targets import load_registry
        cfg['tags'],_=load_registry(ROOT/cfg['target_registry'])
    return cfg


def bundle(path):return json.loads(Path(path).read_text()) if path and Path(path).exists() else None


def select_calibration(cfg,path):
    """Select one geometry/intrinsic version for this run, without activation."""
    path=Path(path).resolve();selected=bundle(path)
    if not selected or not selected.get('cameras'):raise ValueError('Selected calibration has no camera geometry')
    for name,c in selected['cameras'].items():
        if name not in cfg['cameras']:continue
        current=cfg['cameras'][name]
        if current['intrinsics']['image_size']!=c['intrinsics']['image_size']:raise ValueError('Selected calibration/profile mismatch: '+name)
        current.update(intrinsics=c['intrinsics'],intrinsics_id=c['intrinsics_id'],intrinsics_path='__embedded__')
    cfg.update(active_calibration=str(path),calibration_locked=True)
    return selected
