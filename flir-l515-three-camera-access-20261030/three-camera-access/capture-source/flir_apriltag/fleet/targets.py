"""Validated local target metadata; importing this module never opens a camera."""
import hashlib
import json
import math
from pathlib import Path


def metric_signature(target):
    if target is None:return None
    return (target.get('size_m'),target.get('size_sigma_m',.0005),target.get('metric_enabled',True),
            target.get('family','tag36h11'),target.get('physical_target'))


def load_registry(path):
    with Path(path).open('rb') as stream:raw=stream.read(256*1024+1)
    if len(raw)>256*1024:raise ValueError('Target registry exceeds256KiB')
    document=json.loads(raw)
    if isinstance(document,dict) and (type(document.get('schema',1)) is not int or document.get('schema',1)!=1):raise ValueError('Unsupported target registry schema')
    tags=document.get('tags') if isinstance(document,dict) else None
    if not isinstance(tags,dict):raise ValueError('Target registry requires a tags object')
    for key,target in tags.items():
        if not isinstance(key,str) or not key.isdecimal() or str(int(key))!=key:
            raise ValueError('Target IDs must be canonical nonnegative integers')
        if not isinstance(target,dict):raise ValueError('Target entry must be an object: '+key)
        if 'metric_enabled' in target and not isinstance(target['metric_enabled'],bool):
            raise ValueError('metric_enabled must be boolean: '+key)
        if target.get('family','tag36h11')!='tag36h11':raise ValueError('Unsupported target family: '+key)
        for name in ('size_m','size_sigma_m'):
            value=target.get(name,0.0005 if name=='size_sigma_m' else None)
            if name=='size_m' and value is None and target.get('metric_enabled') is False:continue
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:
                raise ValueError('Invalid '+name+' for tag '+key)
    return tags,hashlib.sha256(raw).hexdigest()
