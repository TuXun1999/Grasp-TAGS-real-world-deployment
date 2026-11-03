#!/usr/bin/env python3
"""Prepare a separate200/120mm profile; no camera or live-registry operations."""
import argparse,json
from pathlib import Path
here=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args()
if a.out.exists():p.error('Output must not exist')
cfg=json.loads((here/'profile-template.json').read_text());cfg['tags']=json.loads((here/'targets.json').read_text())['tags'];cfg.pop('target_registry',None);cfg['active_calibration']=str(here/'extrinsics-and-intrinsics.json');cfg['calibration_locked']=True
with a.out.open('x') as f:json.dump(cfg,f,indent=2);f.write('\n')
print(json.dumps(dict(profile=str(a.out.resolve()),tag7_m=.200,tag1_m=.120,camera_operations=False)))
