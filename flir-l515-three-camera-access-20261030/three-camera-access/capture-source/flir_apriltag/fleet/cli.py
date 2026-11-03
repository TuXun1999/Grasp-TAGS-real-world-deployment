"""Fleet control, interactive calibration and offline replay entry points."""
import argparse
import json
from pathlib import Path
import shutil
import socket
import sys
import time
import cv2
from .common import ROOT,atomic_json,provenance,envelope
from .config import load,bundle


def names(cfg,value):
    result=list(cfg['cameras']) if value=='all' else value.split(',')
    if not result or len(set(result))!=len(result) or any(n not in cfg['cameras'] for n in result):raise ValueError('Unknown/duplicate camera selection')
    return result


def track_main(argv=None):
    p=argparse.ArgumentParser(description='Unified camera observations and 3D tracking')
    p.add_argument('action',choices=['run','serve','replay','status','normalize-exposure'],default='status',nargs='?')
    p.add_argument('--config',type=Path);p.add_argument('--out',type=Path);p.add_argument('--cameras',default='all');p.add_argument('--seconds',type=float,default=1200)
    p.add_argument('--allow-provisional',action='store_true');p.add_argument('--calibration',type=Path);p.add_argument('--image',type=Path);p.add_argument('--camera',default='flir-12mp');p.add_argument('--mode',choices=['local','offload','compare']);p.add_argument('--format',choices=['native','gray8'])
    a=p.parse_args(argv);cfg=load(a.config)
    if a.calibration:
        from .config import select_calibration
        select_calibration(cfg,a.calibration)
    if not 0<a.seconds<=3600:raise ValueError('Runtime must be0–3600seconds')
    if a.mode:
        for c in cfg['cameras'].values():c['mode']=a.mode;c['primary']='local' if a.mode=='compare' else a.mode
    if a.format:
        for c in cfg['cameras'].values():c['transfer_format']=a.format
    if a.action=='status':
        from .client import Client
        print(json.dumps(Client(f'http://{cfg["bind"]}:{cfg["port"]}').status(),indent=2));return
    if a.action=='replay':
        if not a.image:raise ValueError('--image required')
        from .detection import Detector
        import numpy as np
        camera=cfg['cameras'][a.camera];image=cv2.imread(str(a.image),cv2.IMREAD_GRAYSCALE)
        if image is None:raise ValueError('Cannot read replay image')
        f=envelope(a.camera,'replay',1,list(image.shape[::-1]),'gray8',image.shape[1],time.monotonic_ns(),calibration_id=camera['intrinsics_id'],time_sigma_ns=0)
        detector=Detector();a1=detector.process(f,image.tobytes(),'local',camera['intrinsics'],cfg['tags']);a2=detector.process(f,image.tobytes(),'offload',camera['intrinsics'],cfg['tags'])
        print(json.dumps(dict(local=a1,offload=a2,matching_tags=a1['tags']==a2['tags']),indent=2));return
    if not a.out:raise ValueError('--out required')
    if a.action=='normalize-exposure':
        if a.seconds>300:a.seconds=180
        from .exposure import normalize
        normalize(cfg,a.out,names(cfg,a.cameras),a.seconds,a.config)
    elif a.action=='run':
        from .session import run
        run(cfg,a.out,names(cfg,a.cameras),a.seconds,allow_provisional=a.allow_provisional)
    else:
        from .service import Service
        import signal,threading
        provenance(a.out,vars(a)|dict(out=str(a.out),config=str(a.config)));service=Service(cfg,a.out,bundle(ROOT/cfg['active_calibration']),a.allow_provisional);service.start()
        for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda *_:service.stop.set())
        try:service.stop.wait(a.seconds)
        finally:service.close()


def calibrate_main(argv=None):
    p=argparse.ArgumentParser(description='Training ENTER validation ENTER finish; no automatic activation')
    p.add_argument('action',choices=['record','solve','activate','pilot','align-world'])
    p.add_argument('--config',type=Path);p.add_argument('--out',type=Path);p.add_argument('--run',type=Path)
    p.add_argument('--mode',choices=['extrinsics','intrinsics','both'],default='extrinsics');p.add_argument('--reference',default='flir-12mp')
    p.add_argument('--cameras',default='all');p.add_argument('--seconds',type=float,default=1200);p.add_argument('--transform',type=Path)
    p.add_argument('--capture-only',action='store_true',help='Record the two phases without fitting; saved data can be solved later')
    a=p.parse_args(argv);cfg=load(a.config)
    if a.action in ('record','pilot'):
        if not a.out:raise ValueError('--out required')
        if not 1<=a.seconds<=1200:raise ValueError('Recording runtime1–1200seconds')
        profile=cfg.get('calibration_recording',{})
        for c in cfg['cameras'].values():
            if c['kind']=='flir':c['fps']=profile.get('flir_fps',4)
            c['preview_width']=profile.get('preview_width',1280);c['preview_hz']=profile.get('preview_hz',1)
        from .session import run
        run(cfg,a.out,names(cfg,a.cameras),a.seconds,True,a.action=='pilot',a.reference,a.mode,solve_after=not a.capture_only)
    elif a.action=='solve':
        from .calibration import solve
        print(json.dumps(solve(a.run,cfg,a.mode,a.reference),indent=2))
    elif a.action=='activate':
        from .calibration import activate
        print(json.dumps(dict(activation_epoch=activate(a.run,ROOT/cfg['active_calibration']))))
    else:
        if not a.run or not a.transform:raise ValueError('--run and --transform required')
        # An explicit alignment artifact is separate; historical priors never become accepted by copying.
        data=json.loads(a.transform.read_text());b=json.loads((a.run/'calibration.json').read_text())
        if data.get('tag_id')!=2 or data.get('size_m')!=.146 or 'T_world_reference' not in data:raise ValueError('Expected explicit146mm tag2 alignment artifact')
        atomic_json(a.run/'world-alignment.json',data|dict(reference=b['reference'],calibration_id=b['id']))


def node_main(argv=None):
    p=argparse.ArgumentParser();p.add_argument('action',choices=['preflight','source']);p.add_argument('--host',choices=['rpm','cs0','cs1'],required=True)
    p.add_argument('--config',type=Path);p.add_argument('--out',type=Path);p.add_argument('--seconds',type=float,default=1200);p.add_argument('--record',action='store_true');p.add_argument('--cameras',default='all')
    a=p.parse_args(argv)
    if a.action=='preflight':
        from .source import cpu_temperature
        print(json.dumps(dict(host=socket.gethostname(),cpu_c=cpu_temperature(required=False),free_bytes=shutil.disk_usage(ROOT).free,cv2=cv2.__version__,python=sys.version,source_present=True)));return
    if not 0<a.seconds<=3600:raise ValueError('Source runtime0–3600seconds')
    cfg=load(a.config)
    if a.record:
        for c in cfg['cameras'].values():c['mode']='local';c['primary']='local'
    from .source import run_source
    run_source(cfg,a.host,a.out,a.seconds,a.record,names(cfg,a.cameras))

if __name__=='__main__':
    action=sys.argv.pop(1)
    {'track':track_main,'calibrate':calibrate_main,'node':node_main}[action]()
