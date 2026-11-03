"""Process-isolated Kinect SDK owners with coordinated all-reader teardown.

Uses the same spawn/stop/quiescent/release ownership pattern as run-pair.
The parent owns both serial locks and never opens an SDK device during capture.
"""
from contextlib import ExitStack
import fcntl
import json
import multiprocessing as mp
from pathlib import Path
import signal
import sys
import time
import traceback

from .common import ROOT,Budget,atomic_json,provenance


def camera_child(cfg,name,out,record,coordinator,slot):
    from .source import Processor,kinect
    from .clock import HostSync
    stop=coordinator['stop'];errors=[];out=Path(out)
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:stop.set())
    sync=HostSync(cfg['bind'],cfg['clock_port'],out/(name+'-clock-exchanges.jsonl'));sync.start()
    processor=None
    try:
        processor=Processor(cfg,name,out,stop,sync,Budget(cfg['hosts']['cs0']['budget_mbps']/len(coordinator['quiescent'])),record)
        barriers=dict(startup=coordinator['opened'],started=coordinator['started'],
            quiescent=coordinator['quiescent'],release=coordinator['release'],slot=slot)
        if not stop.is_set():kinect(name,cfg,out,stop,processor.publish,barriers)
    except Exception as e:
        errors.append(traceback.format_exc());stop.set()
        if hasattr(e,'frame_buffer'):
            (out/(name+'-native-failed.bin')).write_bytes(e.frame_buffer)
            atomic_json(out/(name+'-native-failed.json'),e.frame_diagnostics)
    finally:
        coordinator['quiescent'][slot]=1
        if processor:
            try:processor.close()
            except Exception:errors.append(traceback.format_exc());stop.set()
        sync.close()
        atomic_json(out/(name+'-child-completion.json'),dict(state='failed' if errors else 'complete',errors=errors,reader_quiescent=True))
    raise SystemExit(1 if errors else 0)


def run_group(cfg,out,seconds,record,names):
    from .source import enforce_cpu_temperature
    out=Path(out);selected=[n for n,c in cfg['cameras'].items() if c['host']=='cs0' and (names is None or n in names)]
    if not selected:raise ValueError('No selected Kinect cameras')
    provenance(out,dict(host='cs0',seconds=seconds,record=record,cameras=selected,configuration=cfg,
        ownership='one spawned SDK owner per camera; parent coordinates all-reader close'))
    ctx=mp.get_context('spawn');coordinator=dict(stop=ctx.Event(),release=ctx.Event(),
        opened=ctx.Barrier(len(selected)),started=ctx.Barrier(len(selected)),quiescent=ctx.Array('b',len(selected)))
    children=[];errors=[];events=[]
    def event(name,**details):
        events.append(dict(event=name,monotonic_ns=time.monotonic_ns(),details=details));atomic_json(out/'group-lifecycle.json',events)
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:coordinator['stop'].set())
    with ExitStack() as stack:
        for serial in ['000249614612','000164314712']:
            lock=stack.enter_context(open('/tmp/azure-kinect-'+serial+'.lock','a'));fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        enforce_cpu_temperature(cfg,'Kinect group preflight')
        for i,name in enumerate(selected):
            child=ctx.Process(target=camera_child,args=(cfg,name,out,record,coordinator,i),name='fleet-'+name);child.start();children.append(child)
        event('sdk_owners_started',pids=[c.pid for c in children],cameras=selected)
        start=time.monotonic();next_health=0;released=False
        try:
            while any(c.is_alive() for c in children):
                now=time.monotonic();enforce_cpu_temperature(cfg,'Kinect group runtime')
                if now-start>=seconds:coordinator['stop'].set()
                if any(c.exitcode is not None and c.exitcode!=0 for c in children):coordinator['stop'].set()
                if not released and all(coordinator['quiescent'][i] or c.exitcode is not None for i,c in enumerate(children)):
                    event('all_readers_quiescent',exitcodes=[c.exitcode for c in children]);coordinator['release'].set();released=True
                if now>=next_health and not coordinator['stop'].is_set():
                    for name in selected:
                        path=out/(name+'-status.json')
                        if path.exists():
                            status=json.loads(path.read_text())
                            if now-status['last_processed_monotonic_s']>5:raise RuntimeError(name+' processing stale5s')
                        elif now-start>60:raise RuntimeError(name+' processing startup deadline60s')
                    next_health=now+.5
                time.sleep(.02)
        except Exception:
            errors.append(traceback.format_exc());coordinator['stop'].set()
        finally:
            coordinator['stop'].set();deadline=time.monotonic()+30
            while any(c.is_alive() for c in children) and time.monotonic()<deadline:
                if all(coordinator['quiescent'][i] or c.exitcode is not None for i,c in enumerate(children)):coordinator['release'].set()
                for child in children:child.join(.05)
            if any(c.is_alive() for c in children):errors.append('Kinect child did not stop; owned unit requires attention')
            for name,child in zip(selected,children):
                path=out/(name+'-child-completion.json')
                result=json.loads(path.read_text()) if path.exists() else dict(errors=['Missing child completion'])
                errors.extend(result.get('errors',[]))
                if child.exitcode!=0:errors.append(name+' child exit='+str(child.exitcode))
            event('sdk_owners_closed',pids=[c.pid for c in children],exitcodes=[c.exitcode for c in children])
            if not any(c.is_alive() for c in children):
                # Post-group control audit only after all SDK processes exited.
                try:
                    sys.path.insert(0,str(ROOT/'standalone/azure-kinect-fleet'));from device import Device
                    for name in selected:
                        path=out/(name+'-controls-before.json')
                        if not path.exists():continue
                        before=json.loads(path.read_text());camera=cfg['cameras'][name]
                        device=Device(camera['serial'],camera.get('sdk_index',0 if name=='kinect-1' else 1))
                        try:after=device.query('controls')
                        finally:device.close()
                        differences=[b['name'] for b,a in zip(before,after) if b['supported'] and (b['mode']!=a['mode'] or (b['mode']==1 and b['value']!=a['value']))]
                        atomic_json(out/(name+'-controls-restored.json'),dict(restored=not differences,differences=differences,before=before,after=after))
                        if differences:raise RuntimeError(name+' controls differ after group close')
                except Exception:errors.append(traceback.format_exc())
    atomic_json(out/'completion.json',dict(state='failed' if errors else 'complete',errors=errors,cameras=selected,automatic_retry=False,process_isolated=True))
    if errors:raise RuntimeError('\n'.join(errors))
