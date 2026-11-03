"""Bounded five-sensor emission experiment; stationary relative depth comparisons.

All SDK calls for a host belong to its single owner thread. HTTP only queues
commands. Kinect readers are quiescent during every start/stop/profile change.
"""
from contextlib import ExitStack
from collections import deque
import fcntl
import itertools
import json
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import queue
import random
import shutil
import signal
import subprocess
import sys
import threading
import time
import traceback
from urllib.request import Request,urlopen,build_opener,ProxyHandler
import uuid
import cv2
import numpy as np
from .common import ROOT,atomic_json,provenance,digest
from .source import cpu_temperature,enforce_cpu_temperature

CAMERAS=['kinect-1','kinect-2','d415-1083','d415-8342','l515']
PORT=8796


class KinectGroup:
    def __init__(self,cfg,out,stack):
        sys.path.insert(0,str(ROOT/'standalone/azure-kinect-fleet'))
        from device import Device
        self.devices={};self.temperatures={};self.last_temperature={};self.modes={};self.epochs={};self.out=out
        self.started=time.monotonic()
        try:
            for i,name in enumerate(CAMERAS[:2]):
                c=cfg['cameras'][name]
                lock=stack.enter_context(open('/tmp/azure-kinect-'+c['serial']+'.lock','a'));fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                dev=Device(c['serial'],c.get('sdk_index',i));self.devices[name]=dev
                atomic_json(out/(name+'-controls-before.json'),dev.original_controls)
            self.set_active([])
        except Exception:
            self.close();raise
    def set_active(self,active):
        # No background reader or outstanding SDK image exists at this boundary.
        # Restart both members when either mode changes, then discard settling.
        desired={n:('nfov' if n in active else 'passive_ir') for n in self.devices}
        if desired==self.modes:return
        for name,dev in self.devices.items():
            factory=dev.start(dict(color='720p',depth=desired[name],fps=30,imu=True))
            atomic_json(self.out/(name+'-'+desired[name]+'-factory.json'),factory)
            self.epochs[name]=uuid.uuid4().hex
        self.modes=desired;self.started=time.monotonic()
    def controls(self):return {n:dict(active=self.modes[n]=='nfov',mode=self.modes[n],epoch=self.epochs[n]) for n in self.devices}
    def freeze(self,name):return None
    def read(self):
        result=[];now=time.monotonic()
        for name,dev in self.devices.items():
            im=dev.read(timeout_ms=0)
            if im is None:continue
            m=im['meta'];t=m['temperature_c']
            if t is None:t=im['imu'].get('temperature_c')
            if t is not None:
                if not np.isfinite(t) or t>=80:raise RuntimeError(f'{name} temperature invalid/high: {t}')
                self.temperatures[name]=float(t);self.last_temperature[name]=now
            if name not in self.temperatures:
                if now-self.started>5:raise RuntimeError(name+' missing initial temperature5s')
                continue
            if now-self.last_temperature[name]>5:raise RuntimeError(name+' missing temperature5s')
            active=self.modes[name]=='nfov';depth=im['depth']
            stamp=m['device_timestamps_us'][1 if active else 2]
            meta=dict(frame_id=stamp,timestamp=stamp,epoch=self.epochs[name],temperature_c=self.temperatures[name],
                temperature_age_s=now-self.last_temperature[name],native=m,active=active,mode=self.modes[name],depth_scale_m=.001)
            result.append((name,depth,im['ir'],None,meta))
        return result
    def close(self):
        errors=[]
        for name,dev in self.devices.items():
            try:dev.close()
            except Exception as e:errors.append(name+': '+str(e))
        # Audit only after both SDK owners are closed.
        from device import Device
        for i,name in enumerate(self.devices):
            try:
                old=json.loads((self.out/(name+'-controls-before.json')).read_text());d=Device(self.devices[name].info['serial'],i)
                try:new=d.query('controls')
                finally:d.close()
                diff=[b['name'] for b,a in zip(old,new) if b['supported'] and (b['mode']!=a['mode'] or (b['mode']==1 and b['value']!=a['value']))]
                atomic_json(self.out/(name+'-controls-restored.json'),dict(restored=not diff,differences=diff))
                if diff:errors.append(name+': controls differ '+str(diff))
            except Exception as e:errors.append(name+': audit '+str(e))
        if errors:raise RuntimeError('; '.join(errors))


class RealSenseGroup:
    def __init__(self,cfg,out,stack):
        sys.path.insert(0,str(ROOT/'standalone/realsense-fleet'))
        import pyrealsense2 as rs
        from device_access import access
        self.rs=rs;self.out=out;self.pipes={};self.sensors={};self.before={};self.fixed={};self.epochs={};self.active=[];self.names=CAMERAS[2:]
        self.temperature={};self.temperature_seen={};self.temp_last=0;self.started=time.monotonic()
        selected={n:cfg['cameras'][n] for n in self.names}
        stack.enter_context(access([c['serial'] for c in selected.values()],out,{c['serial']:c['usb_serial'] for c in selected.values()}))
        try:
            context=rs.context();devices={d.get_info(rs.camera_info.serial_number):d for d in context.query_devices()}
            for name,camera in selected.items():
                dev=devices[camera['serial']];sensor=dev.first_depth_sensor();self.sensors[name]=sensor
                options=['laser_power','receiver_gain','digital_gain','visual_preset','inter_cam_sync_mode'] if name=='l515' else ['enable_auto_exposure','exposure','gain','emitter_enabled','laser_power']
                self.before[name]={o:float(sensor.get_option(getattr(rs.option,o))) for o in options if sensor.supports(getattr(rs.option,o))}
                atomic_json(out/(name+'-depth-controls-before.json'),self.before[name])
                if name=='l515' and self.before[name].get('inter_cam_sync_mode',0)!=0:raise RuntimeError('L515 unexpectedly in hardware-sync mode')
                config=rs.config();config.enable_device(camera['serial']);config.disable_all_streams()
                w,h=(1024,768) if name=='l515' else (1280,720)
                config.enable_stream(rs.stream.depth,w,h,rs.format.z16,30)
                if name=='l515':
                    config.enable_stream(rs.stream.infrared,0,w,h,rs.format.y8,30)
                    config.enable_stream(rs.stream.confidence,w,h,rs.format.raw8,30)
                else:
                    config.enable_stream(rs.stream.infrared,1,w,h,rs.format.y8,30)
                    config.enable_stream(rs.stream.infrared,2,w,h,rs.format.y8,30)
                pipe=rs.pipeline();profile=pipe.start(config);self.pipes[name]=pipe;self.epochs[name]=uuid.uuid4().hex
                self.sensors[name]=profile.get_device().first_depth_sensor()
                intr=profile.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
                atomic_json(out/(name+'-depth-profile.json'),dict(size=[w,h],fps=30,depth_scale_m=self.sensors[name].get_depth_scale(),fx=intr.fx,fy=intr.fy,ppx=intr.ppx,ppy=intr.ppy,model=str(intr.model),coeffs=list(intr.coeffs)))
            self.l515_reference={k:float(self.sensors['l515'].get_option(getattr(rs.option,k))) for k in ['receiver_gain','digital_gain']}
            self.set_active([])
        except Exception:
            self.close();raise
    def set_active(self,active):
        for name,sensor in self.sensors.items():
            key='laser_power' if name=='l515' else 'emitter_enabled'
            value=self.before[name][key] if name in active else 0
            if name in active and value<=0:raise RuntimeError(name+' original emitter setting is off; no unregistered power increase')
            sensor.set_option(getattr(self.rs.option,key),value)
            if abs(sensor.get_option(getattr(self.rs.option,key))-value)>1e-5:raise RuntimeError(name+' emission readback mismatch')
        self.active=[n for n in self.names if n in active]
    def freeze(self,name):
        if name not in self.names[:2] or name in self.fixed:return
        s=self.sensors[name];rs=self.rs
        values={o:float(s.get_option(getattr(rs.option,o))) for o in ['exposure','gain']}
        s.set_option(rs.option.enable_auto_exposure,0)
        for o,v in values.items():s.set_option(getattr(rs.option,o),v)
        self.fixed[name]=values
        atomic_json(self.out/(name+'-fixed-depth-exposure.json'),values)
    def controls(self):
        result={}
        for n,s in self.sensors.items():
            keys=['laser_power','receiver_gain','digital_gain'] if n=='l515' else ['emitter_enabled','laser_power','enable_auto_exposure','exposure','gain']
            row={k:float(s.get_option(getattr(self.rs.option,k))) for k in keys if s.supports(getattr(self.rs.option,k))}
            row.update(active=n in self.active,epoch=self.epochs[n]);result[n]=row
            if n in self.fixed and (row['enable_auto_exposure'] or any(row[k]!=v for k,v in self.fixed[n].items())):raise RuntimeError(n+' fixed depth exposure/gain changed')
            if n=='l515' and any(row[k]!=v for k,v in self.l515_reference.items()):raise RuntimeError('L515 receiver/digital gain changed')
        return result
    def read(self):
        rs=self.rs;rows=[];now=time.monotonic()
        if now-self.temp_last>1:
            for n,s in self.sensors.items():
                temps=[]
                for option in s.get_supported_options():
                    if 'temperature' in str(option):
                        try:t=float(s.get_option(option))
                        except RuntimeError:continue
                        if np.isfinite(t) and t> -100:temps.append(t)
                if not temps:
                    if now-self.temperature_seen.get(n,self.started)>5:raise RuntimeError(n+' temperature unavailable5s')
                    continue
                if max(temps)>=80:raise RuntimeError(n+' temperature>=80C')
                self.temperature[n]=max(temps);self.temperature_seen[n]=now
            self.temp_last=now
        for name,pipe in self.pipes.items():
            frames=pipe.poll_for_frames()
            if not frames:continue
            if name not in self.temperature:continue
            depth=frames.get_depth_frame();ir=frames.first_or_default(rs.stream.infrared).as_video_frame()
            confidence=frames.first_or_default(rs.stream.confidence).as_video_frame() if name=='l515' else None
            right_ir=frames.get_infrared_frame(2) if name!='l515' else None
            if not depth or not ir or (name=='l515' and not confidence) or (name!='l515' and not right_ir):raise RuntimeError(name+' incomplete enabled frameset')
            arrays=[];stamps={}
            for key,image in [('depth',depth),('ir',ir),('confidence',confidence)]:
                if not image:arrays.append(None);continue
                if image.get_data_size()!=image.get_stride_in_bytes()*image.get_height():raise RuntimeError(name+' incomplete native '+key)
                arrays.append(np.asanyarray(image.get_data()).copy())
                stamps[key]=dict(frame_number=image.get_frame_number(),timestamp_ms=image.get_timestamp(),domain=str(image.get_frame_timestamp_domain()))
            if right_ir:
                if right_ir.get_data_size()!=right_ir.get_stride_in_bytes()*right_ir.get_height():raise RuntimeError(name+' incomplete right IR')
                stamps['right_ir']=dict(frame_number=right_ir.get_frame_number(),timestamp_ms=right_ir.get_timestamp(),domain=str(right_ir.get_frame_timestamp_domain()))
            meta=dict(frame_id=depth.get_frame_number(),timestamp=depth.get_timestamp(),epoch=self.epochs[name],
                temperature_c=self.temperature.get(name),active=name in self.active,streams=stamps,
                depth_scale_m=self.sensors[name].get_depth_scale())
            rows.append((name,*arrays,meta))
        return rows
    def close(self):
        errors=[]
        for name,sensor in self.sensors.items():
            try:
                values=self.before[name]
                keys=['laser_power','receiver_gain','digital_gain','visual_preset'] if name=='l515' else ['exposure','gain','laser_power','emitter_enabled','enable_auto_exposure']
                for key in keys:
                    if key in values:sensor.set_option(getattr(self.rs.option,key),values[key])
                after={k:float(sensor.get_option(getattr(self.rs.option,k))) for k in values}
                differences=[k for k,v in values.items() if after[k]!=v and not (values.get('enable_auto_exposure') and k in ['exposure','gain'])]
                atomic_json(self.out/(name+'-depth-controls-restored.json'),dict(restored=not differences,before=values,after=after,differences=differences))
                if differences:errors.append(name+': restore '+str(differences))
            except Exception as e:errors.append(name+': '+str(e))
        for name,pipe in self.pipes.items():
            try:pipe.stop()
            except Exception as e:errors.append(name+': stop '+str(e))
        if errors:raise RuntimeError('; '.join(errors))


class Node:
    def __init__(self,cfg,host,out,run_id,seconds):
        self.cfg=cfg;self.host=host;self.out=Path(out);self.run_id=run_id;self.deadline=time.monotonic()+seconds
        self.commands=queue.Queue(1);self.stop=threading.Event();self.lock=threading.Lock();self.status=dict(state='starting',host=host,run_id=run_id)
        self.phase=None;self.active=[];self.record=None;self.group=None;self.samples={};self.last={};self.streams={};self.seen={};self.logs={};self.files={};self.save_next={};self.last_request=time.monotonic();self.gaps={}
        parent=self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self,*args):pass
            def do_GET(self):
                if self.client_address[0] not in [cfg['bind'],cfg['hosts'][host]['address'],'127.0.0.1']:self.send_error(403);return
                parent.last_request=time.monotonic()
                body=json.dumps(parent.status,allow_nan=False).encode();self.send_response(200);self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
            def do_POST(self):
                if self.client_address[0]!=cfg['bind']:self.send_error(403);return
                try:
                    item=json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                    if item.get('run_id')!=run_id:raise ValueError('Wrong run identity')
                    item['event']=threading.Event();parent.commands.put(item,timeout=1);parent.last_request=time.monotonic()
                    if not item['event'].wait(35):raise RuntimeError('SDK owner did not acknowledge35s')
                    result=item['result'];body=json.dumps(result,allow_nan=False).encode()
                    self.send_response(200 if 'error' not in result else 500);self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
                except Exception as e:self.send_error(500,str(e))
        self.http=ThreadingHTTPServer((cfg['hosts'][host]['address'],PORT),Handler);self.http.daemon_threads=True
    def finish_record(self):
        for file in self.files.values():file.close()
        for file in self.logs.values():file.close()
        if self.record:
            elapsed=time.monotonic()-self.record['start']
            fresh={n:v-self.record['seen_begin'].get(n,0) for n,v in self.seen.items()}
            summary=dict(phase=self.phase,active=self.active,cameras=self.samples,controls=self.group.controls(),completed_monotonic_ns=time.monotonic_ns(),
                recording_seconds=elapsed,fresh_read_counts=fresh,fresh_read_hz={n:v/elapsed for n,v in fresh.items()},
                counter_gaps_since_phase=self.gaps,cpu_c_max=self.record.get('cpu_c_max'))
            atomic_json(self.out/'phases'/self.phase/'summary.json',summary)
            self.status.update(recording=False,completed_phase=self.phase,samples=self.samples)
        self.files={};self.logs={};self.record=None
    def command(self,item):
        try:
            action=item['action']
            if action=='phase':
                if self.record:raise RuntimeError('Previous recording unfinished')
                self.group.set_active(item['active']);self.active=item['active'];self.phase=item['phase'];self.last={};self.streams={};self.seen={};self.gaps={}
                self.phase_started=time.monotonic();self.status.update(phase=self.phase,active=self.active,controls=self.group.controls(),ready=False,completed_phase=None)
            elif action=='freeze':
                self.group.freeze(item['camera']);self.status['controls']=self.group.controls()
            elif action=='record':
                if self.record or item['phase']!=self.phase:raise RuntimeError('Recording phase mismatch')
                folder=self.out/'phases'/self.phase;folder.mkdir(parents=True,exist_ok=False)
                self.record=dict(start=time.monotonic(),end=time.monotonic()+item['seconds'],seen_begin=dict(self.seen));self.samples={};self.save_next={}
                atomic_json(folder/'controls.json',self.group.controls());self.status['recording']=True
            elif action=='stop':self.stop.set()
            else:raise ValueError('Unknown action')
            item['result']=dict(ok=True,phase=self.phase,controls=self.group.controls())
        except Exception as e:item['result']=dict(error=str(e));self.stop.set()
        finally:item['event'].set()
    def process(self,name,depth,ir,confidence,meta):
        now=time.monotonic();previous=self.last.get(name);stamp=meta['timestamp'];fid=meta['frame_id']
        if previous:
            if fid==previous[0]:return
            if fid<previous[0] or stamp<=previous[1]:raise RuntimeError(name+' counter/timestamp reversal within phase')
            if 'streams' in meta:self.gaps[name]=self.gaps.get(name,0)+max(0,fid-previous[0]-1)
        if 'streams' in meta:
            for key,value in meta['streams'].items():
                old=self.streams.get((name,key));n=value['frame_number'];t=value['timestamp_ms']
                if old:
                    if n<old[0] or (n!=old[0] and t<=old[1]):raise RuntimeError(name+' '+key+' timestamp reversal')
                    if n==old[0] and now-old[2]>5:raise RuntimeError(name+' '+key+' frozen5s')
                if not old or n!=old[0]:self.streams[(name,key)]=(n,t,now)
        self.last[name]=(fid,stamp,now);self.seen[name]=self.seen.get(name,0)+1
        if not self.record or name not in self.active or now<self.save_next.get(name,0):return
        if depth is None:raise RuntimeError(name+' active without depth')
        self.save_next[name]=now+.095
        row=self.samples.setdefault(name,dict(frames=0,shape=list(depth.shape),dtype=depth.dtype.str,scale_m=meta['depth_scale_m'],first_ns=time.monotonic_ns()))
        folder=self.out/'phases'/self.phase
        if name not in self.files:
            self.files[name]=(folder/(name+'-depth.bin')).open('xb');self.logs[name]=(folder/(name+'-frames.jsonl')).open('x')
            cv2.imwrite(str(folder/(name+'-ir.png')),ir)
            if confidence is not None:cv2.imwrite(str(folder/(name+'-confidence.png')),confidence)
        self.files[name].write(np.ascontiguousarray(depth,dtype='<u2').tobytes())
        meta.update(received_monotonic_ns=time.monotonic_ns(),sample_index=row['frames'],ir_p95=float(np.percentile(ir[::4,::4],95)),
            confidence_mean=float(np.mean(confidence)) if confidence is not None else None)
        self.logs[name].write(json.dumps(meta,allow_nan=False)+'\n');row['frames']+=1;row['last_ns']=meta['received_monotonic_ns']
    def run(self):
        provenance(self.out,dict(kind='depth emission combinations',host=self.host,run_id=self.run_id,seconds=self.deadline-time.monotonic(),configuration=self.cfg))
        stack=ExitStack();errors=[];self.phase_started=time.monotonic()
        threading.Thread(target=self.http.serve_forever,daemon=True).start()
        for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda *_:self.stop.set())
        try:
            enforce_cpu_temperature(self.cfg,self.host+' interference preflight')
            self.group=KinectGroup(self.cfg,self.out,stack) if self.host=='cs0' else RealSenseGroup(self.cfg,self.out,stack)
            self.status['state']='running';self.phase_started=time.monotonic();last_status=0
            while not self.stop.is_set():
                now=time.monotonic()
                if now>self.deadline:raise RuntimeError('Node runtime bound')
                if now-self.last_request>60:raise RuntimeError('Controller missing60s')
                try:self.command(self.commands.get_nowait())
                except queue.Empty:pass
                for row in self.group.read():self.process(*row)
                names=CAMERAS[:2] if self.host=='cs0' else CAMERAS[2:]
                required=[n for n in names if n in self.active]
                if now-self.phase_started>5 and any(now-self.last.get(n,(0,0,self.phase_started))[2]>5 for n in required):raise RuntimeError('No fresh active depth stream5s')
                if self.record and now>=self.record['end']:self.finish_record()
                if now-last_status>=.5:
                    t=cpu_temperature(required=False)
                    enforce_cpu_temperature(self.cfg,self.host+' interference runtime',temperature=t)
                    if shutil.disk_usage(self.out).free<20*1024**3:raise RuntimeError('Disk floor20GB')
                    if self.record and t is not None:self.record['cpu_c_max']=max(t,self.record.get('cpu_c_max',t))
                    self.status.update(cpu_c=t,seen=self.seen,ready=set(required)<=set(self.last),fresh_age_s={n:now-v[2] for n,v in self.last.items()})
                    atomic_json(self.out/'status.json',self.status);last_status=now
                self.stop.wait(.002)
        except Exception:errors.append(traceback.format_exc());self.status['state']='failed'
        finally:
            try:self.finish_record()
            except Exception:errors.append(traceback.format_exc())
            if self.group:
                try:self.group.close()
                except Exception:errors.append(traceback.format_exc())
            try:stack.close()
            except Exception:errors.append(traceback.format_exc())
            self.http.shutdown();self.http.server_close()
            atomic_json(self.out/'completion.json',dict(state='failed' if errors else 'complete',errors=errors,automatic_retry=False))
        if errors:raise RuntimeError('\n'.join(errors))


def schedule(pilot=False,names=None):
    names=names or CAMERAS
    if pilot:return [dict(active=list(s),kind='pilot') for s in [[],*[[n] for n in names],names,[]]]
    rng=random.Random(20261029);pairs=list(itertools.combinations(names,2));rng.shuffle(pairs)
    first=[dict(active=[n],kind='solo-before') for n in names]
    middle=[dict(active=list(pair),kind='pair-forward') for pair in pairs]+[dict(active=names,kind='all-forward')]
    middle +=[dict(active=list(pair),kind='pair-reverse') for pair in reversed(pairs)]+[dict(active=names,kind='all-reverse')]
    return first+middle+[dict(active=[n],kind='solo-after') for n in reversed(names)]


def run(cfg,out,pilot=False):
    from .session import command
    from concurrent.futures import ThreadPoolExecutor
    out=Path(out).resolve();provenance(out,dict(pilot=pilot,stationary_scene_user_confirmed=True,seed=20261029));atomic_json(out/'config.json',cfg)
    hosts=cfg.get('_interference_hosts',['cs0','cs1']);selected=[n for n in CAMERAS if cfg['cameras'][n]['host'] in hosts]
    phases=schedule(pilot,selected);atomic_json(out/'schedule.json',phases);run_id='interference-'+uuid.uuid4().hex[:10];units={};holders=[];errors=[];interrupted=False
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
    opener=build_opener(ProxyHandler({}))
    def rpc(host,payload=None):
        address=cfg['hosts'][host]['address'];url=f'http://{address}:{PORT}/'
        req=url if payload is None else Request(url,data=json.dumps(payload|dict(run_id=run_id)).encode(),headers={'Content-Type':'application/json'},method='POST')
        with opener.open(req,timeout=40 if payload else 5) as response:result=json.load(response)
        if result.get('run_id',run_id)!=run_id:raise RuntimeError('Wrong node run identity')
        if result.get('state')=='failed' or result.get('error'):raise RuntimeError(str(result))
        return result
    def both(payload):
        with ThreadPoolExecutor(2) as pool:return dict(zip(units,pool.map(lambda h:rpc(h,payload),units)))
    def wait(seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            enforce_cpu_temperature(cfg,'RPM interference controller')
            if shutil.disk_usage(out).free<20*1024**3:raise RuntimeError('RPM disk floor20GB')
            for h in units:rpc(h)
            time.sleep(min(.5,max(0,deadline-time.monotonic())))
    try:
        for host in hosts:
            c=cfg['hosts'][host];root=Path(c['root']);remote=root/'data/fleet-interference'/run_id
            pre=json.loads(command(host,[str(root/c['python']),str(root/'scripts/fleet-node'),'preflight','--host',host],timeout=20).stdout)
            enforce_cpu_temperature(cfg,host+' interference preflight',temperature=pre.get('cpu_c'))
            if pre['free_bytes']<20*1024**3:raise RuntimeError(host+' preflight storage floor20GB')
            command(host,['mkdir','-p',str(remote.parent)])
            local=out/(host+'-config.json');atomic_json(local,cfg);remote_cfg=remote.parent/(run_id+'-config.json')
            subprocess.run(['scp',str(local),host+':'+str(remote_cfg)],check=True,capture_output=True)
            unit=run_id+'-'+host;seconds=240 if pilot else 1200
            launch=['systemd-run','--user','--collect','--unit',unit,'--working-directory',str(root),
                '--property=RuntimeMaxSec='+str(seconds+90),'--property=TimeoutStopSec=45',
                '--property=StandardOutput=append:'+str(remote.parent/(unit+'.stdout')),'--property=StandardError=append:'+str(remote.parent/(unit+'.stderr')),
                str(root/'scripts/fleet-interference-node'),host,'--out',str(remote),'--config',str(remote_cfg),'--run-id',run_id,'--seconds',str(seconds)]
            command(host,launch,timeout=20);units[host]=dict(unit=unit,path=str(remote),launch=launch,preflight=pre)
            atomic_json(out/'owners.json',units)
            holders.append(subprocess.Popen(['ssh',host,'while systemctl --user is-active --quiet '+unit+'.service; do sleep 5; done'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL))
        start=time.monotonic()
        while True:
            try:
                status={h:rpc(h) for h in units}
                if all(s.get('ready') for s in status.values()):break
            except OSError:pass # User-unit Python/SDK startup precedes HTTP readiness.
            if time.monotonic()-start>45:raise RuntimeError('Node readiness45s')
            time.sleep(.5)
        frozen=set();log=(out/'phases.jsonl').open('w')
        for index,phase in enumerate(phases):
            phase_id=f'{index:02d}-'+('-'.join(phase['active']) or 'all-off')
            print(json.dumps(dict(index=index,total=len(phases),phase=phase_id,kind=phase['kind'])),flush=True)
            ack=both(dict(action='phase',phase=phase_id,active=phase['active']));wait(3)
            for camera in phase['active']:
                if camera.startswith('d415') and camera not in frozen:
                    rpc('cs1',dict(action='freeze',camera=camera));frozen.add(camera);wait(1)
            record=both(dict(action='record',phase=phase_id,seconds=4 if pilot else 6));wait(5 if pilot else 7)
            status={h:rpc(h) for h in units}
            if not all(s.get('completed_phase')==phase_id for s in status.values()):raise RuntimeError('Phase did not finish on both nodes')
            log.write(json.dumps(dict(index=index,phase=phase_id,kind=phase['kind'],active=phase['active'],ack=ack,record=record,status=status))+'\n');log.flush()
        log.close()
    except KeyboardInterrupt:errors.append('Interrupted')
    except Exception:errors.append(traceback.format_exc())
    finally:
        for host,u in units.items():
            try:command(host,['systemctl','--user','stop',u['unit']+'.service'],timeout=60)
            except subprocess.CalledProcessError as e:
                if e.returncode not in (4,5):errors.append(str(e))
            except Exception as e:errors.append(str(e))
        for holder in holders:
            try:holder.wait(timeout=8)
            except subprocess.TimeoutExpired:holder.terminate();holder.wait(timeout=3)
        for host,u in units.items():
            try:
                destination=out/'hosts'/host;destination.parent.mkdir(exist_ok=True)
                subprocess.run(['scp','-r',host+':'+u['path'],str(destination)],capture_output=True,check=True,timeout=300)
                for ending in ['stdout','stderr']:
                    subprocess.run(['scp',host+':'+str(Path(u['path']).parent/(u['unit']+'.'+ending)),str(out/(host+'.'+ending))],check=True,capture_output=True,timeout=30)
                complete=json.loads((destination/'completion.json').read_text())
                if complete['state']!='complete':errors.append(host+': '+str(complete['errors']))
            except Exception:errors.append(traceback.format_exc())
        atomic_json(out/'completion.json',dict(state='failed' if errors else 'complete',errors=errors,pilot=pilot,owners=units))
    if errors:raise RuntimeError('\n'.join(errors))
    return out
