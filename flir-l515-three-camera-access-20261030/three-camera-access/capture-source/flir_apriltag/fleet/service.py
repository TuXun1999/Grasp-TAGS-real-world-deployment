"""Private fleet receiver, independent per-camera workers, read-only HTTP/SSE API."""
from collections import deque
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import json
from pathlib import Path
import socket
import threading
import time
import uuid
import numpy as np
from .common import ROOT,atomic_json,send_packet,recv_packet,frame_key,Budget,capture_profile,validate_observation
from .clock import ClockResponder
from .detection import Detector
from .fusion import Fusion
from .individual import camera_poses,normalize_targets
from .targets import load_registry,metric_signature

HTML='''<!doctype html><meta charset="utf-8"><title>Camera fleet tracking</title>
<style>body{background:#101820;color:#e4edf6;font:15px system-ui;margin:24px}h1{margin-bottom:6px}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:15px}.card{background:#1b2937;border-radius:10px;padding:15px}img{width:100%}pre{white-space:pre-wrap;font-size:12px}small{color:#adc0d0}a{color:#8ecbff}</style>
<h1>Camera fleet · RPM</h1><p id="state">Connecting</p><p><a href="/tracks">Tracks JSON</a> · <a href="/calibration">Calibration</a> · <a href="/events">Live subscription</a></p><pre id="tracks"></pre><div class="grid" id="cams"></div>
<script>let sequences={};async function tick(){try{let s=await(await fetch('/status')).json();document.querySelector('#state').textContent=s.phase+' · '+s.state+' · '+s.reference;document.querySelector('#tracks').textContent=JSON.stringify(s.tracks,null,2);for(let [k,c] of Object.entries(s.cameras)){let e=document.getElementById(k);if(!e){e=document.createElement('div');e.id=k;e.className='card';e.innerHTML='<h2></h2><img><pre></pre>';e.querySelector('h2').textContent=k;document.querySelector('#cams').append(e)}e.querySelector('pre').textContent=JSON.stringify(c,null,2);if(c.preview_sequence!==sequences[k]){e.querySelector('img').src='/preview/'+k+'?n='+c.preview_sequence;sequences[k]=c.preview_sequence}}}catch(e){document.querySelector('#state').textContent='Unavailable: '+e}setTimeout(tick,250)}tick()</script>'''


class Service:
    def __init__(self,cfg,out,bundle=None,allow_provisional=False,bind=None,port=None,frame_port=None,clock_port=None):
        self.cfg=cfg;self.out=Path(out);self.out.mkdir(parents=True,exist_ok=True)
        self.stop=threading.Event();self.lock=threading.RLock();self.phase='tracking';self.phase_ns=time.monotonic_ns()
        self.transitions=[];self.cameras={};self.previews={};self.errors=[];self.records=[];self.calibration=bundle or {}
        self.fusion=Fusion(bundle,cfg['tags'],allow_provisional);self.track_snapshot=self.fusion.output();self.connections=[]
        self.intrinsic_epoch=None
        self.target_registry_version=None;self.target_registry_error=None
        self.compare_timestamps={}
        self.compare={};self.primary_times={};self.measurements=0;self.active_id=self.calibration.get('id');self.times=deque(maxlen=2000);self.started=time.monotonic_ns()
        self.budget=Budget(cfg['hosts']['rpm']['budget_mbps'])
        parent=self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self,*_):pass
            def do_GET(self):
                if self.client_address[0] not in cfg['allowed_peers']:self.send_error(403);return
                key=self.path.split('?')[0];body=None;typ='application/json'
                if key=='/':
                    asset=ROOT/'web/fleet-tracking.html'
                    body=asset.read_bytes() if asset.exists() else HTML.encode();typ='text/html; charset=utf-8'
                elif key=='/status':body=json.dumps(parent.status(),allow_nan=False).encode()
                elif key=='/tracks':body=json.dumps(parent.track_snapshot,allow_nan=False).encode()
                elif key=='/calibration':body=json.dumps(parent.calibration,allow_nan=False).encode()
                elif key=='/room-context':
                    context=cfg.get('room_context')
                    path=ROOT/context if context else None
                    if path is not None and path.is_file():body=path.read_bytes()
                elif key=='/targets':
                    with parent.lock:body=json.dumps(dict(schema=1,version=parent.target_registry_version,tags=parent.cfg['tags']),allow_nan=False).encode()
                elif key=='/session':body=json.dumps(dict(phase=parent.phase,phase_ns=parent.phase_ns,transitions=parent.transitions,stop=parent.stop.is_set())).encode()
                elif key.startswith('/preview/'):
                    with parent.lock:body=parent.previews.get(key.split('/')[-1]);typ='image/jpeg'
                elif key=='/events':
                    self.send_response(200);self.send_header('Content-Type','text/event-stream');self.send_header('Cache-Control','no-store');self.end_headers()
                    try:
                        while not parent.stop.wait(1/60):
                            self.wfile.write(b'data: '+json.dumps(parent.track_snapshot,allow_nan=False).encode()+b'\n\n');self.wfile.flush()
                    except (BrokenPipeError,ConnectionResetError):pass
                    return
                if body is None:self.send_error(404);return
                self.send_response(200);self.send_header('Content-Type',typ);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)
        address=bind or cfg['bind']
        self.http=ThreadingHTTPServer((address,cfg['port'] if port is None else port),Handler);self.http.daemon_threads=True
        self.listener=socket.socket();self.listener.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        self.listener.bind((address,cfg['frame_port'] if frame_port is None else frame_port));self.listener.listen(20);self.listener.settimeout(.5)
        self.clock=ClockResponder(address,cfg['clock_port'] if clock_port is None else clock_port,self.stop,set(cfg['allowed_peers']))
        self.threads=[];self.log=(self.out/'observations.jsonl').open('a');self.loglock=threading.Lock()
    def start(self):
        for fn in [self.http.serve_forever,self.accept,self.publish,self.clock.run]:
            thread=threading.Thread(target=fn,daemon=True);thread.start();self.threads.append(thread)
    def transition(self,phase):
        with self.lock:
            self.phase=phase;self.phase_ns=time.monotonic_ns();self.transitions.append(dict(phase=phase,t_ns=self.phase_ns))
            atomic_json(self.out/'phases.json',self.transitions)
    def observation(self,obs,preview=b'',return_normalized=False):
        begin=time.monotonic_ns();validate_observation(obs);f=dict(obs['frame']);camera=f['camera']
        obs=dict(obs,frame=f)
        timing=self.calibration.get('timing',{}).get(camera,{})
        profile_matches=timing.get('profile')==capture_profile(f)
        exposure_range=timing.get('exposure_us_range',[-1,-1])
        exposure_matches=exposure_range[0]-1<=f['exposure_us']<=exposure_range[1]+1
        if timing.get('validated') and profile_matches and exposure_matches and not f.get('timing_applied'):
            f['capture_ns']+=int(timing['offset_s']*1e9)
            # Residual timing is empirically validated for this capture profile.
            f['time_sigma_ns']=max(timing['sigma_s']*1e9,float(f.get('host_clock_bound_ns',1e9)),float(f.get('rolling_shutter_bound_ns',1e9)))
            f['timing_applied']=True
        if camera not in self.cfg['cameras']:raise ValueError('Unregistered camera')
        # Runtime acquisition calibration is allowed only for this exact registered profile.
        with self.lock:
            obs=normalize_targets(obs,self.calibration,self.cfg['tags'],self.target_registry_version)
            now=time.monotonic_ns();c=self.cameras.setdefault(camera,dict(results=0,preview_sequence=0))
            c.update(display_rotation_deg=self.cfg['cameras'][camera].get('display_rotation_deg',0),last_result_ns=now,frame_id=f['frame_id'],epoch=f['epoch'],ids=[t['tag_id'] for t in obs['tags']],branch=obs['branch'],
                charuco_corners=len(obs['board']['ids']) if obs.get('board') else 0,sharpness=obs.get('sharpness'),recording=obs.get('recording'),
                capture_fresh_hz=f.get('capture_fresh_hz'),source_frames=f.get('source_frames'),source_superseded=f.get('source_superseded'),
                time_sigma_ms=f['time_sigma_ns']/1e6,calibration_id=f['calibration_id'],result_age_ms=(now-f['capture_ns'])/1e6,
                decode_ms=obs['decode_ms'],detect_ms=obs['detect_ms'],temperature_c=f.get('temperature_c'),
                exposure_us=f.get('exposure_us'),photometry=f.get('photometry'),hardware_controls=f.get('native',{}).get('hardware_controls'))
            c['results']+=1
            key=frame_key(f);self.compare_timestamps.setdefault(key,now);pair=self.compare.setdefault(key,{})
            primary=self.cfg['cameras'][camera]['primary']
            if obs['branch']==primary:
                c['tag_ids']=[t['tag_id'] for t in obs['tags']];c['primary_last_result_ns']=now
                samples=self.primary_times.setdefault(camera,deque(maxlen=90));samples.append(now)
                c['detection_hz']=(len(samples)-1)*1e9/(samples[-1]-samples[0]) if len(samples)>1 else 0
                c['camera_poses']=camera_poses(obs,self.calibration,self.cfg['tags']) if self.phase=='tracking' else []
            c['ids']=c.get('tag_ids',c['ids'])
            if preview:
                self.previews[camera]=bytes(preview);c['preview_sequence']+=1
                primary_obs=obs if obs['branch']==primary else pair.get(primary,{})
                c.update(preview_frame_key=list(key),preview_tags=primary_obs.get('tags',[]),preview_roi=f['roi'])
            if obs['branch']==primary and c.get('preview_frame_key')==list(key):c['preview_tags']=obs['tags']
            pair[obs['branch']]=obs
            if obs['branch']=='preview':pair.pop('preview',None)
            if len(pair)==2:
                a,b=pair.get('local'),pair.get('offload')
                if a and b:
                    aa={t['tag_id']:np.array(t['corners_px']) for t in a['tags']};bb={t['tag_id']:np.array(t['corners_px']) for t in b['tags']}
                    c['comparison']=dict(same_frame=True,ids_match=set(aa)==set(bb),max_corner_difference_px=max((float(np.max(np.linalg.norm(aa[k]-bb[k],axis=1))) for k in aa.keys()&bb.keys()),default=None),
                        local_detect_ms=a['detect_ms'],offload_detect_ms=b['detect_ms'])
            self.compare={k:v for k,v in self.compare.items() if v and now-self.compare_timestamps[k]<2e9}
            self.compare_timestamps={k:v for k,v in self.compare_timestamps.items() if k in self.compare}
            result=self.fusion.ingest(obs,primary)
            if obs['branch']==primary:c['fusion_decision']=result
            self.measurements+=sum(r.get('used',False) for r in result.get('results',[]))
            row=dict(observation=obs,decision=result,received_ns=now,phase=self.phase)
        with self.loglock:self.log.write(json.dumps(row,allow_nan=False)+'\n');self.log.flush()
        self.times.append((time.monotonic_ns()-begin)/1e6)
        return (result,obs) if return_normalized else result
    def accept(self):
        while not self.stop.is_set():
            try:sock,peer=self.listener.accept()
            except socket.timeout:continue
            except OSError:break
            if peer[0] not in self.cfg['allowed_peers']:sock.close();continue
            self.connections.append(sock);thread=threading.Thread(target=self.connection,args=(sock,),daemon=True);thread.start();self.threads.append(thread)
    def connection(self,sock):
        try:
            sock.settimeout(5);sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
            hello,_=recv_packet(sock);name=hello['camera'];camera=self.cfg['cameras'][name]
            if hello.get('schema')!=1 or hello.get('kind')!='hello':raise ValueError('Invalid handshake')
            expected=self.cfg['hosts'][camera['host']]['address'];peer=sock.getpeername()[0]
            if peer not in [expected,'127.0.0.1',self.cfg['bind']]:raise ValueError('Camera source mismatch')
            detector=Detector(board=ROOT/self.cfg['board'] if self.phase!='tracking' else None) if hello['channel']=='frames' else None
            send_packet(sock,dict(kind='ready',schema=1));previous=None;buffers=[bytearray()]
            while not self.stop.is_set():
                meta,payload=recv_packet(sock,buffers)
                if meta['kind']=='end':break
                if detector:
                    if meta['camera']!=name or meta.get('serial',camera['serial'])!=camera['serial']:raise ValueError('Camera identity changed')
                    key=frame_key(meta)
                    if previous and key[1]==previous[1] and key[2]<=previous[2]:raise ValueError('Duplicate/reversed wire frame')
                    previous=key
                    obs=detector.process(meta,payload,'offload',camera['intrinsics'],self.cfg['tags'])
                    decision,obs=self.observation(obs,return_normalized=True)
                    send_packet(sock,dict(kind='result',schema=1,frame_key=list(key),decision=decision,observation=obs))
                elif meta['kind']=='observation':
                    if meta['frame']['camera']!=name or meta['frame'].get('serial',camera['serial'])!=camera['serial']:raise ValueError('Observation identity mismatch')
                    self.observation(meta,payload);send_packet(sock,dict(kind='ack',schema=1))
                else:raise ValueError('Unexpected channel message')
        except EOFError:pass
        except Exception as exc:
            with self.lock:self.errors.append(str(exc));self.errors=self.errors[-100:]
        finally:sock.close()
    def reload_targets(self):
        path=self.cfg.get('target_registry')
        if not path:return False
        try:
            tags,version=load_registry(ROOT/path)
            with self.lock:
                self.target_registry_error=None
                if version==self.target_registry_version:return False
                changed={k for k in set(self.cfg['tags'])|set(tags) if metric_signature(self.cfg['tags'].get(k))!=metric_signature(tags.get(k))}
                snapshot=self.out/'target-registries'/(version+'.json')
                if not snapshot.exists():atomic_json(snapshot,dict(version=version,tags=tags))
                with (self.out/'target-registry-events.jsonl').open('a') as log:
                    log.write(json.dumps(dict(version=version,changed_targets=sorted(changed),applied_ns=time.monotonic_ns()))+'\n')
                self.fusion.update_registry(tags)
                self.cfg['tags']=tags;self.target_registry_version=version
                for camera in self.cameras.values():
                    camera['camera_poses']=[p for p in camera.get('camera_poses',[]) if str(p['tag_id']) not in changed]
                self.track_snapshot=self.fusion.output()
            return True
        except (OSError,ValueError,TypeError) as exc:
            with self.lock:
                message='Target registry reload rejected: '+str(exc)
                self.target_registry_error=message
            return False
    def publish(self):
        next_reload=0
        while not self.stop.is_set():
            start=time.monotonic()
            if start>=next_reload:
                self.reload_targets()
                path=ROOT/self.cfg['active_calibration']
                if path.exists():
                    try:
                        candidate=json.loads(path.read_text())
                        intrinsic_file=ROOT/'config/fleet-intrinsics-active.json'
                        overrides=json.loads(intrinsic_file.read_text()).get('cameras',{}) if intrinsic_file.exists() else {}
                        compatible=all(c['intrinsics_id']==overrides.get(n,c)['intrinsics_id'] for n,c in candidate.get('cameras',{}).items())
                        if candidate.get('accepted') and compatible and candidate.get('id')!=self.active_id:
                            with self.lock:
                                self.calibration=candidate;self.active_id=candidate['id'];self.fusion=Fusion(candidate,self.cfg['tags'])
                                for name,c in candidate['cameras'].items():
                                    if name in self.cfg['cameras']:
                                        self.cfg['cameras'][name]['intrinsics']=c['intrinsics'];self.cfg['cameras'][name]['intrinsics_id']=c['intrinsics_id']
                    except (ValueError,KeyError) as exc:self.errors.append('Calibration reload rejected: '+str(exc))
                overrides=ROOT/'config/fleet-intrinsics-active.json'
                if overrides.exists() and not self.cfg.get('calibration_locked'):
                    try:
                        changed=json.loads(overrides.read_text())
                        if changed['id']!=self.intrinsic_epoch:
                            self.intrinsic_epoch=changed['id']
                            mismatched=any(c.get('intrinsics_id')!=self.calibration.get('cameras',{}).get(n,{}).get('intrinsics_id') for n,c in changed['cameras'].items())
                            if mismatched:
                                with self.lock:
                                    self.calibration=dict(id=changed['id'],reference=self.calibration.get('reference','unanchored'),accepted=False,cameras={},intrinsic_updates=changed['cameras'],intrinsics_accepted=True,status='INTRINSICS_CHANGED_EXTRINSICS_REQUIRE_VALIDATION')
                                    self.active_id=changed['id'];self.fusion=Fusion({},self.cfg['tags'])
                                    for n,c in changed['cameras'].items():
                                        if n in self.cfg['cameras']:self.cfg['cameras'][n].update(intrinsics=c['intrinsics'],intrinsics_id=c['intrinsics_id'])
                    except (ValueError,KeyError) as exc:self.errors.append('Intrinsic reload rejected: '+str(exc))
                next_reload=start+1
            with self.lock:self.track_snapshot=self.fusion.output()
            self.stop.wait(max(0,1/60-(time.monotonic()-start)))
    def status(self):
        with self.lock:
            now=time.monotonic_ns();cams={k:dict(v,age_s=(now-v['last_result_ns'])/1e9,state='recorded' if v.get('recorded_review') else 'quarantined' if v.get('quarantined_reason') else 'stale' if now-v['last_result_ns']>5e9 else 'receiving') for k,v in self.cameras.items()}
            poses={n:[dict(p,observation_age_s=max(0,(now-c.get('primary_last_result_ns',0))/1e9),status='stale' if now-c.get('primary_last_result_ns',0)>250_000_000 else 'measured') for p in c.get('camera_poses',[])] for n,c in cams.items()}
            return dict(schema=1,state='stopped' if self.stop.is_set() else 'running',phase=self.phase,reference=self.calibration.get('reference','uncalibrated'),
                camera_poses=poses,camera_pose_mode='independent observations; capture timing provisional',
                target_registry=dict(version=self.target_registry_version,error=self.target_registry_error,tags=self.cfg['tags']),
                cameras=cams,tracks=self.track_snapshot,accepted_measurements=self.measurements,errors=self.errors[-10:],
                central_ms_p95=float(np.percentile(self.times,95)) if self.times else None,publish_hz=60)
    def close(self):
        self.stop.set()
        for sock in self.connections:
            try:sock.shutdown(socket.SHUT_RDWR)
            except OSError:pass
        self.listener.close();self.http.shutdown();self.http.server_close()
        for t in self.threads:t.join(2)
        self.log.close();atomic_json(self.out/'status-final.json',self.status())
