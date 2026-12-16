#!/usr/bin/env python3
"""Independent local SDK owners on CS0/CS1 (or one equipped Linux computer)."""
import argparse,copy,json,math,signal,socket,sys,threading,time,traceback
from collections import deque
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import cv2
import numpy as np
from detector import Detector
from geometry import Camera
from adapters import Flir,RealSense,write_json
ROOT=Path(__file__).resolve().parent

class App:
    def __init__(self,cfg,bundle,out,profile,selected):
        self.cfg=cfg;self.bundle=bundle;self.out=out;self.profile=profile;self.sizes=cfg['profiles'][profile];self.selected=selected
        self.stop=threading.Event();self.lock=threading.RLock();self.condition=threading.Condition(self.lock)
        self.pending={};self.states={n:dict(state='starting',frames=0,detections=0,source_superseded=0) for n in selected}
        self.previews={};self.preview_meta={};self.results={};self.errors=[];self.threads=[];self.capture_threads=[];self.started=time.monotonic_ns();self.completed=False;self.session=__import__('uuid').uuid4().hex;self.kinect_group=None
        self.log=(out/'observations.jsonl').open('x');self.log_lock=threading.Lock()
    def fail(self,name,error):
        entry=dict(camera=name,error=str(error))
        with self.lock:
            self.errors.append(entry)
            if name in self.states:self.states[name]['state']='failed'
        print(json.dumps(dict(state='source_error',**entry)),file=sys.stderr,flush=True)
        self.stop.set()
    def acquire(self,name):
        cfg=self.cfg['cameras'][name];size=self.bundle['cameras'][name]['intrinsics']['image_size'];adapter=Flir(name,cfg,self.cfg['interface'],size,self.out) if cfg['kind']=='flir' else RealSense(name,cfg,self.out)
        times=deque(maxlen=120);last=time.monotonic()
        try:
            adapter.open()
            while not self.stop.is_set():
                item=adapter.read()
                if item is None:
                    if time.monotonic()-last>5:raise RuntimeError('No fresh valid camera frame for5s')
                    continue
                last=time.monotonic();gray,color,meta=item;meta.setdefault('epoch',self.session);times.append(meta['received_ns'])
                with self.condition:
                    s=self.states[name];s['frames']+=1;s['display_rotation_deg']=cfg.get('display_rotation_deg',0)
                    s.update(state='receiving',frame_id=meta['frame_id'],last_received_ns=meta['received_ns'],temperature_c=meta['temperature_c'],native_size=meta['native_size'],native_format=meta['native_format'])
                    s.update({k:meta[k] for k in ['temperature_status','temperature_required','temperature_errors'] if k in meta})
                    s['capture_hz']=(len(times)-1)*1e9/(times[-1]-times[0]) if len(times)>1 else 0
                    if name in self.pending:s['source_superseded']+=1
                    self.pending[name]=(gray,color,meta);self.condition.notify_all()
        except Exception as exc:
            (self.out/(name+'-failure.txt')).write_text(traceback.format_exc());self.fail(name,exc)
        finally:
            try:adapter.close()
            except Exception as exc:self.fail(name,'Cleanup: '+str(exc))
            with self.lock:
                if self.states[name]['state']!='failed':self.states[name]['state']='stopped'
    def detect(self,name):
        detector=Detector(self.bundle,self.sizes);times=deque(maxlen=120);next_preview=0
        try:
            while not self.stop.is_set():
                with self.condition:
                    self.condition.wait_for(lambda:name in self.pending or self.stop.is_set(),timeout=.2)
                    if self.stop.is_set():break
                    item=self.pending.pop(name,None)
                if item is None:continue
                gray,color,meta=item;result=detector.process(name,gray);now=time.monotonic_ns();times.append(now)
                result.update(camera=name,frame=meta,reference=self.bundle['reference'],calibration_id=self.bundle['id'],profile=self.profile,
                    tags=result['tags'],provisional=True,timing_validated=False,absolute_accuracy_verified=False,result_ns=now,
                    receipt_to_detection_ms=(now-meta['received_ns'])/1e6)
                preview=None
                if time.monotonic()>=next_preview:
                    h,w=color.shape[:2];scale=min(1,1280/w);shown=cv2.resize(color,(round(w*scale),round(h*scale))) if scale<1 else color
                    for tag in result['tags']:
                        xy=np.round(np.array(tag['corners_px'])*scale).astype(np.int32)
                        cv2.polylines(shown,[xy],True,(0,230,100) if tag['pose_valid'] else (0,190,255),2)
                        cv2.putText(shown,f"tag {tag['tag_id']} / {tag['status']}",tuple(xy[0]),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,230,100),2)
                    ok,jpg=cv2.imencode('.jpg',shown,[cv2.IMWRITE_JPEG_QUALITY,80])
                    if not ok:raise RuntimeError('JPEG encoding failed')
                    preview=jpg.tobytes();next_preview=time.monotonic()+.5
                with self.lock:
                    self.results[name]=result;state=self.states[name];state['detections']+=1
                    state.update(ids=[t['tag_id'] for t in result['tags']],detect_ms=result['detect_ms'],last_result_ns=now,receipt_to_detection_ms=result['receipt_to_detection_ms'],
                        detection_hz=(len(times)-1)*1e9/(times[-1]-times[0]) if len(times)>1 else 0)
                    if preview is not None:self.previews[name]=preview;self.preview_meta[name]=dict(frame_id=meta['frame_id'],received_ns=meta['received_ns']);state['preview_sequence']=state.get('preview_sequence',0)+1
                with self.log_lock:self.log.write(json.dumps(result,allow_nan=False)+'\n');self.log.flush()
        except Exception as exc:
            (self.out/(name+'-detector-failure.txt')).write_text(traceback.format_exc());self.fail(name,exc)
    def snapshot(self):
        with self.lock:
            now=time.monotonic_ns();states=copy.deepcopy(self.states);results=copy.deepcopy(self.results)
            for n,s in states.items():s['frame_age_s']=max(0,(now-s['last_received_ns'])/1e9) if s.get('last_received_ns') else None
            for n,r in results.items():
                r['age_s']=max(0,(now-r['frame']['received_ns'])/1e9);r['fresh']=not self.stop.is_set() and r['age_s']<=.25
            return dict(schema=1,rpm_required=False,session=self.session,state='stopped' if self.stop.is_set() else 'running',reference=self.bundle['reference'],
                profile=self.profile,tag_sizes_m=self.sizes,cameras=states,observations=results,errors=self.errors,
                calibration_id=self.bundle['id'],calibration_sha256=__import__('hashlib').sha256(json.dumps(self.bundle,sort_keys=True).encode()).hexdigest(),provisional=True,timing_validated=False,absolute_accuracy_verified=False,published_ns=now)
    def kinect_result(self,packet):
        name=packet['camera'];result=packet['result'];meta=result['frame']
        with self.lock:
            self.results[name]=result;s=self.states[name]
            s.update(state='receiving',frames=packet['frames'],detections=packet['frames'],frame_id=meta['frame_id'],last_received_ns=meta['received_ns'],last_result_ns=result['result_ns'],temperature_c=meta['temperature_c'],native_size=meta['native_size'],native_format=meta['native_format'],ids=[t['tag_id'] for t in result['tags']],capture_hz=packet['capture_hz'],detection_hz=packet['detection_hz'],detect_ms=result['detect_ms'],display_rotation_deg=self.cfg['cameras'][name].get('display_rotation_deg',0),preview_sequence=packet['preview_sequence'])
            if packet['preview'] is not None:self.previews[name]=packet['preview']
        with self.log_lock:self.log.write(json.dumps(result,allow_nan=False)+'\n');self.log.flush()
    def start(self):
        ks={n:self.cfg['cameras'][n] for n in self.selected if self.cfg['cameras'][n]['kind']=='kinect'}
        if ks:
            from kinect_pair import KinectGroup
            self.kinect_group=KinectGroup(ks,self.bundle,self.sizes,self.out,self.kinect_result,self.fail);self.kinect_group.start()
        for name in self.selected:
            if name in ks:continue
            for fn in [self.acquire,self.detect]:
                t=threading.Thread(target=fn,args=(name,),daemon=True);self.threads.append(t)
                if fn==self.acquire:self.capture_threads.append(t)
                t.start()
    def close(self):
        self.stop.set()
        with self.condition:self.condition.notify_all()
        if self.kinect_group:
            try:self.kinect_group.close()
            except Exception as exc:self.errors.append(dict(camera='kinect-group',error=str(exc)))
        for t in self.threads:t.join(8)
        if any(t.is_alive() for t in self.threads):self.errors.append(dict(error='Worker did not quiesce; manual inspection required'))
        with self.lock:
            for state in self.states.values():
                if state['state']!='failed':state['state']='stopped'
                state['capture_hz']=0;state['detection_hz']=0
        write_json(self.out/'completion.json',self.snapshot())
        if not any(t.is_alive() for t in self.threads):self.log.close()


def configuration(path):
    cfg=json.loads(Path(path).read_text());bundle=json.loads((Path(path).parent/cfg['calibration']).read_text())
    if set(cfg['cameras'])!=set(bundle['cameras']):raise ValueError('Camera inventory and bundled calibration differ')
    return cfg,bundle


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--host',choices=['cs0','cs1','all'],required=True)
    p.add_argument('--config',type=Path,default=ROOT/'config.json');p.add_argument('--profile',choices=['original-200-120','print-175-110'])
    p.add_argument('--cameras');p.add_argument('--interface');p.add_argument('--port',type=int,default=8789);p.add_argument('--seconds',type=float,default=3600);p.add_argument('--out',type=Path)
    p.add_argument('--session',default='standalone');p.add_argument('--ready',action='store_true');p.add_argument('--heartbeat-required',action='store_true');p.add_argument('--check',action='store_true')
    a=p.parse_args();cfg,bundle=configuration(a.config);cv2.setNumThreads(2)
    if a.interface:cfg['interface']=a.interface
    selected=a.cameras.split(',') if a.cameras else [n for n,c in cfg['cameras'].items() if a.host=='all' or c['host']==a.host]
    if not selected or len(set(selected))!=len(selected) or any(n not in cfg['cameras'] for n in selected):p.error('Invalid camera selection')
    if a.check:
        import ctypes
        import importlib.metadata
        for n in selected:Camera(bundle['cameras'][n]['intrinsics'])
        if any(cfg['cameras'][n]['kind']=='flir' for n in selected):
            from adapters import import_aravis
            A,_=import_aravis();A.Buffer.new_allocate(8)
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:s.bind((cfg['interface'],0))
        if any(cfg['cameras'][n]['kind']=='realsense' for n in selected):import pyrealsense2
        if any(cfg['cameras'][n]['kind']=='kinect' for n in selected):
            lib=ctypes.CDLL(str(ROOT/'kinect/build/libfleet_k4a.so'))  # No enumeration or device open.
            from kinect.device import Frame
            lib.fk_frame_size.restype=ctypes.c_size_t
            if lib.fk_frame_size()!=ctypes.sizeof(Frame):raise RuntimeError('Kinect bridge ABI mismatch')
        print(json.dumps(dict(check='passed',camera_opened=False,cv2=cv2.__version__,cameras=selected,rpm_required=False)));return
    if not a.ready:p.error('--ready confirms scene/optics/tag sizes and exclusive ownership before acquisition')
    if not 0<a.seconds<=3600 or not math.isfinite(a.seconds):p.error('Duration must be finite and<=3600s')
    if not a.out:p.error('New --out directory required')
    import shutil
    if shutil.disk_usage(a.out.parent if a.out.parent.exists() else ROOT).free<20*1024**3:raise RuntimeError('Need20GiB free before acquisition')
    a.out.mkdir(parents=True,exist_ok=False);profile=a.profile or cfg['profile'];app=App(cfg,bundle,a.out,profile,selected);app.session=a.session
    write_json(a.out/'configuration.json',dict(config=cfg,calibration=bundle,selected=selected,profile=profile,session=a.session))
    for sig in [signal.SIGINT,signal.SIGTERM,signal.SIGHUP]:signal.signal(sig,lambda *_:app.stop.set())
    heartbeat=[time.monotonic()];started=time.monotonic()
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*_):pass
        def do_GET(self):
            path=self.path.split('?')[0];typ='application/json'
            if path in ['/status','/observations']:body=json.dumps(app.snapshot(),allow_nan=False).encode()
            elif path=='/calibration':body=json.dumps(bundle,allow_nan=False).encode()
            elif path=='/':body=(ROOT/'ui.html').read_bytes();typ='text/html'
            elif path.startswith('/preview/') and path[9:] in selected:
                with app.lock:body=app.previews.get(path[9:]);typ='image/jpeg'
                if body is None:self.send_error(503);return
            else:self.send_error(404);return
            self.send_response(200);self.send_header('Content-Type',typ);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(body)));self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
        def do_POST(self):
            if self.path!='/control' or self.headers.get('X-Camera-Control')!='1':self.send_error(403);return
            origin=self.headers.get('Origin')
            from urllib.parse import urlsplit
            if origin and urlsplit(origin).netloc!=self.headers.get('Host'):self.send_error(403);return
            try:
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<=4096:raise ValueError('Invalid length')
                data=json.loads(self.rfile.read(length))
                if data.get('session')!=a.session or data.get('action') not in ['heartbeat','stop']:raise ValueError('Wrong session/action')
                heartbeat[0]=time.monotonic()
                if data['action']=='stop':app.stop.set()
                self.send_response(200);self.end_headers();self.wfile.write(b'{}')
            except (ValueError,KeyError):self.send_error(400)
    # Bind before acquisition so a port conflict cannot cause a second owner.
    server=ThreadingHTTPServer(('127.0.0.1',a.port),Handler);server.daemon_threads=True
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    print(json.dumps(dict(state='starting',url=f'http://127.0.0.1:{a.port}',session=a.session,host=a.host,cameras=selected,rpm_required=False)),flush=True)
    try:
        app.start()
        while not app.stop.wait(.2):
            if time.monotonic()-started>=a.seconds:break
            if a.heartbeat_required and time.monotonic()-started>15 and time.monotonic()-heartbeat[0]>5:
                app.errors.append(dict(error='Controller heartbeat lost5s'));break
    finally:app.close();server.shutdown();server.server_close();thread.join(2)
    if app.errors:raise SystemExit('Capture failed; inspect '+str(a.out/'completion.json'))


if __name__=='__main__':main()

