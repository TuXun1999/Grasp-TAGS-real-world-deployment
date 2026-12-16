#!/usr/bin/env python3
"""Laptop-side seven-camera UI. Standard library only; no RPM or SDK access."""
import argparse,copy,hashlib,json,signal,threading,time
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from urllib.request import Request,urlopen

ROOT=Path(__file__).resolve().parent


class Dashboard:
    STATUS_POLL_HZ=30.
    HEARTBEAT_INTERVAL_S=1.

    def __init__(self,sources,session,bundle,profile,sizes,control=False):
        self.sources=sources;self.session=session;self.bundle=bundle;self.profile=profile;self.sizes=sizes;self.control=control
        self.stop=threading.Event();self.lock=threading.Lock();self.states={};self.receipts={};self.source_errors={};self.threads=[]
        self.calibration_hash=hashlib.sha256(json.dumps(bundle,sort_keys=True).encode()).hexdigest()
    def post(self,url,action):
        data=json.dumps(dict(session=self.session,action=action)).encode()
        with urlopen(Request(url+'/control',data=data,headers={'Content-Type':'application/json','X-Camera-Control':'1'}),timeout=2) as r:return r.read()
    def accept(self,label,packet,start,end):
        if self.session and packet.get('session')!=self.session:raise ValueError('Source session mismatch; refusing another owner')
        if packet.get('calibration_sha256')!=self.calibration_hash:raise ValueError('Source calibration differs from pinned bundle')
        if packet.get('profile')!=self.profile or packet.get('tag_sizes_m')!=self.sizes:raise ValueError('Source target-size profile mismatch')
        with self.lock:self.states[label]=packet;self.receipts[label]=(end,end-start);self.source_errors.pop(label,None)
    def loop(self,label,url):
        next_heartbeat=0.;heartbeat_error=None
        while not self.stop.is_set():
            loop_start=time.monotonic()
            try:
                if self.control and loop_start>=next_heartbeat:
                    next_heartbeat=loop_start+self.HEARTBEAT_INTERVAL_S
                    try:self.post(url,'heartbeat')
                    except Exception as e:heartbeat_error=str(e)
                    else:heartbeat_error=None
                if heartbeat_error is not None:raise RuntimeError(heartbeat_error)
                if self.stop.is_set():break
                # Age the observation by the full status request, independently
                # of the heartbeat, then add cached residence in snapshot().
                start=time.monotonic()
                with urlopen(url+'/status',timeout=2) as r:packet=json.load(r)
                self.accept(label,packet,start,time.monotonic())
            except Exception as e:
                with self.lock:self.source_errors[label]=str(e)
            self.stop.wait(max(.001,1/self.STATUS_POLL_HZ-(time.monotonic()-loop_start)))
    def start(self):
        for label,url in self.sources.items():
            t=threading.Thread(target=self.loop,args=(label,url),daemon=True);t.start();self.threads.append(t)
    def snapshot(self):
        with self.lock:
            now=time.monotonic();cameras={};observations={};errors=[]
            for label,packet in self.states.items():
                end,duration=self.receipts[label];age=now-end+duration;unavailable=self.stop.is_set() or label in self.source_errors or now-end>1 or packet.get('state')!='running'
                for n,c in packet.get('cameras',{}).items():
                    if n in cameras:raise ValueError('Camera appears at more than one source: '+n)
                    c=copy.deepcopy(c);c['source_host']=label;c['network_age_bound_s']=age
                    if c.get('frame_age_s') is not None:c['frame_age_s']+=age
                    if unavailable or c.get('state')!='receiving':c.update(state='stale',capture_hz=0,detection_hz=0)
                    # Make a source restart's preview sequence distinct.
                    c['preview_sequence']=str(packet.get('session'))+':'+str(c.get('preview_sequence',0))
                    cameras[n]=c
                for n,o in packet.get('observations',{}).items():
                    o=copy.deepcopy(o);o['age_s']=o.get('age_s',0)+age;o['fresh']=bool(o.get('fresh') and not unavailable and o['age_s']<=.25)
                    o['timestamp_note']='Device/host clocks retained separately; no cross-host exposure synchronization validated'
                    observations[n]=o
                errors.extend(packet.get('errors',[]))
            errors.extend(dict(source=k,error=v) for k,v in self.source_errors.items())
            for n,c in self.bundle['cameras'].items():cameras.setdefault(n,dict(state='unavailable',capture_hz=0,detection_hz=0))
            return dict(schema=1,rpm_required=False,state='running' if not self.stop.is_set() else 'stopped',profile=self.profile,tag_sizes_m=self.sizes,reference=self.bundle['reference'],calibration_id=self.bundle['id'],calibration_sha256=self.calibration_hash,cameras=cameras,observations=observations,errors=errors,provisional=True,timing_validated=False,absolute_accuracy_verified=False)
    def preview(self,name):
        with self.lock:
            labels=[label for label,p in self.states.items() if name in p.get('cameras',{})]
        if len(labels)!=1:raise ValueError('Camera has no unique source')
        with urlopen(self.sources[labels[0]]+'/preview/'+name,timeout=2) as r:return r.read()
    def close(self):
        self.stop.set()
        if self.control:
            for url in self.sources.values():
                try:self.post(url,'stop')
                except Exception:pass
        for t in self.threads:t.join(3)


def serve(app,port,seconds):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*_):pass
        def do_GET(self):
            path=self.path.split('?')[0];typ='application/json'
            try:
                if path=='/':body=(ROOT/'ui.html').read_bytes();typ='text/html; charset=utf-8'
                elif path in ['/status','/observations']:body=json.dumps(app.snapshot(),allow_nan=False).encode()
                elif path=='/calibration':body=json.dumps(app.bundle,allow_nan=False).encode()
                elif path.startswith('/preview/') and path[9:] in app.bundle['cameras']:body=app.preview(path[9:]);typ='image/jpeg'
                else:self.send_error(404);return
            except (OSError,ValueError) as e:self.send_error(503,str(e));return
            self.send_response(200);self.send_header('Content-Type',typ);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(body)));self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler);server.daemon_threads=True
    t=threading.Thread(target=server.serve_forever,daemon=True);t.start();app.start()
    print(json.dumps(dict(url=f'http://127.0.0.1:{port}',sources=app.sources,rpm_required=False)),flush=True)
    try:app.stop.wait(seconds)
    finally:app.close();server.shutdown();server.server_close();t.join(2)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--cs0-url',default='http://127.0.0.1:18880');p.add_argument('--cs1-url',default='http://127.0.0.1:18881');p.add_argument('--port',type=int,default=8788);p.add_argument('--seconds',type=int,default=3600);p.add_argument('--session',default='');p.add_argument('--profile',default='original-200-120',choices=['original-200-120','print-175-110']);a=p.parse_args()
    if not 0<a.seconds<=3600:p.error('Duration must be1–3600s')
    cfg=json.loads((ROOT/'config.json').read_text());bundle=json.loads((ROOT/cfg['calibration']).read_text());app=Dashboard(dict(cs0=a.cs0_url.rstrip('/'),cs1=a.cs1_url.rstrip('/')),a.session,bundle,a.profile,cfg['profiles'][a.profile])
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda *_:app.stop.set())
    serve(app,a.port,a.seconds)


if __name__=='__main__':main()
