#!/usr/bin/env python3
"""L515 server with atomic RGB frame metadata for Grasp-TAGS goal snapshots.

Derived from l515-camera-server-start-here-20261030T052220Z/l515-camera-server/viewer.py
(source SHA256 808c1bce55d465148976ed5bb7766bf00135e5becf6df0ba840f23a2022e5b26).
Run on CS1 with its existing RealSense Python environment via start_third_camera.sh.
Camera acquisition, serial locking, temporary ACL restoration, stream freshness,
temperature limits and bounded lifetime are retained from the supplied server.
The added protocol binds every RGB JPEG to its actual native color frame.
"""
import argparse
from collections import deque
import fcntl
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import importlib.metadata
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import traceback
import uuid

import cv2
import numpy as np
import pyrealsense2 as rs
"""Per-stream freshness guards; receiving a frameset does not make it fresh."""
class Freshness:
    def __init__(self, max_age_s=5):
        self.max_age_ns=int(max_age_s*1e9)
        self.last={}
    def observe(self,name,info,ready_ns):
        number=info['frame_number'];stamp=info['timestamp_ms']
        previous=self.last.get(name)
        if previous is None:
            self.last[name]=(number,stamp,ready_ns)
        elif number!=previous[0]:
            if number<previous[0] or stamp<=previous[1]:
                raise RuntimeError(f'{name} frame counter/timestamp reversed: previous={previous}, current_number={number}, current_timestamp_ms={stamp}, domain={info.get("timestamp_domain")}, ready_ns={ready_ns}')
            self.last[name]=(number,stamp,ready_ns)
        elif ready_ns-previous[2]>self.max_age_ns:
            raise RuntimeError(f'{name} has no fresh frame for over five seconds')


HTML='''<!doctype html><meta charset="utf-8"><title>L515 · CS1</title>
<style>body{background:#111820;color:#e7edf5;font:16px system-ui;margin:28px}h1{margin:0}small{color:#afbecd}.views{display:flex;gap:18px;margin:22px 0}.views>div{flex:1}img{width:100%;background:#202c38;border-radius:9px}pre{white-space:pre-wrap;background:#202c38;padding:18px;border-radius:9px}a{color:#85c6ff}</style>
<h1>RealSense L515 · CS1</h1><small>Native RGB and depth · read-only preview · no fleet extrinsics applied</small>
<p id="state">Loading…</p><div class="views"><div>Color<img id="rgb"></div><div>Depth · 0.25–9 m<img id="depth"></div></div>
<pre id="stats"></pre><p>Capture is bounded. After it stops, images are the last captured frames; their age continues increasing.</p>
<a href="/status">Status JSON</a> · <a href="/calibration">Factory calibration JSON</a>
<script>async function update(){try{let r=await fetch('/status',{cache:'no-store'}),s=await r.json();document.querySelector('#state').textContent=s.state+' | Last frame age: '+(s.frame_age_s==null?'n/a':s.frame_age_s.toFixed(1)+' s');document.querySelector('#stats').textContent=JSON.stringify(s.summary||s.latest||s,null,2);if(s.frames>0){rgb.src='/color.jpg?t='+Date.now();depth.src='/depth.jpg?t='+Date.now()}}catch(e){document.querySelector('#state').textContent='Viewer unavailable: '+e}}update();setInterval(update,100)</script>'''

p=argparse.ArgumentParser()
p.add_argument('--serial',required=True)
p.add_argument('--out',type=Path,required=True)
p.add_argument('--bind',default='10.0.0.211')
p.add_argument('--port',type=int,default=8774)
p.add_argument('--seconds',type=float,default=30)
p.add_argument('--serve-seconds',type=float,default=300)
p.add_argument('--color-width',type=int,default=1920)
p.add_argument('--color-height',type=int,default=1080)
p.add_argument('--color-format',choices=['yuyv','rgb8','bgr8'],default='yuyv')
p.add_argument('--depth-width',type=int,default=1024)
p.add_argument('--depth-height',type=int,default=768)
p.add_argument('--fps',type=int,default=30)
p.add_argument('--warmup',type=float,default=2)
p.add_argument('--preview-fps',type=float,default=10)
a=p.parse_args()
if not 0<a.seconds<=3600 or not a.seconds<=a.serve_seconds<=3660 or not 1<=a.preview_fps<=30:
    raise SystemExit('Require capture<=3600s, capture<=server<=3660s, preview1–30FPS')
a.out.mkdir(parents=True,exist_ok=False)
(a.out/'config.json').write_text(json.dumps(vars(a),default=str,indent=2)+'\n')
(a.out/'source.py').write_bytes(Path(__file__).read_bytes())
lock=(Path('/tmp')/('realsense-'+a.serial+'.lock')).open('w')
fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
cv2.setNumThreads(2)
stop=threading.Event();preview_stop=threading.Event();guard=threading.Lock()
state=dict(state='starting',frames=0,latest=None,summary=None,error=None,
    serial=a.serial,capture_id=uuid.uuid4().hex,goal_snapshot_protocol=1)
color_preview=None
latest=None;latest_ready=None;images={};calibration={}
allowed={'10.0.0.20','10.0.0.211','127.0.0.1'}

def status():
    with guard:
        preview_info=None
        if color_preview is not None:
            preview_info=dict(color_preview,age_s=(time.monotonic_ns()-color_preview['ready_ns'])/1e9)
        return dict(state,frame_age_s=None if latest_ready is None else (time.monotonic_ns()-latest_ready)/1e9,
                    color_preview=preview_info)

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def do_GET(self):
        if self.client_address[0] not in allowed:
            self.send_error(403);return
        path=self.path.split('?')[0]
        image_headers={}
        if path=='/':body=HTML.encode();ctype='text/html; charset=utf-8'
        elif path=='/status':body=json.dumps(status(),allow_nan=False).encode();ctype='application/json'
        elif path=='/calibration':body=json.dumps(calibration).encode();ctype='application/json'
        elif path in ['/color.jpg','/depth.jpg']:
            # Bytes and their native-frame identity are copied under one lock.
            with guard:
                body=images.get(path)
                if path=='/color.jpg' and color_preview is not None:
                    image_headers={
                        'X-L515-Serial':state['serial'], 'X-L515-Capture-Id':state['capture_id'],
                        'X-L515-Color-Frame':str(color_preview['frame_number']),
                        'X-L515-Frame-Age-S':str((time.monotonic_ns()-color_preview['ready_ns'])/1e9),
                        'X-L515-Source-Width':str(color_preview['source_width']),
                        'X-L515-Source-Height':str(color_preview['source_height']),
                        'X-L515-Image-Width':str(color_preview['image_width']),
                        'X-L515-Image-Height':str(color_preview['image_height']),
                        'X-L515-State':state['state'], 'X-L515-Protocol':'1'}
            if body is None:self.send_error(503,'No frame yet');return
            ctype='image/jpeg'
        else:self.send_error(404);return
        self.send_response(200)
        self.send_header('Content-Type',ctype)
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(body)))
        for name,value in image_headers.items():self.send_header(name,value)
        self.end_headers();self.wfile.write(body)

server=ThreadingHTTPServer((a.bind,a.port),Handler)
threading.Thread(target=server.serve_forever,daemon=True).start()
print(json.dumps(dict(state='starting',url=f'http://{a.bind}:{a.port}',out=str(a.out),
    goal_snapshot_protocol=1)),flush=True)
created=time.monotonic()
for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda *_:stop.set())

def intrinsics(profile):
    v=profile.as_video_stream_profile();x=v.get_intrinsics()
    return dict(width=x.width,height=x.height,fx=x.fx,fy=x.fy,ppx=x.ppx,ppy=x.ppy,model=str(x.model),coeffs=list(x.coeffs))

def frame_info(frame):
    v=frame.profile.as_video_stream_profile()
    return dict(frame_number=frame.get_frame_number(),timestamp_ms=frame.get_timestamp(),timestamp_domain=str(frame.get_frame_timestamp_domain()),format=str(v.format()),width=v.width(),height=v.height(),stride_bytes=frame.get_stride_in_bytes(),buffer_bytes=frame.get_data_size())

def bgr(frame):
    raw=np.asanyarray(frame.get_data())
    if a.color_format=='yuyv':
        packed=raw.view(np.uint8).reshape(a.color_height,frame.get_stride_in_bytes())
        pixels=packed[:,:a.color_width*2].reshape(a.color_height,a.color_width,2)
        return cv2.cvtColor(pixels,cv2.COLOR_YUV2BGR_YUY2)
    if a.color_format=='rgb8':return cv2.cvtColor(raw,cv2.COLOR_RGB2BGR)
    return raw

def preview():
    global color_preview
    while not preview_stop.wait(1/a.preview_fps):
        with guard:item=latest
        if item is None:continue
        color,depth,scale,color_ready_ns=item
        rgb=bgr(color)
        pixels=np.asanyarray(depth.get_data())
        valid=pixels>0
        distance=pixels.astype(np.float32)*scale
        gray=(np.clip(distance/9.,0,1)*255).astype(np.uint8)
        depth_rgb=cv2.applyColorMap(gray,cv2.COLORMAP_TURBO)
        depth_rgb[~valid]=0
        rgb=cv2.resize(rgb,(960,540),interpolation=cv2.INTER_AREA)
        depth_rgb=cv2.resize(depth_rgb,(768,576),interpolation=cv2.INTER_NEAREST)
        encoded={}
        for path,image in [('/color.jpg',rgb),('/depth.jpg',depth_rgb)]:
            ok,blob=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,85])
            if not ok:raise RuntimeError('Preview encoding failed')
            encoded[path]=blob.tobytes()
        stats=dict(valid_depth_fraction=float(valid.mean()))
        if valid.any():stats.update(depth_m_p05_p50_p95=np.percentile(distance[valid],[5,50,95]).tolist())
        color_info=frame_info(color)
        with guard:
            images.update(encoded)
            color_preview=dict(frame_number=color_info['frame_number'],ready_ns=color_ready_ns,
                timestamp_ms=color_info['timestamp_ms'],timestamp_domain=color_info['timestamp_domain'],
                source_width=color_info['width'],source_height=color_info['height'],
                image_width=rgb.shape[1],image_height=rgb.shape[0],full_field=True)
            if state['latest'] is not None:state['latest']['depth_quality']=stats

def temporary_access():
    matches=[]
    for path in Path('/sys/bus/usb/devices').glob('*'):
        if not (path/'idVendor').exists() or not (path/'serial').exists():continue
        if (path/'idVendor').read_text().strip()=='8086' and (path/'idProduct').read_text().strip()=='0b64' and (path/'serial').read_text().strip().lstrip('0').lower()==a.serial.lstrip('0').lower():matches.append(path)
    if len(matches)!=1:raise RuntimeError('Expected exactly one matching L515 USB parent')
    usb=matches[0]
    nodes=[Path('/dev/bus/usb')/f"{int((usb/'busnum').read_text()):03d}"/f"{int((usb/'devnum').read_text()):03d}"]
    for name in ['video4linux','hidraw']:
        for child in (Path('/sys/class')/name).glob('*'):
            if (child/'device').resolve().is_relative_to(usb.resolve()):nodes.append(Path('/dev')/child.name)
    originals={}
    try:
        for node in nodes:
            if os.access(node,os.R_OK|os.W_OK):continue
            acl=subprocess.check_output(['getfacl','-cp',str(node)],text=True)
            originals[str(node)]=acl
            subprocess.run(['sudo','-n','setfacl','-m',f'u:{os.getuid()}:rw',str(node)],check=True,capture_output=True)
    except BaseException:
        restore_access(originals)
        raise
    (a.out/'temporary-access.json').write_text(json.dumps(dict(usb_parent=str(usb),matched_nodes=list(map(str,nodes)),original_acl=originals),indent=2)+'\n')
    return originals

def restore_access(originals):
    for node,acl in originals.items():
        subprocess.run(['sudo','-n','setfacl','--set-file=-',node],input=acl,text=True,capture_output=True,check=True)

freshness=Freshness()
pipe=None;started=False;records=[];temps={};unavailable_temps={};error=None;access={};preview_errors=[]
def guarded_preview():
    try:preview()
    except BaseException:
        preview_errors.append(traceback.format_exc());stop.set()
preview_thread=threading.Thread(target=guarded_preview,daemon=True)
try:
    access=temporary_access()
    pipe=rs.pipeline()
    cfg=rs.config();cfg.enable_device(a.serial)
    cfg.enable_stream(rs.stream.depth,a.depth_width,a.depth_height,rs.format.z16,a.fps)
    cfg.enable_stream(rs.stream.color,a.color_width,a.color_height,getattr(rs.format,a.color_format),a.fps)
    profile=pipe.start(cfg);started=True
    device=profile.get_device();depth_sensor=device.first_depth_sensor();scale=depth_sensor.get_depth_scale()
    color_profile=profile.get_stream(rs.stream.color);depth_profile=profile.get_stream(rs.stream.depth)
    extra=depth_profile.get_extrinsics_to(color_profile)
    calibration.update(color=intrinsics(color_profile),depth=intrinsics(depth_profile),depth_scale_m=scale,
        depth_to_color=dict(rotation_column_major=list(extra.rotation),translation_m=list(extra.translation)),
        fleet_extrinsics=None)
    (a.out/'calibration.json').write_text(json.dumps(calibration,indent=2)+'\n')
    information={}
    for name,opt in rs.camera_info.__members__.items():
        try:
            if device.supports(opt):information[name]=device.get_info(opt)
        except RuntimeError:pass
    (a.out/'device.json').write_text(json.dumps(information,indent=2)+'\n')
    temperature_options=[]
    for sensor in device.query_sensors():
        for opt in sensor.get_supported_options():
            if 'temperature' in str(opt):temperature_options.append((sensor,opt))
    preview_thread.start()
    begin=time.monotonic();cpu_begin=time.process_time();next_temp=begin;next_rate=begin;recent=deque(maxlen=180);live_rates={}
    with guard:state['state']='capturing'
    print(json.dumps(dict(state='capturing',serial=a.serial,capture_id=state['capture_id'],
        color_size=[a.color_width,a.color_height],goal_snapshot_protocol=1)),flush=True)
    with (a.out/'frames.jsonl').open('w') as log:
        while not stop.is_set() and time.monotonic()-begin<a.seconds:
            wait_start=time.monotonic_ns();frames=pipe.wait_for_frames(5000);ready=time.monotonic_ns()
            color=frames.get_color_frame();depth=frames.get_depth_frame()
            if not color or not depth:raise RuntimeError('Missing RGB/depth in frameset')
            c=frame_info(color);d=frame_info(depth)
            freshness.observe('color',c,ready);freshness.observe('depth',d,ready)
            for info,width,height in [(c,a.color_width,a.color_height),(d,a.depth_width,a.depth_height)]:
                if (info['width'],info['height'])!=(width,height) or info['buffer_bytes']!=info['stride_bytes']*height:
                    raise RuntimeError('Unexpected geometry/stride/buffer size')
            if time.monotonic()>=next_temp:
                for sensor,opt in temperature_options:
                    value=sensor.get_option(opt)
                    if not np.isfinite(value) or value < -100:
                        unavailable_temps[str(opt)]=str(value);continue
                    temps[str(opt)]=value
                    if value>=80:raise RuntimeError('Camera temperature >=80C')
                next_temp=time.monotonic()+1
            row=dict(index=len(records)+1,ready_ns=ready,elapsed_s=time.monotonic()-begin,
                wait_ms=(ready-wait_start)/1e6,color=c,depth=d,temperatures_c=dict(temps))
            recent.append(row)
            if time.monotonic()>=next_rate and len(recent)>2:
                for name in ['color','depth']:
                    unique=[];previous=None
                    for observed in recent:
                        number=observed[name]['frame_number']
                        if number!=previous:unique.append(observed);previous=number
                    live_rates[name+'_fresh_hz']=0.0
                    if len(unique)>1:
                        live_rates[name+'_fresh_hz']=(len(unique)-1)*1e9/(unique[-1]['ready_ns']-unique[0]['ready_ns'])
                next_rate=time.monotonic()+1
            row['live_rates']=dict(live_rates)
            records.append(row);log.write(json.dumps(row)+'\n');log.flush()
            with guard:
                latest=(color,depth,scale,freshness.last['color'][2]);latest_ready=ready
                state.update(frames=len(records),latest=row)
    if preview_errors:raise RuntimeError(preview_errors[0])
    elapsed=time.monotonic()-begin;cpu_seconds=time.process_time()-cpu_begin
    preview_stop.set();preview_thread.join(timeout=3)
    with guard:item=latest
    if item is not None:
        color,depth,scale,color_ready_ns=item
        color_image=bgr(color);depth_raw=np.asanyarray(depth.get_data()).copy()
        np.asanyarray(color.get_data()).tofile(str(a.out/'color-native.bin'))
        color_layout=frame_info(color)
        color_layout.update(numpy_dtype=str(np.asanyarray(color.get_data()).dtype),numpy_shape=list(np.asanyarray(color.get_data()).shape))
        (a.out/'snapshot-layout.json').write_text(json.dumps(dict(color=color_layout,depth=frame_info(depth)),indent=2)+'\n')
        cv2.imwrite(str(a.out/'color.png'),color_image)
        cv2.imwrite(str(a.out/'depth-raw.png'),depth_raw)
        with guard:
            for path,blob in images.items():(a.out/path.lstrip('/')).write_bytes(blob)
    measured=[r for r in records if r['elapsed_s']>=a.warmup]
    summary=dict(sdk=importlib.metadata.version('pyrealsense2'),serial=a.serial,framesets=len(records),
        elapsed_s=elapsed,warmup_s=a.warmup,process_cpu_one_core_percent=cpu_seconds/elapsed*100,
        process_cpu_machine_percent=cpu_seconds/elapsed/6*100,streams={},temperatures_c=temps,
        unavailable_temperatures=unavailable_temps,
        bandwidth_scope='Delivered SDK image bytes, not independently measured USB wire payload',
        latency_scope='No optical sensor-to-display latency measurement')
    for name in ['color','depth']:
        fresh=[];previous=None;gaps=0;duplicates=0
        for row in measured:
            number=row[name]['frame_number']
            if previous is not None:
                if number==previous:duplicates+=1;continue
                if number<previous:raise RuntimeError('Frame number reversed')
                gaps+=max(0,number-previous-1)
            fresh.append(row);previous=number
        if len(fresh)<2:raise RuntimeError('Insufficient fresh frames')
        span=(fresh[-1]['ready_ns']-fresh[0]['ready_ns'])/1e9
        stamps=[r[name]['timestamp_ms'] for r in fresh]
        if any(y<=x for x,y in zip(stamps,stamps[1:])):raise RuntimeError('Non-increasing device timestamp')
        summary['streams'][name]=dict(fresh_frames=len(fresh),host_fresh_hz=(len(fresh)-1)/span,
            timestamp_delivered_hz=(len(fresh)-1)*1000/(stamps[-1]-stamps[0]),frame_id_gaps=gaps,
            duplicated_frames=duplicates,SDK_payload_mbps=sum(r[name]['buffer_bytes'] for r in fresh[1:])*8/span/1e6,
            size=[fresh[-1][name]['width'],fresh[-1][name]['height']],format=fresh[-1][name]['format'],
            bytes_per_frame=fresh[-1][name]['buffer_bytes'],timestamp_domain=fresh[-1][name]['timestamp_domain'])
    valid=depth_raw>0
    quality=dict(valid_depth_fraction=float(valid.mean()))
    if valid.any():quality['depth_m_p05_p50_p95']=np.percentile(depth_raw[valid].astype(np.float32)*scale,[5,50,95]).tolist()
    summary['last_depth_quality']=quality
    (a.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    with guard:state.update(state='stopped',summary=summary)
except BaseException as exc:
    error=traceback.format_exc()
    (a.out/'error.txt').write_text(error)
    with guard:state.update(state='failed',error=str(exc))
finally:
    preview_stop.set()
    if preview_thread.is_alive():preview_thread.join(timeout=3)
    stopped=not started
    try:
        if started:pipe.stop();stopped=True
    except BaseException:
        error=traceback.format_exc()
        with guard:state.update(state='failed',error=error)
    finally:
        try:restore_access(access)
        except BaseException:
            error=traceback.format_exc()
            with guard:state.update(state='failed',error=error)
    (a.out/'capture-complete.json').write_text(json.dumps(dict(state='failed' if error else 'complete',camera_stopped=stopped,error=error))+'\n')
    (a.out/'status.json').write_text(json.dumps(status(),indent=2)+'\n')

# Serve cached images/stats after the bounded acquisition; no automatic restart.
while not stop.wait(.25) and time.monotonic()-created<a.serve_seconds:pass
server.shutdown();server.server_close()
fcntl.flock(lock,fcntl.LOCK_UN);lock.close()
raise SystemExit(1 if error else 0)
