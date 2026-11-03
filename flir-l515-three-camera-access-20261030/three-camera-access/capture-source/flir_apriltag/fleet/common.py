"""Versioned identities and bounded transport shared by every camera host."""
from collections import deque
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import struct
import threading
import time
import uuid

SCHEMA = 1
MAX_META = 256 * 1024
MAX_IMAGE = 64 * 1024 * 1024
HEADER = struct.Struct('!4sIQ')
MAGIC = b'FLT1'
ROOT = Path(__file__).resolve().parents[2]


def json_bytes(x):
    return json.dumps(x, separators=(',', ':'), allow_nan=False).encode()


def atomic_json(path, x):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(path.name + '.tmp-' + uuid.uuid4().hex)
    temp.write_bytes(json_bytes(x) + b'\n'); os.replace(temp, path)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def frame_key(frame):
    return (frame['camera'], frame['epoch'], int(frame['frame_id']))


def validate_frame(f, payload_size=None):
    if f.get('schema') != SCHEMA or f.get('kind') != 'frame':
        raise ValueError('Unsupported frame schema')
    for k in ('camera', 'epoch', 'clock_epoch', 'calibration_id'):
        if not isinstance(f.get(k), str) or not f[k]: raise ValueError('Missing frame identity: ' + k)
    w, h = f['size']; fmt = f['format']; stride = f['stride']
    if any(type(v) is not int or v <= 0 for v in (w, h)) or w*h > 20_000_000:
        raise ValueError('Invalid geometry')
    if type(f['frame_id']) is not int or f['frame_id'] < 0: raise ValueError('Invalid frame ID')
    for k in ('ready_ns', 'capture_ns', 'time_sigma_ns', 'exposure_us'):
        if not isinstance(f.get(k), (int, float)) or not math.isfinite(f[k]) or f[k] < 0:
            raise ValueError('Invalid timestamp: ' + k)
    bpp = {'gray8':1, 'bayer_rg8':1, 'yuyv':2, 'rgb8':3, 'bgr8':3, 'nv12':1}
    if fmt not in bpp and fmt != 'mjpeg': raise ValueError('Unsupported image format')
    if fmt != 'mjpeg':
        if stride < w*bpp[fmt]: raise ValueError('Short stride')
        expected = stride*h*(3 if fmt == 'nv12' else 1)//(2 if fmt == 'nv12' else 1)
        if payload_size is not None and payload_size != expected: raise ValueError('Incomplete raw image')
    if payload_size is not None and not 0 < payload_size <= MAX_IMAGE: raise ValueError('Invalid image length')
    roi=f.get('roi', [0,0,w,h]); native=f.get('native_size', [w,h])
    if len(roi)!=4 or roi[2:] != [w,h] or min(roi[:2])<0 or roi[0]+w>native[0] or roi[1]+h>native[1]:
        raise ValueError('Invalid native ROI')
    return f


def envelope(camera, epoch, number, size, fmt, stride, ready_ns, *, calibration_id,
             native=None, capture_ns=None, time_sigma_ns=1e9, clock_epoch=None, exposure_us=0, **extra):
    return validate_frame(dict(schema=SCHEMA, kind='frame', camera=camera, epoch=epoch,
        clock_epoch=clock_epoch or epoch, frame_id=int(number), size=list(size), native_size=list(size),
        roi=[0,0,*size], format=fmt, stride=int(stride), ready_ns=int(ready_ns),
        capture_ns=int(ready_ns if capture_ns is None else capture_ns), time_sigma_ns=float(time_sigma_ns),
        exposure_us=float(exposure_us), calibration_id=calibration_id, native=native or {}, **extra))


def recv_exact(sock, n):
    data=bytearray(n); view=memoryview(data)
    while view:
        count=sock.recv_into(view)
        if not count: raise EOFError('Peer closed inside message')
        view=view[count:]
    return data


def send_packet(sock, meta, payload=b''):
    raw=json_bytes(meta)
    if len(raw)>MAX_META or len(payload)>MAX_IMAGE: raise ValueError('Oversize message')
    views=[memoryview(x) for x in (HEADER.pack(MAGIC,len(raw),len(payload)),raw,payload) if len(x)]
    while views:
        n=sock.sendmsg(views)
        if n<=0: raise ConnectionError('Non-progressing send')
        while views and n>=len(views[0]): n-=len(views.pop(0))
        if n: views[0]=views[0][n:]


def recv_packet(sock, buffers=None):
    magic,n,p=HEADER.unpack(recv_exact(sock,HEADER.size))
    if magic!=MAGIC or not 0<n<=MAX_META or p>MAX_IMAGE: raise ValueError('Invalid protocol header')
    meta=json.loads(recv_exact(sock,n))
    if p and buffers is not None:
        if len(buffers[0])<p:buffers[0]=bytearray(p)
        payload=memoryview(buffers[0])[:p];view=payload
        while view:
            count=sock.recv_into(view)
            if not count:raise EOFError('Peer closed inside image')
            view=view[count:]
    else:payload=recv_exact(sock,p) if p else b''
    if meta.get('kind')=='frame': validate_frame(meta,p)
    return meta,payload


class Latest:
    def __init__(self): self.cv=threading.Condition(); self.item=None; self.closed=False; self.dropped=0
    def put(self,item):
        with self.cv:
            if self.closed: return False
            if self.item is not None: self.dropped+=1
            self.item=item; self.cv.notify(); return True
    def get(self,timeout=.5):
        with self.cv:
            self.cv.wait_for(lambda:self.item is not None or self.closed,timeout)
            item=self.item; self.item=None; return item
    def close(self):
        with self.cv: self.closed=True; self.cv.notify_all()


class Budget:
    """Shared host/link token bucket. Never waits in a capture thread."""
    def __init__(self,mbps,burst_bytes=MAX_IMAGE):
        self.rate=mbps*1e6/8; self.cap=burst_bytes; self.tokens=float(burst_bytes)
        self.last=time.monotonic(); self.lock=threading.Lock()
    def allow(self,n):
        with self.lock:
            now=time.monotonic();self.tokens=min(self.cap,self.tokens+(now-self.last)*self.rate);self.last=now
            if n>self.tokens:return False
            self.tokens-=n;return True


def provenance(out, config):
    import subprocess
    out=Path(out); out.mkdir(parents=True,exist_ok=False)
    files=list((ROOT/'flir_apriltag/fleet').glob('*.py'))
    snapshots=out/'source';snapshots.mkdir()
    for f in files:(snapshots/f.name).write_bytes(f.read_bytes())
    git_errors={}
    def git(*args):
        try:return subprocess.check_output(['git',*args],cwd=ROOT,text=True,stderr=subprocess.DEVNULL,timeout=5).strip()
        except (OSError,subprocess.SubprocessError) as exc:
            git_errors[' '.join(args)]=str(exc);return None
    atomic_json(out/'run.json',dict(config=json.loads(json.dumps(config,default=str)),host=socket.gethostname(),started_utc=time.time(),
        pid=os.getpid(),git_commit=git('rev-parse','HEAD'),git_dirty=git('status','--porcelain'),
        source_sha256={f.name:digest(f) for f in files},git_errors=git_errors,automatic_retry=False))


def capture_profile(frame):
    return dict(format=frame.get('derived_from',frame['format']),size=frame.get('native_size',frame['size']),
        fps=frame.get('requested_fps'),clock_domain=frame.get('native',{}).get('timestamp_domain','device'),
        timestamp_model=frame.get('native',{}).get('timestamp_model','device_or_receipt_mapping'))


def validate_observation(obs):
    if obs.get('schema')!=SCHEMA or obs.get('kind')!='observation' or obs.get('branch') not in ('local','offload','preview'):
        raise ValueError('Unsupported observation envelope')
    validate_frame(obs['frame'])
    for key in ('decode_ms','detect_ms'):
        if not isinstance(obs.get(key),(float,int)) or not math.isfinite(obs[key]) or obs[key]<0:raise ValueError('Invalid processing duration')
    seen={}
    for tag in obs['tags']:
        if tag.get('family')!='tag36h11' or type(tag.get('tag_id')) is not int or tag['tag_id']<0:raise ValueError('Unsupported tag identity')
        xy=tag.get('corners_px')
        if not isinstance(xy,list) or len(xy)!=4 or any(len(p)!=2 or not all(isinstance(v,(float,int)) and math.isfinite(v) for v in p) for p in xy):raise ValueError('Nonfinite or malformed native corners')
        if not math.isfinite(tag['min_side_px']) or tag['min_side_px']<0:raise ValueError('Invalid tag size in pixels')
        if tag['tag_id'] in seen and not (seen[tag['tag_id']] and tag.get('duplicate_id')):raise ValueError('Unmarked duplicate tag ID')
        seen[tag['tag_id']]=tag.get('duplicate_id',False)
    board=obs.get('board')
    if board:
        if len(board['ids'])!=len(set(board['ids'])) or len(board['corners'])!=len(board['ids']):raise ValueError('Malformed board identities')
        if any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in board['corners']):raise ValueError('Nonfinite board corners')
    return obs
