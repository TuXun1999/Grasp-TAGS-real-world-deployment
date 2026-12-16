"""Two SDK processes; all readers quiesce before either SDK is closed."""
from contextlib import ExitStack
import fcntl
import json
import multiprocessing as mp
from pathlib import Path
import queue
import signal
import threading
import time
import traceback
import uuid


def child(name,camera,bundle,sizes,out,control,slot,channel):
    import cv2
    import numpy as np
    from kinect.device import Device
    from detector import Detector
    from rendering import render
    cv2.setNumThreads(2);out=Path(out);dev=None;errors=[];epoch=uuid.uuid4().hex
    for sig in (signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda *_:control['stop'].set())
    try:
        dev=Device(camera['serial'],camera['sdk_index'])
        (out/(name+'-controls-before.json')).write_text(json.dumps(dev.original_controls,indent=2)+'\n')
        control['opened'].wait(20)
        exposure=camera.get('exposure')
        if exposure:dev.control(0,1,int(exposure['exposure_us']));dev.control(8,1,int(exposure['gain']))
        factory=dev.start(dict(color='2160p',depth='off',fps=int(camera['fps']),imu=True),color_format='mjpg')
        (out/(name+'-factory.json')).write_text(json.dumps(factory,indent=2)+'\n')
        control['started'].wait(20)
        detector=Detector(bundle,sizes);previous=None;last=time.monotonic();temperature=None;temp_at=last;started=last;count=0;next_preview=0;preview=None;preview_sequence=0;times=[]
        with (out/(name+'-observations.jsonl')).open('x') as log:
            while not control['stop'].is_set():
                frame=dev.read()
                if frame is None:
                    if time.monotonic()-last>5:raise RuntimeError('No fresh Kinect frame for5s')
                    continue
                m=frame['meta'];stamp=m['device_timestamps_us'][0]
                if previous is not None and stamp<=previous:raise RuntimeError('Repeated/reversed native Kinect exposure timestamp')
                previous=stamp;last=time.monotonic();sample=m.get('temperature_c')
                if sample is None:sample=frame['imu'].get('temperature_c')
                if sample is not None:
                    if not np.isfinite(sample) or sample>=80:raise RuntimeError('Kinect invalid temperature or >=80C')
                    temperature=float(sample);temp_at=last
                if temperature is None:
                    if last-started>5:raise RuntimeError('Kinect temperature missing5s')
                    continue
                if last-temp_at>5:raise RuntimeError('Kinect temperature stale5s')
                raw=frame['color_buffer']
                if not raw.startswith(b'\xff\xd8') or not raw.endswith(b'\xff\xd9'):raise RuntimeError('Incomplete native Kinect JPEG')
                gray=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_GRAYSCALE)
                if gray is None or list(gray.shape[::-1])!=[3840,2160]:raise RuntimeError('Kinect decoded geometry mismatch')
                now=time.monotonic_ns();result=detector.process(name,gray);count+=1;times.append(now);times=times[-120:]
                hz=(len(times)-1)*1e9/(times[-1]-times[0]) if len(times)>1 else 0
                meta=dict(epoch=epoch,frame_id=int(stamp),device_timestamp_us=stamp,timestamp_domain='Kinect device exposure; system timestamp is completed USB receipt',host_receipt_ns=m['received_monotonic_ns'],received_ns=now,temperature_c=temperature,temperature_age_s=last-temp_at,native_format='native MJPEG decoded to pixels',native_size=[3840,2160],exposure_us=m['exposure_us'],iso=m['iso'],payload_bytes=len(raw))
                result.update(camera=name,frame=meta,reference=bundle['reference'],calibration_id=bundle['id'],provisional=True,timing_validated=False,result_ns=time.monotonic_ns())
                if last>=next_preview:
                    color=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
                    preview=render(color,result['tags']);preview_sequence+=1;next_preview=last+.5
                packet=dict(camera=name,result=result,preview=preview,preview_sequence=preview_sequence,capture_hz=hz,detection_hz=hz,frames=count)
                log.write(json.dumps(result,allow_nan=False)+'\n');log.flush()
                try:channel.put_nowait(packet)
                except queue.Full:pass  # Optional dashboard cannot stall native SDK ownership.
    except BaseException:
        errors.append(traceback.format_exc());control['stop'].set()
    finally:
        control['quiescent'][slot]=1
        if dev:
            if control['release'].wait(25):
                try:dev.close()
                except Exception:errors.append(traceback.format_exc())
            else:errors.append('Peer readers did not quiesce; no independent SDK teardown')
        (out/(name+'-completion.json')).write_text(json.dumps(dict(errors=errors,reader_quiescent=True),indent=2)+'\n')
        channel.cancel_join_thread()
    raise SystemExit(1 if errors else 0)


class KinectGroup:
    def __init__(self,cameras,bundle,sizes,out,receive,fail):
        self.cameras=cameras;self.bundle=bundle;self.sizes=sizes;self.out=Path(out);self.receive=receive;self.fail=fail;self.stack=ExitStack();self.children=[];self.queues=[];self.closing=False
        ctx=mp.get_context('spawn');n=len(cameras)
        self.ctx=ctx;self.control=dict(stop=ctx.Event(),release=ctx.Event(),opened=ctx.Barrier(n),started=ctx.Barrier(n),quiescent=ctx.Array('b',n))
    def start(self):
        # Hold both serial locks even when a selected subset is requested.
        for serial in ['000249614612','000164314712']:
            f=self.stack.enter_context(open('/tmp/azure-kinect-'+serial+'.lock','a'));fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        for i,(name,camera) in enumerate(self.cameras.items()):
            channel=self.ctx.Queue(maxsize=1);self.queues.append(channel)
            p=self.ctx.Process(target=child,args=(name,camera,self.bundle,self.sizes,str(self.out),self.control,i,channel),name=name);p.start();self.children.append(p)
        self.thread=threading.Thread(target=self.collect,daemon=True);self.thread.start()
    def release_if_safe(self):
        if self.children and all(self.control['quiescent'][i] or p.exitcode is not None for i,p in enumerate(self.children)):self.control['release'].set()
    def collect(self):
        last={n:time.monotonic() for n in self.cameras};started=time.monotonic()
        while any(p.is_alive() for p in self.children):
            self.release_if_safe()
            for name,channel in zip(self.cameras,self.queues):
                try:packet=channel.get(timeout=.02);last[name]=time.monotonic();self.receive(packet)
                except queue.Empty:pass
                if not self.closing and time.monotonic()-started>30 and time.monotonic()-last[name]>5:self.fail(name,'Kinect worker/result stale5s');self.control['stop'].set()
            if any(p.exitcode not in (None,0) for p in self.children):self.fail('kinect-group','SDK child failed');self.control['stop'].set()
            time.sleep(.005)
        if not self.closing:self.fail('kinect-group','SDK group ended unexpectedly')
    def close(self):
        self.closing=True;self.control['stop'].set();deadline=time.monotonic()+35
        while any(p.is_alive() for p in self.children) and time.monotonic()<deadline:
            self.release_if_safe()
            for p in self.children:p.join(.05)
        forced=[p.pid for p in self.children if p.is_alive()]
        if forced:
            for p in self.children:
                if p.is_alive():p.kill()
            for p in self.children:p.join(3)
        if hasattr(self,'thread'):self.thread.join(2)
        errors=[]
        for name,p in zip(self.cameras,self.children):
            f=self.out/(name+'-completion.json')
            errors.extend(json.loads(f.read_text())['errors'] if f.exists() else ['Missing child completion '+name])
            if p.exitcode:errors.append(name+' exit='+str(p.exitcode))
        self.stack.close()
        if forced:errors.append('Forced SDK termination; restoration not confirmed: '+str(forced))
        if errors:raise RuntimeError('; '.join(errors))
