"""One SDK owner per device; latest-only processing/transport and local recording."""
from contextlib import ExitStack
import fcntl
from collections import deque
import json
import os
from pathlib import Path
import signal
import socket
import sys
import threading
import time
import traceback
from urllib.request import urlopen
import uuid
import cv2
import numpy as np
from .common import ROOT,Latest,Budget,atomic_json,send_packet,recv_packet,envelope,frame_key,provenance
from .clock import AffineClock,HostSync
from .detection import Detector,gray_pixels
from .recording import Recorder
from .geometry import normalize_calibration


def cpu_temperature(required=True):
    """Host telemetry; it is not the camera's internal temperature."""
    values=[]
    for d in Path('/sys/class/hwmon').glob('hwmon*'):
        try:
            if (d/'name').read_text().strip() not in ('coretemp','k10temp'):continue
            values += [float(p.read_text())/1000 for p in d.glob('temp*_input')]
        except (OSError,ValueError):pass
    values=[v for v in values if np.isfinite(v)]
    if not values:
        if required:raise RuntimeError('CPU temperature unavailable')
        return None
    return max(values)


_CPU_TEMPERATURE_UNSET=object()


def enforce_cpu_temperature(cfg,context='Fleet',temperature=_CPU_TEMPERATURE_UNSET):
    """None disables only software host-CPU temperature admission/runtime stops.

    Adam requested ignoring computer temperatures on 29 October 2026. Camera
    temperature/freshness/integrity guards remain independent and unchanged.
    """
    limit=cfg.get('cpu_temperature_limit_c')
    if limit is None:return
    value=cpu_temperature() if temperature is _CPU_TEMPERATURE_UNSET else temperature
    if value is None or not np.isfinite(value):raise RuntimeError(context+' CPU temperature unavailable')
    if value>=limit:raise RuntimeError(f'{context} CPU {value} C >= {limit} C')


class Channel:
    def __init__(self,cfg,camera,kind):
        self.sock=socket.create_connection((cfg['bind'],cfg['frame_port']),timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        send_packet(self.sock,dict(schema=1,kind='hello',camera=camera,channel=kind))
        reply,_=recv_packet(self.sock)
        if reply.get('kind')!='ready':raise RuntimeError('Receiver not ready')
    def exchange(self,meta,payload=b''):
        send_packet(self.sock,meta,payload);return recv_packet(self.sock)[0]
    def close(self):
        try:send_packet(self.sock,dict(kind='end',schema=1))
        except OSError:pass
        self.sock.close()


class Processor:
    def __init__(self,cfg,name,out,stop,sync,budget,record=False):
        self.cfg=cfg;self.name=name;self.camera=cfg['cameras'][name];self.out=out;self.stop=stop;self.sync=sync;self.budget=budget
        self.slot=Latest();self.images=Latest();self.errors=[];self.record=record;self.session={};self.recorder=None
        self.capture_times=deque(maxlen=90);self.captured=0;self.local_detected=0
        self.count=0;self.sent=0;self.transport_dropped=0;self.started=time.monotonic();self.last=time.monotonic()
        self.thread=threading.Thread(target=self.run,daemon=True);self.transport=threading.Thread(target=self.offload,daemon=True)
        self.thread.start();self.transport.start()
    def offload(self):
        channel=None
        try:
            if self.camera['mode'] not in ('offload','compare'):return
            while not self.stop.is_set():
                item=self.images.get()
                if item is None:
                    if self.images.closed:break
                    continue
                frame,payload=item
                if not self.budget.allow(len(payload)):self.transport_dropped+=1;continue
                if channel is None:channel=Channel(self.cfg,self.name,'frames')
                reply=channel.exchange(frame,payload)
                if tuple(reply.get('frame_key',[]))!=frame_key(frame):raise RuntimeError('Wrong offload response frame identity')
                self.sent+=1
        except Exception:
            self.errors.append(traceback.format_exc());self.stop.set()
        finally:
            if channel:channel.close()
    def run(self):
        channel=None
        try:
            detector=Detector(board=ROOT/self.cfg['board'] if self.record else None,detect_tags=not self.record);next_preview=0;next_calibration=0
            while not self.stop.is_set():
                item=self.slot.get()
                if item is None:
                    if self.slot.closed:break
                    continue
                frame,payload=item
                # Clock model remains separate from device freshness and byte integrity.
                frame['capture_ns'],host_bound=self.sync.map(frame['capture_host_ns']) if self.sync else (frame['capture_host_ns'],0)
                frame['time_sigma_ns']=float(frame['device_time_sigma_ns']+host_bound)
                frame['host_clock_bound_ns']=float(host_bound)
                frame['recording_elapsed_s']=time.monotonic()-self.started
                frame['clock_epoch']=frame['epoch']+':'+(self.sync.model.epoch if self.sync else 'rpm')
                if not self.record and not self.cfg.get('_normalize_exposure') and time.monotonic()>=next_calibration:
                    with urlopen(f'http://{self.cfg["bind"]}:{self.cfg["port"]}/calibration',timeout=5) as reply:active=json.load(reply)
                    current=active.get('intrinsic_updates',active.get('cameras',{})).get(self.name)
                    if current and (active.get('accepted') or active.get('intrinsics_accepted')):
                        if current['intrinsics']['image_size']!=self.camera['intrinsics']['image_size']:raise RuntimeError('Calibration changed camera profile')
                        self.camera.update(intrinsics=current['intrinsics'],intrinsics_id=current['intrinsics_id'])
                    next_calibration=time.monotonic()+1
                if self.record:
                    with urlopen(f'http://{self.cfg["bind"]}:{self.cfg["port"]}/session',timeout=5) as reply:self.session=json.load(reply)
                    if self.session.get('stop'):break
                mode=self.camera['mode'];fmt=self.camera.get('transfer_format','native');wireframe=frame;wirepayload=payload
                if mode in ('offload','compare') and not self.record:
                    if fmt=='gray8':
                        g=gray_pixels(frame,payload);wirepayload=g.tobytes();wireframe=dict(frame,format='gray8',stride=g.shape[1],derived_from=frame['format'])
                    elif fmt not in ('native',frame['format']):raise ValueError('Transfer format unavailable for native camera profile')
                    self.images.put((wireframe,wirepayload))
                # Calibration and previews have their own latest-selected frames.
                if (mode=='offload' or self.cfg.get('_normalize_exposure')) and not self.record:
                    if time.monotonic_ns()<next_preview:
                        self.last=time.monotonic();self.count+=1;continue
                    gray=None if frame['format']=='mjpeg' else gray_pixels(frame,payload)
                    obs=dict(schema=1,kind='observation',frame=frame,branch='preview',tags=[],board=None,decode_ms=0.,detect_ms=0.,result_ns=time.monotonic_ns())
                else:
                    obs,gray=detector.process(frame,payload,'local',self.camera['intrinsics'],self.cfg['tags'],True)
                    self.local_detected+=1
                if self.record:
                    if self.recorder is None:self.recorder=Recorder(self.out/'records',self.name,self.camera['intrinsics'],self.camera['intrinsics_id'])
                    self.recorder.process(frame,obs,gray,self.session)
                    from flir_apriltag.charuco import coverage
                    obs['recording']=dict(training=len(self.recorder.saved['training']),validation=len(self.recorder.saved['validation']),
                        coverage=coverage(self.recorder.saved['training'],frame['native_size']))
                preview=b'';now=time.monotonic_ns()
                if now>=next_preview:
                    if frame['format']=='mjpeg' and not self.record:
                        encoded=payload # Native full-resolution RGB JPEG, no source decode/re-encode.
                    else:
                        w,h=frame['size'];stride=frame['stride'];fmt=frame['format']
                        if self.record:shown=gray
                        elif fmt=='yuyv':shown=cv2.cvtColor(np.ndarray((h,w,2),np.uint8,buffer=payload,strides=(stride,2,1)),cv2.COLOR_YUV2BGR_YUY2)
                        elif fmt=='bayer_rg8':shown=cv2.cvtColor(np.ndarray((h,w),np.uint8,buffer=payload,strides=(stride,1)),cv2.COLOR_BayerRG2BGR)
                        elif fmt=='nv12':shown=cv2.cvtColor(np.frombuffer(payload,np.uint8).reshape(h*3//2,stride)[:,:w],cv2.COLOR_YUV2BGR_NV12)
                        else:shown=gray
                        width=self.camera.get('preview_width')
                        if width and shown.shape[1]>width:shown=cv2.resize(shown,(width,round(shown.shape[0]*width/shown.shape[1])))
                        ok,jpg=cv2.imencode('.jpg',shown,[cv2.IMWRITE_JPEG_QUALITY,80])
                        if not ok:raise RuntimeError('Preview encoding failed')
                        encoded=jpg.tobytes()
                    if self.budget.allow(len(encoded)):preview=encoded
                    next_preview=now+int(1e9/self.camera.get('preview_hz',2))
                # Offload mode still sends a local diagnostic observation, never a second fused result.
                if channel is None:channel=Channel(self.cfg,self.name,'observations')
                channel.exchange(obs,preview);self.count+=1;self.last=time.monotonic()
                atomic_json(self.out/(self.name+'-status.json'),dict(selected_frames=self.count,local_detected_frames=self.local_detected,captured_frames=self.captured,offloaded=self.sent,
                    last_processed_monotonic_s=self.last,
                    source_superseded=self.slot.dropped,transport_superseded=self.images.dropped,
                    budget_dropped=self.transport_dropped,elapsed_s=time.monotonic()-self.started,frame=frame,ids=[t['tag_id'] for t in obs['tags']]))
        except Exception:
            self.errors.append(traceback.format_exc());self.stop.set()
            if 'payload' in locals() and 'frame' in locals():
                (self.out/(self.name+'-failed-input.bin')).write_bytes(payload)
                atomic_json(self.out/(self.name+'-failed-input.json'),frame)
        finally:
            if self.recorder:self.recorder.close()
            if channel:channel.close()
    def publish(self,frame,payload):
        if self.errors:raise RuntimeError(self.errors[0])
        frame['serial']=self.camera['serial']
        self.captured+=1;self.capture_times.append(frame['ready_ns'])
        frame['rolling_shutter_bound_ns']=0 if self.camera['kind']=='flir' else float(self.camera.get('readout_bound_ns',1e9/self.camera['fps']))
        frame['requested_fps']=self.camera['fps'];frame['source_frames']=self.captured;frame['source_superseded']=self.slot.dropped
        frame['capture_fresh_hz']=(len(self.capture_times)-1)*1e9/(self.capture_times[-1]-self.capture_times[0]) if len(self.capture_times)>1 and self.capture_times[-1]>self.capture_times[0] else 0.
        self.slot.put((frame,payload))
    def close(self):
        self.slot.close();self.images.close();self.thread.join(8);self.transport.join(8)
        if self.thread.is_alive() or self.transport.is_alive():raise RuntimeError('Processing failed to quiesce')
        if self.errors:raise RuntimeError(self.errors[0])


def real_sense(name,cfg,out,stop,publish,barrier):
    sys.path.insert(0,str(ROOT/'standalone/realsense-fleet'))
    import pyrealsense2 as rs
    from freshness import Freshness
    camera=cfg['cameras'][name];pipe=rs.pipeline();started=False;controls=None;meter=None
    try:
        c=rs.config();c.enable_device(camera['serial']);c.disable_all_streams()
        c.enable_stream(rs.stream.color,1920,1080,rs.format.yuyv,int(camera['fps']))
        if name!='l515':c.enable_stream(rs.stream.depth,1280,720,rs.format.z16,int(camera['fps']))
        profile=pipe.start(c);started=True;dev=profile.get_device();epoch=uuid.uuid4().hex
        if camera.get('exposure'):
            from .exposure import RealSenseControls,Meter
            controls=RealSenseControls(dev,rs,camera['exposure'],out/(name+'-controls.json'))
            if cfg.get('_normalize_exposure'):
                r=controls.ranges['gain']
                meter=Meter(cfg,name,out,r['min'],r['max'],r['step'] or 1,controls.current()['gain'],lambda value:controls.set('gain',value))
        from .geometry import normalize_calibration
        cp=profile.get_stream(rs.stream.color).as_video_stream_profile();intr=cp.get_intrinsics()
        actual=normalize_calibration(dict(color=dict(width=cp.width(),height=cp.height(),fx=intr.fx,fy=intr.fy,ppx=intr.ppx,ppy=intr.ppy,model=str(intr.model),coeffs=list(intr.coeffs))))
        # Factory parameters must match the selected profile; use the pinned calibration for modified intrinsics.
        if actual['image_size']!=camera['intrinsics']['image_size']:raise RuntimeError('RealSense intrinsic/profile size mismatch')
        atomic_json(out/(name+'-active-profile.json'),dict(color=[cp.width(),cp.height(),cp.fps()],depth_enabled=name!='l515',factory_intrinsics=actual))
        guard=Freshness();model=AffineClock(max_drift=.02);previous=None;last_domain=None;warm=time.monotonic()+2;next_temp=0;temps={}
        while not stop.is_set():
            frames=pipe.wait_for_frames(5000);ready=time.monotonic_ns();color=frames.get_color_frame()
            if not color:raise RuntimeError('Missing RGB')
            n=color.get_frame_number();ts=color.get_timestamp();domain=str(color.get_frame_timestamp_domain())
            if last_domain is not None and domain!=last_domain:
                with (out/(name+'-clock-events.jsonl')).open('a') as events:events.write(json.dumps(dict(old=last_domain,new=domain,old_epoch=epoch,frame_id=n,ready_ns=ready))+'\n')
                epoch=uuid.uuid4().hex;guard=Freshness();model=AffineClock(max_drift=.02);previous=None;warm=time.monotonic()+2
            last_domain=domain
            for label,image in [('color',color)]+([('depth',frames.get_depth_frame())] if name!='l515' else []):
                if not image:raise RuntimeError('Missing enabled stream')
                v=image.profile.as_video_stream_profile();w,h=v.width(),v.height()
                if image.get_data_size()!=image.get_stride_in_bytes()*h:raise RuntimeError('Incomplete native frame')
                if time.monotonic()>=warm:guard.observe(label,dict(frame_number=image.get_frame_number(),timestamp_ms=image.get_timestamp(),timestamp_domain=str(image.get_frame_timestamp_domain())),ready)
            if time.monotonic()<warm:continue
            if n==previous:continue
            previous=n;native=dict(timestamp_ms=ts,timestamp_domain=domain)
            for key in ['sensor_timestamp','frame_timestamp','backend_timestamp','time_of_arrival','actual_exposure','gain_level']:
                option=getattr(rs.frame_metadata_value,key)
                if color.supports_frame_metadata(option):native[key]=color.get_frame_metadata(option)
            current=dict(controls.cached) if controls else None
            # These RGB UVC controls/metadata use 100us ticks, not microseconds.
            exposure=native['actual_exposure']*100 if 'actual_exposure' in native else current['exposure_us'] if current else float(dev.first_color_sensor().get_option(rs.option.exposure))*100
            native['exposure_us_source']='metadata_100us' if 'actual_exposure' in native else 'sensor_control_readback'
            native['exposure_tick_us']=100
            if current:native['hardware_controls']=current
            stamp=int(ts*1e6)
            if domain.endswith('global_time'):
                # The stream's global timestamp is already mapped to host time.
                # Keep sensor metadata, but never subtract an unvalidated RGB
                # sensor/frame offset (one D415 reported a constant -1.166s).
                rt0=time.time_ns();mono=time.monotonic_ns();rt1=time.time_ns()
                capture=mono+int(ts*1e6-(rt0+rt1)/2)
                sigma=5e6+(rt1-rt0)/2+1e9/camera['fps']
                native['timestamp_model']='sdk_global_frame_time_exposure_offset_unverified'
            else:
                model.add(stamp,ready,50e6);capture,sigma=model.map(stamp)
                native['timestamp_model']='device_to_host_receipt_fit_exposure_offset_unverified'
            if ready>=next_temp:
                for sensor in dev.query_sensors():
                    for option in sensor.get_supported_options():
                        if 'temperature' in str(option):
                            value=float(sensor.get_option(option))
                            if np.isfinite(value) and value> -100:temps[str(option)]=value
                if any(t>=80 for t in temps.values()):raise RuntimeError('Camera>=80C')
                next_temp=ready+1_000_000_000
            raw=np.asanyarray(color.get_data()).view(np.uint8).reshape(1080,color.get_stride_in_bytes()).tobytes()
            f=envelope(name,epoch,n,[1920,1080],'yuyv',color.get_stride_in_bytes(),ready,
                calibration_id=camera['intrinsics_id'],native=native,exposure_us=exposure,
                capture_host_ns=max(0,int(capture)),device_time_sigma_ns=float(sigma+exposure*1000/np.sqrt(12)),temperature_c=max(temps.values(),default=None))
            if meter:f['photometry']=meter.process(f,raw,current)
            publish(f,raw)
    finally:
        try:barrier.wait(10)
        except threading.BrokenBarrierError:pass
        try:
            if meter:meter.close()
            if controls:controls.restore()
        finally:
            if started:pipe.stop()


def kinect(name,cfg,out,stop,publish,barrier):
    sys.path.insert(0,str(ROOT/'standalone/azure-kinect-fleet'))
    from device import Device
    camera=cfg['cameras'][name];dev=None;meter=None;current=None
    lifecycle=[]
    def event(kind):
        lifecycle.append(dict(event=kind,monotonic_ns=time.monotonic_ns()))
        atomic_json(out/(name+'-lifecycle.json'),lifecycle)
    try:
        dev=Device(camera['serial'],camera.get('sdk_index',0 if name=='kinect-1' else 1))
        barrier['startup'].wait(10) # All identities open before either starts capture.
        color_mode=camera.get('color','2160p');native_format=camera.get('capture_format','mjpg')
        if camera.get('exposure'):
            exposure=camera['exposure'];atomic_json(out/(name+'-controls-before.json'),dev.original_controls)
            dev.control(0,1,int(exposure['exposure_us']));dev.control(8,1,int(exposure['gain']))
            def read_controls():
                values=dev.query('controls')
                return dict(exposure_us=values[0]['value'],gain=values[8]['value'],gain_unit='K4A',auto_exposure=values[0]['mode']==0)
            current=read_controls();atomic_json(out/(name+'-controls-applied.json'),current)
            if cfg.get('_normalize_exposure'):
                from .exposure import Meter
                limits=dev.query('controls')[8]
                def apply_gain(value):
                    dev.control(8,1,int(value));current.update(read_controls())
                meter=Meter(cfg,name,out,limits['min'],limits['max'],limits['step'],current['gain'],apply_gain)
        # Match the proven paired wrapper: establish manual UVC controls before
        # color streaming starts, not while its first RGB buffers are in flight.
        factory=dev.start(dict(color=color_mode,depth='off',fps=int(camera['fps']),imu=True),color_format=native_format)
        event('sdk_started')
        if current:
            after_start=read_controls()
            if after_start['auto_exposure'] or after_start['gain']!=current['gain']:
                raise RuntimeError('Kinect manual controls changed at SDK startup')
            current=after_start;atomic_json(out/(name+'-controls-after-start.json'),current)
        if normalize_calibration(factory)['image_size']!=camera['intrinsics']['image_size']:raise RuntimeError('Kinect profile needs matching factory intrinsics')
        atomic_json(out/(name+'-factory.json'),factory);epoch=uuid.uuid4().hex;mapping=AffineClock(max_drift=.02);last=None;fresh=time.monotonic()
        if 'started' in barrier:barrier['started'].wait(20)
        event('reader_started_after_peer_start')
        temperature=None;temperature_seen=time.monotonic();temperature_started=temperature_seen
        while not stop.is_set():
            image=dev.read()
            if image is None:
                if time.monotonic()-fresh>5:raise RuntimeError('Kinect missing5s')
                continue
            m=image['meta'];stamp=m['device_timestamps_us'][0]*1000;ready=m['received_monotonic_ns']
            if current:m['hardware_controls']=dict(current)
            if last is not None and stamp<=last:raise RuntimeError('Kinect timestamp reversed')
            last=stamp;fresh=time.monotonic();sample=m['temperature_c']
            if sample is None:sample=image['imu'].get('temperature_c')
            if sample is not None:
                if not np.isfinite(sample) or sample>=80:raise RuntimeError(f'Kinect invalid/high temperature: {sample!r} C, cutoff80C')
                temperature=float(sample);temperature_seen=fresh
            # Color-only captures have no temperature; IMU samples can be drained
            # before the next buffered color image. Keep their age explicit.
            if temperature is None:
                if fresh-temperature_started>5:raise RuntimeError('Kinect temperature unavailable for5s during startup')
                continue
            if fresh-temperature_seen>5:raise RuntimeError('Kinect temperature unavailable for5s')
            m['temperature_sample_age_s']=fresh-temperature_seen
            mapping.add(stamp,m['system_timestamps_ns'][0],100e6);capture,bound=mapping.map(stamp)
            m['timestamp_model']='device_to_host_completed_receipt_fit_exposure_delay_unverified'
            f=envelope(name,epoch,stamp,m['sizes'][0],{'mjpg':'mjpeg','nv12':'nv12','yuy2':'yuyv'}[native_format],m['strides'][0],ready,calibration_id=camera['intrinsics_id'],
                native=m,exposure_us=m['exposure_us'],capture_host_ns=capture,device_time_sigma_ns=bound,
                temperature_c=temperature)
            if meter:f['photometry']=meter.process(f,image['color_buffer'],current)
            publish(f,image['color_buffer'])
    except Exception:
        stop.set()
        raise
    finally:
        # All readers quiesce before any Kinect SDK close.
        event('reader_quiescent')
        if 'quiescent' in barrier:
            barrier['quiescent'][barrier['slot']]=1
            if not barrier['release'].wait(25):
                stop.set();raise RuntimeError('Kinect group did not authorize coordinated SDK close')
            event('group_close_permitted')
        else:
            try:barrier['close'].wait(10)
            except threading.BrokenBarrierError:pass
        if meter:meter.close()
        if dev:event('sdk_close_begin');dev.close();event('sdk_close_end')


def flirs(names,cfg,out,stop,processors,seconds=1200):
    from flir_apriltag.stereo_ptp import NativeStereoCapture
    default_exposure=next((c['exposure']['exposure_us'] for c in cfg['cameras'].values() if c['kind']=='flir' and c.get('exposure')),20000)
    settings={n:cfg['cameras'].get(n,{}).get('exposure',dict(exposure_us=default_exposure)) for n in ['flir-5mp','flir-12mp']}
    exposures={v.get('exposure_us',20000) for v in settings.values()}
    if len(exposures)!=1:raise ValueError('Scheduled FLIR pair requires one common exposure')
    rates={c['fps'] for c in cfg['cameras'].values() if c['kind']=='flir'}
    if len(rates)!=1:raise ValueError('Scheduled FLIR pair requires one common frame rate')
    capture=NativeStereoCapture(ROOT,out/'flir-native',seconds,stop,fps=rates.pop(),exposure_us=exposures.pop(),
        gain5_db=settings['flir-5mp'].get('gain',0),gain12_db=settings['flir-12mp'].get('gain',0),live_gain=bool(cfg.get('_normalize_exposure')),
        defer_host_restore=bool(cfg.get('_fleet_controller_host_restore')))
    meters={}
    try:
        capture.start();after=-1;epoch=uuid.uuid4().hex;mapping=AffineClock()
        if cfg.get('_normalize_exposure'):
            from .exposure import Meter
            for name in names:
                path=out/'flir-native/native'/(cfg['cameras'][name]['serial']+'-gain.txt')
                def apply(value,path=path):
                    temporary=path.with_suffix('.tmp');temporary.write_text(str(value)+'\n');temporary.replace(path)
                meters[name]=Meter(cfg,name,out,0,24,.05,settings[name].get('gain',0),apply)
        while not stop.is_set():
            pair,_=capture.latest(after,max_age=.5)
            if not pair:stop.wait(.005);continue
            after=pair[0]['schedule_index']
            clocks=out/'flir-native/native/clocks.tsv'
            if clocks.exists():
                rows=clocks.read_text().splitlines()
                mapping=AffineClock()
                for line in rows:
                    fields=line.split('\t')
                    if fields[0]=='clock':mapping.add(int(fields[4]),(int(fields[2])+int(fields[3]))//2,(int(fields[3])-int(fields[2]))/2)
            for im in pair:
                name='flir-5mp' if im['serial']=='19476401' else 'flir-12mp'
                if name not in names:continue
                camera=cfg['cameras'][name];stamp=im['device_timestamp_ns']
                midpoint=im['scheduled_timestamp_ns']+100_000+int(im['exposure_us']*500)
                t,b=mapping.map(midpoint)
                f=envelope(name,epoch,int(im['frame_id']),camera['intrinsics']['image_size'],'bayer_rg8',camera['intrinsics']['image_size'][0],
                    int(im['monotonic_s']*1e9),calibration_id=camera['intrinsics_id'],native=dict(device_timestamp_ns=stamp,scheduled_timestamp_ns=im['scheduled_timestamp_ns'],timestamp_model='scheduled_exposure_midpoint',trigger_delay_us=100,identity_source=im.get('identity_source','transport_header')),
                    exposure_us=im['exposure_us'],capture_host_ns=t,device_time_sigma_ns=b+1_000_000,temperature_c=im['temperature_c'])
                current=dict(exposure_us=im['exposure_us'],gain=im['gain_db'],gain_unit='dB',auto_exposure=False)
                f['native']['hardware_controls']=current
                payload=memoryview(im['raw']).cast('B')
                if name in meters:f['photometry']=meters[name].process(f,payload,current)
                processors[name].publish(f,payload)
    finally:
        for meter in meters.values():meter.close()
        capture.close()
        if capture.state.get('errors'):raise RuntimeError(str(capture.state['errors']))


def run_source(cfg,host,out,seconds=1200,record=False,cameras=None):
    if host=='cs0':
        from .kinect_group import run_group
        return run_group(cfg,out,seconds,record,cameras)
    out=Path(out);provenance(out,dict(host=host,seconds=seconds,record=record,cameras=cameras,configuration=cfg));stop=threading.Event();errors=[]
    names=[n for n,c in cfg['cameras'].items() if c['host']==host and (cameras is None or n in cameras)]
    if not names:raise ValueError('No selected host cameras')
    sync=HostSync(cfg['bind'],cfg['clock_port'],out/'clock-exchanges.jsonl') if host!='rpm' else None
    if sync:sync.start()
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda *_:stop.set())
    budget=Budget(cfg['hosts'][host]['budget_mbps']);stack=ExitStack();processors={};threads=[]
    def guarded(fn,*args):
        try:fn(*args)
        except Exception:errors.append(traceback.format_exc());stop.set()
    try:
        enforce_cpu_temperature(cfg,'Source preflight')
        if host=='cs0':
            for name in names:
                lock=stack.enter_context(open('/tmp/azure-kinect-'+cfg['cameras'][name]['serial']+'.lock','a'));fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            # Unselected attached Kinect owners must also be absent before SDK group teardown.
            for serial in ['000249614612','000164314712']:
                if serial not in [cfg['cameras'][n]['serial'] for n in names]:
                    lock=stack.enter_context(open('/tmp/azure-kinect-'+serial+'.lock','a'));fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if host=='cs1':
            sys.path.insert(0,str(ROOT/'standalone/realsense-fleet'));from device_access import access
            stack.enter_context(access([cfg['cameras'][n]['serial'] for n in names],out,
                {cfg['cameras'][n]['serial']:cfg['cameras'][n]['usb_serial'] for n in names}))
        for n in names:processors[n]=Processor(cfg,n,out,stop,sync,budget,record)
        if host=='rpm':
            threads=[threading.Thread(target=guarded,args=(flirs,names,cfg,out,stop,processors,seconds))]
        else:
            barrier={'startup':threading.Barrier(len(names)),'close':threading.Barrier(len(names))} if host=='cs0' else threading.Barrier(len(names))
            target=kinect if host=='cs0' else real_sense
            threads=[threading.Thread(target=guarded,args=(target,n,cfg,out,stop,processors[n].publish,barrier)) for n in names]
        for t in threads:t.start()
        begin=time.monotonic()
        while not stop.wait(.5) and time.monotonic()-begin<seconds:
            enforce_cpu_temperature(cfg,'Source runtime')
            if any(not t.is_alive() for t in threads):raise RuntimeError('Acquisition worker exited')
            for p in processors.values():
                if time.monotonic()-p.last>(90 if host=='rpm' and p.count==0 else 20 if p.count==0 else 5):
                    raise RuntimeError('No processing startup/freshness')
    except Exception:errors.append(traceback.format_exc())
    finally:
        stop.set()
        for t in threads:t.join(35)
        for t in threads:
            if t.is_alive():errors.append('Acquisition thread did not stop; process requires operator attention')
        if host=='cs0' and not any(t.is_alive() for t in threads):
            # Controls-only audit after every reader and SDK owner has closed.
            try:
                from device import Device
                for name in names:
                    before_path=out/(name+'-controls-before.json')
                    if not before_path.exists():continue
                    before=json.loads(before_path.read_text());camera=cfg['cameras'][name]
                    device=Device(camera['serial'],camera.get('sdk_index',0 if name=='kinect-1' else 1))
                    try:after=device.query('controls')
                    finally:device.close()
                    differences=[b['name'] for b,a in zip(before,after) if b['supported'] and
                        (b['mode']!=a['mode'] or (b['mode']==1 and b['value']!=a['value']))]
                    atomic_json(out/(name+'-controls-restored.json'),dict(restored=not differences,differences=differences,before=before,after=after))
                    if differences:raise RuntimeError('Kinect control restoration differs: '+str(differences))
            except Exception:errors.append(traceback.format_exc())
        for p in processors.values():
            try:p.close()
            except Exception:errors.append(traceback.format_exc())
        try:stack.close()
        except Exception:errors.append(traceback.format_exc())
        if sync:sync.close()
        atomic_json(out/'completion.json',dict(state='failed' if errors else 'complete',errors=errors,cameras=names,automatic_retry=False))
    if errors:raise RuntimeError('\n'.join(errors))
