"""Direct camera owners on CS1; no RPM API, credentials or code imports."""
from contextlib import ExitStack
import fcntl
import json
import math
import socket
import struct
import sys
import threading
import time
from pathlib import Path
import cv2
import numpy as np

# Aravis's GenICam DOM parser uses shared SAX state during device construction.
# Concurrent GvDevice.new calls can corrupt both trees and crash the process.
# Serialize startup only; each camera keeps its own independent capture thread.
_ARAVIS_OPEN_LOCK = threading.Lock()


def write_json(path, data):
    path=Path(path);tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(data,indent=2)+'\n');tmp.replace(path)


def lock_file(path,stack):
    f=stack.enter_context(open(path,'a'));fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)


def import_aravis():
    # GI is provided by CS1's existing Python3.10 system package. Never replace
    # the project's locked NumPy/OpenCV with system imports.
    if '/usr/lib/python3/dist-packages' not in sys.path:sys.path.append('/usr/lib/python3/dist-packages')
    import gi
    gi.require_version('Aravis','0.8')
    from gi.repository import Aravis,Gio
    return Aravis,Gio


def bootstrap_control(address,interface):
    """Read-only GVCP ownership check, before any SDK control constructor."""
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((interface,0));sock.settimeout(2)
        sock.sendto(struct.pack('!BBHHHI',0x42,1,0x80,4,701,0xa00),(address,3956))
        data,peer=sock.recvfrom(1024)
    if len(data)!=12 or peer[0]!=address:raise RuntimeError('Invalid ownership reply')
    status,ack,length,ident,value=struct.unpack('!HHHHI',data)
    if (status,ack,length,ident)!=(0,0x81,4,701):raise RuntimeError('Invalid ownership acknowledgement')
    if value:raise RuntimeError('Camera already controlled; no takeover attempted')


class Flir:
    FEATURES={
        'string':['TriggerMode','AcquisitionMode','ExposureAuto','GainAuto','PixelFormat','ImageCompressionMode'],
        'float':['ExposureTime','Gain','AcquisitionFrameRate'],
        'boolean':['IspEnable','AcquisitionFrameRateEnable','ChunkModeActive'],
        'integer':['GevSCPSPacketSize','GevSCPD'],
    }
    def __init__(self,name,cfg,interface,expected_size,out):
        self.name=name;self.cfg=cfg;self.interface=interface;self.size=expected_size;self.out=Path(out)
        self.stack=ExitStack();self.camera=None;self.stream=None;self.original=None;self.last_id=None;self.last_stamp=None
        self.started=False;self.temperature=None;self.next_temp=0;self.bad=0;self.bad_streak=0;self.skipped=0
    def settings(self):
        result={key:getattr(self.camera,'get_'+typ)(key) for typ,keys in self.FEATURES.items() for key in keys}
        result['region']=list(self.camera.get_region());return result
    def open(self):
        with _ARAVIS_OPEN_LOCK:
            self._open()

    def _open(self):
        lock_file('/tmp/flir-roi-sweep-'+self.cfg['serial']+'.lock',self.stack)
        # Probing does not discover or change addresses; only configured10.0 IPs.
        bootstrap_control(self.cfg['address'],self.interface)
        A,Gio=import_aravis();self.A=A
        dev=A.GvDevice.new(Gio.InetAddress.new_from_string(self.interface),Gio.InetAddress.new_from_string(self.cfg['address']))
        self.camera=A.Camera.new_with_device(dev);c=self.camera
        if c.get_device_serial_number()!=self.cfg['serial']:raise RuntimeError('Camera serial mismatch')
        if not dev.is_controller() or c.get_integer('TLParamsLocked')!=0:raise RuntimeError('Camera is owned/active; no takeover')
        if c.get_string('TriggerSelector')!='FrameStart':raise RuntimeError('Unexpected trigger selector; leaving camera unchanged')
        for feature in ['BinningHorizontal','BinningVertical','DecimationHorizontal','DecimationVertical']:
            if c.get_integer(feature)!=1:raise RuntimeError('Native-pixel calibration requires '+feature+'=1')
        self.original=self.settings();write_json(self.out/(self.name+'-before.json'),self.original)
        c.set_string('TriggerMode','Off');c.set_string('AcquisitionMode','Continuous')
        c.set_string('ExposureAuto','Off');c.set_string('GainAuto','Off')
        exposure=self.cfg.get('exposure',{});c.set_float('ExposureTime',exposure.get('exposure_us',20000));c.set_float('Gain',exposure.get('gain',0))
        c.set_boolean('IspEnable',False);c.set_string('ImageCompressionMode','Off');c.set_string('PixelFormat','BayerRG8')
        c.set_boolean('ChunkModeActive',False);c.set_region(0,0,*self.size)
        # Standard Ethernet MTU; no jumbo/privileged NIC settings needed on CS1.
        c.gv_set_packet_size(1400);c.set_integer('GevSCPD',40000)
        c.set_boolean('AcquisitionFrameRateEnable',True);c.set_float('AcquisitionFrameRate',self.cfg['fps'])
        if list(c.get_region())!=[0,0,*self.size] or c.get_string('PixelFormat')!='BayerRG8':raise RuntimeError('FLIR profile readback mismatch')
        write_json(self.out/(self.name+'-applied.json'),self.settings())
        self.stream=c.create_stream(None,None)
        for _ in range(8):self.stream.push_buffer(A.Buffer.new_allocate(c.get_payload()))
        c.start_acquisition();self.started=True
    def read(self):
        now=time.monotonic()
        if now>=self.next_temp:
            self.temperature=float(self.camera.get_float('DeviceTemperature'));self.next_temp=now+1
            if not math.isfinite(self.temperature) or self.temperature>=80:raise RuntimeError('Camera internal temperature invalid or >=80C')
        b=self.stream.timeout_pop_buffer(200000)
        if b is None:return None
        # One latest buffer, no processing queue on the capture owner.
        while True:
            newer=self.stream.try_pop_buffer()
            if newer is None:break
            self.stream.push_buffer(b);self.skipped+=1;b=newer
        try:
            received_ns=time.monotonic_ns()
            if b.get_status()!=self.A.BufferStatus.SUCCESS:
                self.bad+=1;self.bad_streak+=1
                if self.bad_streak>4:raise RuntimeError('Repeated incomplete FLIR images; no partial pixels accepted')
                return None
            w,h=b.get_image_width(),b.get_image_height();raw=b.get_data()
            if [w,h]!=self.size or len(raw)!=w*h:raise RuntimeError('FLIR native geometry/payload mismatch')
            ident=int(b.get_frame_id());stamp=int(b.get_timestamp())
            if self.last_id is not None:
                if stamp<=self.last_stamp:raise RuntimeError('FLIR timestamp reversed/repeated')
                if ident==self.last_id:raise RuntimeError('FLIR frame identity repeated')
                # Aravis may expose the16-bit transport block ID. A genuine
                # boundary wrap must still have an increasing sensor timestamp.
                if ident<self.last_id and not (self.last_id>65000 and ident<1000):raise RuntimeError('FLIR frame ID reversed')
            self.last_id=ident;self.last_stamp=stamp;self.bad_streak=0
            image=np.frombuffer(raw,np.uint8).reshape(h,w).copy()
            gray=cv2.cvtColor(image,cv2.COLOR_BayerRGGB2GRAY)
            color=cv2.cvtColor(image,cv2.COLOR_BayerRGGB2BGR)
            return gray,color,dict(frame_id=ident,device_timestamp_ns=stamp,timestamp_domain='FLIR device clock; cross-camera exposure alignment unvalidated',received_ns=received_ns,temperature_c=self.temperature,native_format='BayerRG8',native_size=[w,h],payload_bytes=len(raw),exposure_us=float(self.camera.get_float('ExposureTime')),invalid_frames=self.bad,superseded_frames=self.skipped)
        finally:self.stream.push_buffer(b)
    def close(self):
        errors=[];c=self.camera
        if c is not None and self.original is not None:
            def attempt(label,fn):
                try:fn()
                except Exception as e:errors.append(label+': '+str(e))
            if self.started:attempt('stop',c.stop_acquisition)
            self.stream=None;d=self.original
            attempt('trigger off',lambda:c.set_string('TriggerMode','Off'))
            attempt('region',lambda:c.set_region(*d['region']))
            # Explicit order preserves hidden manual controls before auto modes.
            for k in ['ExposureAuto','GainAuto']:attempt(k,lambda k=k:c.set_string(k,'Off'))
            # Restore transport/exposure limits before an enabled saved rate.
            # With rate control disabled, AcquisitionFrameRate is a derived
            # maximum, not a writable setting to restore.
            for typ in ['string','boolean','integer','float']:
                keys=self.FEATURES[typ]
                for key in keys:
                    if key in ['TriggerMode','GainAuto','ExposureAuto','AcquisitionFrameRateEnable','AcquisitionFrameRate']:continue
                    attempt(key,lambda typ=typ,key=key:getattr(c,'set_'+typ)(key,d[key]))
            if d['AcquisitionFrameRateEnable']:
                attempt('rate enable',lambda:c.set_boolean('AcquisitionFrameRateEnable',True))
                attempt('AcquisitionFrameRate',lambda:c.set_float('AcquisitionFrameRate',d['AcquisitionFrameRate']))
            for key,typ in [('AcquisitionFrameRateEnable','boolean'),('GainAuto','string'),('ExposureAuto','string'),('TriggerMode','string')]:
                attempt(key,lambda key=key,typ=typ:getattr(c,'set_'+typ)(key,d[key]))
            try:
                after=self.settings();different=[k for k in d if not (math.isclose(d[k],after[k],rel_tol=1e-5,abs_tol=1e-3) if isinstance(d[k],float) else d[k]==after[k])]
                if different:errors.append('Readback differs: '+','.join(different))
                write_json(self.out/(self.name+'-restored.json'),dict(restored=not errors,errors=errors,settings=after))
            except Exception as e:errors.append('Restoration readback: '+str(e))
        self.stream=None;self.camera=None;self.stack.close()
        if errors:raise RuntimeError('; '.join(errors))


class RealSense:
    def __init__(self,name,cfg,out):self.name=name;self.cfg=cfg;self.out=Path(out);self.pipe=None;self.stack=ExitStack();self.previous=None;self.previous_stamp=None;self.temperature=None;self.next_temp=0
    def _update_temperature(self):
        values={};errors=[]
        # D400 depth-module options may be advertised but unreadable while only
        # RGB is streaming. Keep those capability errors distinct from pixels,
        # device enumeration failures and real measured over-temperature.
        for index,sensor in enumerate(self.profile.get_device().query_sensors()):
            for option in sensor.get_supported_options():
                if 'temperature' not in str(option):continue
                key=f'{index}:{option}'
                try:value=float(sensor.get_option(option))
                except RuntimeError as exc:
                    errors.append(dict(option=key,error=str(exc)));continue
                if math.isfinite(value) and value> -100:values[key]=value
                else:errors.append(dict(option=key,error='Invalid temperature reading'))
        self.temperature=max(values.values()) if values else None
        self.temperature_readings=values;self.temperature_errors=errors
        self.temperature_required=bool(self.cfg.get('temperature_required',True))
        self.temperature_status=('measured' if values else
                                 'unavailable_required' if self.temperature_required else 'unavailable_optional')
        self.next_temp=time.monotonic()+1
        if self.temperature is not None and self.temperature>=80:
            self.temperature_status='over_temperature'
            raise RuntimeError(self.name+' internal temperature >=80C')
        if not values and self.temperature_required:
            raise RuntimeError(self.name+' required temperature telemetry unavailable')
    def open(self):
        from device_access import access
        import pyrealsense2 as rs
        self.out=self.out/self.name;self.out.mkdir(exist_ok=True)
        self.rs=rs
        self.stack.enter_context(access([self.cfg['serial']],self.out,{self.cfg['serial']:self.cfg['usb_serial']}))
        self.pipe=rs.pipeline();config=rs.config();config.enable_device(self.cfg['serial']);config.enable_stream(rs.stream.color,1920,1080,rs.format.yuyv,int(self.cfg['fps']))
        config.disable_all_streams();config.enable_stream(rs.stream.color,1920,1080,rs.format.yuyv,int(self.cfg['fps']))
        self.profile=self.pipe.start(config);self.started=True;self.controls=None
        cp=self.profile.get_stream(rs.stream.color).as_video_stream_profile()
        if [cp.width(),cp.height()]!=[1920,1080]:raise RuntimeError('L515 profile mismatch')
        from rs_controls import RealSenseControls
        if self.cfg.get('exposure'):self.controls=RealSenseControls(self.profile.get_device(),rs,self.cfg['exposure'],self.out/(self.name+'-controls.json'))
        self.started_at=time.monotonic();self.epoch=__import__('uuid').uuid4().hex;self.domain=None
    def read(self):
        rs=self.rs;frames=self.pipe.wait_for_frames(5000);f=frames.get_color_frame()
        received_ns=time.monotonic_ns()
        if not f:raise RuntimeError('L515 missing enabled RGB frame')
        ident=f.get_frame_number();stamp=f.get_timestamp();domain=str(f.get_frame_timestamp_domain())
        if self.domain is not None and domain!=self.domain:
            self.previous=None;self.previous_stamp=None;self.epoch=__import__('uuid').uuid4().hex
        self.domain=domain
        if self.previous==ident:return None
        if self.previous is not None and (ident<self.previous or stamp<=self.previous_stamp):raise RuntimeError('L515 identity/timestamp reversed')
        self.previous=ident;self.previous_stamp=stamp
        w,h=f.get_width(),f.get_height();stride=f.get_stride_in_bytes()
        if (w,h)!=(1920,1080) or stride<w*2 or f.get_data_size()!=stride*h:raise RuntimeError('L515 incomplete native RGB frame')
        raw=np.asanyarray(f.get_data()).view(np.uint8).reshape(h,stride)
        gray=raw[:,:w*2:2].copy();packed=raw[:,:w*2].reshape(h,w,2)
        color=cv2.cvtColor(packed,cv2.COLOR_YUV2BGR_YUY2)
        if time.monotonic()>=self.next_temp:
            self._update_temperature()
        exposure=None
        if f.supports_frame_metadata(rs.frame_metadata_value.actual_exposure):exposure=f.get_frame_metadata(rs.frame_metadata_value.actual_exposure)*100
        return gray,color,dict(epoch=self.epoch,frame_id=ident,device_timestamp_ms=stamp,timestamp_domain=domain,received_ns=received_ns,temperature_c=self.temperature,temperature_status=self.temperature_status,temperature_required=self.temperature_required,temperature_errors=self.temperature_errors,temperature_readings_c=self.temperature_readings,native_format='YUYV',native_size=[w,h],payload_bytes=f.get_data_size(),exposure_us=exposure,depth_enabled=False)
    def close(self):
        try:
            try:
                if getattr(self,'controls',None):self.controls.restore()
            finally:
                if self.pipe is not None and getattr(self,'started',False):self.pipe.stop()
        finally:self.pipe=None;self.stack.close()
