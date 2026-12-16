"""Azure Kinect Sensor SDK 1.4.2 adapter. All device calls belong to one owner thread."""
import ctypes as C
import json
import math
from pathlib import Path
import time
import numpy as np

ROOT = Path(__file__).resolve().parent
SERIAL = '000249614612'
COLOR = {'720p': 1, '1080p': 2, '1440p': 3, '1536p': 4, '2160p': 5, '3072p': 6}
DEPTH = {'off': 0, 'nfov_binned': 1, 'nfov': 2, 'wfov_binned': 3, 'wfov': 4, 'passive_ir': 5}
COLOR_SIZES = {'720p': [1280,720], '1080p': [1920,1080], '1440p': [2560,1440], '1536p': [2048,1536], '2160p': [3840,2160], '3072p': [4096,3072]}
DEPTH_SIZES = {'off': [0,0], 'nfov_binned': [320,288], 'nfov': [640,576], 'wfov_binned': [512,512], 'wfov': [1024,1024], 'passive_ir': [1024,1024]}
COLOR_FORMAT = {'mjpg': 0, 'nv12': 1, 'yuy2': 2}
DEFAULT = {'color': '720p', 'depth': 'nfov', 'fps': 30, 'imu': True}

class Frame(C.Structure):
    _fields_ = [('data', C.c_void_p*3), ('bytes', C.c_uint64*3), ('device_us', C.c_uint64*3), ('system_ns', C.c_uint64*3),
                ('width', C.c_int32*3), ('height', C.c_int32*3), ('stride', C.c_int32*3), ('format', C.c_int32*3),
                ('temperature_c', C.c_float), ('exposure_us', C.c_uint64), ('white_balance', C.c_uint32), ('iso', C.c_uint32)]


def validate_config(config):
    if set(config) != set(DEFAULT): raise ValueError('Expected color, depth, fps, imu')
    if config['color'] not in COLOR or config['depth'] not in DEPTH or config['fps'] not in (5,15,30) or type(config['imu']) is not bool:
        raise ValueError('Unsupported stream configuration')
    if config['fps'] == 30 and (config['color'] == '3072p' or config['depth'] == 'wfov'):
        raise ValueError('3072p color and unbinned WFOV depth support at most 15 FPS')
    return dict(config)


def capabilities(serial=SERIAL):
    return {'model': 'Microsoft Azure Kinect DK', 'serial': serial, 'sdk': '1.4.2',
            'color_modes': {k: {'size': v, 'fps': [5,15] if k=='3072p' else [5,15,30]} for k,v in COLOR_SIZES.items()},
            'depth_modes': {k: {'size': v, 'fps': [5,15] if k=='wfov' else [5,15,30], 'metric_depth': k not in ('off','passive_ir')} for k,v in DEPTH_SIZES.items()},
            'stream_format': {'color': 'native MJPEG', 'depth': 'uint16 millimetres; 0 invalid', 'ir': 'uint16 intensity'},
            'factory_calibration': True, 'hardware_roi': False, 'ptp': False, 'arbitrary_trigger': False,
            'sync': 'internal synchronized RGB/depth; standalone wired-sync configuration',
            'optional_sdk_sync': ['standalone','master','subordinate','depth_delay_off_color_usec','subordinate_delay_off_master_usec'],
            'fleet_extrinsics': None, 'point_cloud_frame': 'Kinect depth optical (metres)',
            'api_inventory': '/api-inventory.json', 'protocol': 'HTTP same-origin controls, MJPEG previews, raw snapshot exports'}


class NativeColorIntegrityError(RuntimeError):
    def __init__(self, info, buffer):
        super().__init__('Invalid native color stride/size: '+json.dumps(info))
        self.frame_diagnostics=info
        self.frame_buffer=buffer


class Device:
    def __init__(self, serial=SERIAL, index=0):
        self.lib = C.CDLL(str(ROOT/'build/libfleet_k4a.so'))
        signatures = {
            'fk_count': (C.c_uint32, []), 'fk_frame_size': (C.c_size_t, []), 'fk_error': (C.c_char_p, []),
            'fk_open': (C.c_void_p, [C.c_char_p]), 'fk_open_index': (C.c_void_p, [C.c_uint32,C.c_char_p]), 'fk_close': (C.c_int, [C.c_void_p]),
            'fk_start': (C.c_int, [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_int]),
            'fk_start_format': (C.c_int, [C.c_void_p, C.c_int, C.c_int, C.c_int, C.c_int, C.c_int]),
            'fk_capture': (C.c_int, [C.c_void_p, C.POINTER(Frame), C.c_int]), 'fk_release': (None, [C.c_void_p]),
            'fk_control': (C.c_int, [C.c_void_p,C.c_int,C.c_int,C.c_int]),
            'fk_pointcloud': (C.c_int, [C.c_void_p,C.c_void_p,C.c_size_t]),
            'fk_depth_to_color': (C.c_int, [C.c_void_p,C.c_void_p,C.c_size_t]),
            'fk_unproject': (C.c_int,[C.c_void_p,C.c_float,C.c_float,C.c_float,C.POINTER(C.c_float)])}
        for name in ('info','controls','calibration','raw_calibration','imu'):
            signatures['fk_'+name] = (C.c_char_p, [C.c_void_p])
        for name,(result,args) in signatures.items():
            fn=getattr(self.lib,name); fn.restype=result; fn.argtypes=args
        if self.lib.fk_frame_size()!=C.sizeof(Frame): raise RuntimeError('Native frame ABI mismatch')
        if type(index) is not int or not 0<=index<self.lib.fk_count(): raise RuntimeError('Requested Kinect index is not available')
        self.handle=self.lib.fk_open_index(index,serial.encode()); self.config=None; self.color_format='mjpg'
        if not self.handle: raise RuntimeError(self.error())
        self.info=self.query('info'); self.original_controls=self.query('controls')

    def error(self): return self.lib.fk_error().decode(errors='replace')
    def query(self,name):
        value=getattr(self.lib,'fk_'+name)(self.handle)
        if value is None: raise RuntimeError(self.error())
        return json.loads(value)
    def start(self,config, *, color_format='mjpg'):
        config=validate_config(config)
        if color_format not in COLOR_FORMAT or (color_format!='mjpg' and config['color']!='720p'):
            raise ValueError('Native NV12/YUY2 require 720p; other modes use MJPEG')
        if self.lib.fk_start_format(self.handle,COLOR[config['color']],DEPTH[config['depth']],config['fps'],int(config['imu']),COLOR_FORMAT[color_format]): raise RuntimeError(self.error())
        self.config=config; self.color_format=color_format
        return self.query('calibration')
    def control(self,command,mode,value):
        if type(command) is not int or type(mode) is not int or type(value) is not int: raise ValueError('Integer command/mode/value required')
        caps=self.query('controls')
        if not 0<=command<len(caps): raise ValueError('Unknown command')
        c=caps[command]
        if not c['supported'] or mode not in (0,1) or (mode==0 and not c['supports_auto']): raise ValueError('Unsupported control or mode')
        if mode==1 and not c['min']<=value<=c['max']: raise ValueError('Control value outside device-reported limits')
        if command!=0 and mode==1 and c['step']>1 and (value-c['min'])%c['step']: raise ValueError('Control value does not match the reported step')
        if self.lib.fk_control(self.handle,command,mode,value): raise RuntimeError(self.error())
        return self.query('controls')
    def read(self, *, pointcloud=False, aligned=False, timeout_ms=500):
        if type(timeout_ms) is not int or not 0<=timeout_ms<=5000:raise ValueError('Invalid capture timeout')
        f=Frame(); result=self.lib.fk_capture(self.handle,C.byref(f),timeout_ms)
        if result==2: return None
        if result: raise RuntimeError('SDK capture failed')
        received=time.monotonic_ns()
        try:
            arrays=[]
            for i in range(3):
                if not f.data[i]: arrays.append(None); continue
                if f.bytes[i]>100_000_000 or min(f.width[i],f.height[i])<=0: raise RuntimeError('Invalid SDK image geometry')
                blob=C.string_at(f.data[i],f.bytes[i])
                if i==0:
                    if f.format[i]!=COLOR_FORMAT[self.color_format]: raise RuntimeError('Unexpected native color format')
                    if self.color_format=='mjpg':
                        if not blob.startswith(b'\xff\xd8'):
                            raise NativeColorIntegrityError(dict(reason='Expected native RGB JPEG',format=self.color_format,
                                width=int(f.width[i]),height=int(f.height[i]),bytes=len(blob),device_timestamp_us=int(f.device_us[i]),received_monotonic_ns=received),blob)
                    else:
                        row_bytes=f.width[i]*(2 if self.color_format=='yuy2' else 1)
                        rows=f.height[i]*(1.5 if self.color_format=='nv12' else 1)
                        if f.stride[i]<row_bytes or len(blob)<int(f.stride[i]*rows):
                            raise NativeColorIntegrityError({'format':self.color_format,'sdk_format':int(f.format[i]),'width':int(f.width[i]),'height':int(f.height[i]),'stride':int(f.stride[i]),'bytes':len(blob),'required_bytes':int(f.stride[i]*rows),'device_timestamp_us':int(f.device_us[i]),'received_monotonic_ns':received},blob)
                    arrays.append(blob)
                else:
                    if f.stride[i]<f.width[i]*2 or len(blob)<f.stride[i]*f.height[i]: raise RuntimeError('Invalid raw image stride')
                    arrays.append(np.ndarray((f.height[i],f.width[i]),dtype='<u2',buffer=blob,strides=(f.stride[i],2)).copy())
            if arrays[0] is None or (self.config['depth']!='off' and arrays[2] is None) or (self.config['depth'] not in ('off','passive_ir') and arrays[1] is None):
                raise RuntimeError('Synchronized capture missing a required image')
            meta={'device_timestamps_us':list(f.device_us),'system_timestamps_ns':list(f.system_ns),'received_monotonic_ns':received,
                  'received_epoch_s':time.time(),'color_format':self.color_format,'formats':list(f.format),'strides':list(f.stride),'sizes':[[f.width[i],f.height[i]] for i in range(3)],'bytes':list(f.bytes),
                  'temperature_c':float(f.temperature_c) if math.isfinite(f.temperature_c) else None,
                  'exposure_us':int(f.exposure_us),'white_balance_k':int(f.white_balance),'iso':int(f.iso)}
            xyz=None; registered=None
            if pointcloud and arrays[1] is not None:
                xyz=np.empty((*arrays[1].shape,3),dtype=np.int16)
                if self.lib.fk_pointcloud(self.handle,xyz.ctypes.data,xyz.nbytes): raise RuntimeError(self.error())
            if aligned and arrays[1] is not None:
                w,h=COLOR_SIZES[self.config['color']]; registered=np.empty((h,w),dtype=np.uint16)
                if self.lib.fk_depth_to_color(self.handle,registered.ctypes.data,registered.nbytes): raise RuntimeError('Depth-to-color registration failed')
            gray=None
            if self.color_format!='mjpg':
                gray=np.ndarray((f.height[0],f.width[0]),dtype=np.uint8,buffer=arrays[0],strides=(f.stride[0],2 if self.color_format=='yuy2' else 1))
            return {'rgb':arrays[0] if self.color_format=='mjpg' else None,'color_buffer':arrays[0],'color_format':self.color_format,'gray':gray,'depth':arrays[1],'ir':arrays[2],'meta':meta,'imu':self.query('imu'), 'xyz_mm':xyz,'aligned_depth':registered}
        finally: self.lib.fk_release(self.handle)
    def unproject(self,x,y,depth_mm):
        xyz=(C.c_float*3)()
        if self.lib.fk_unproject(self.handle,x,y,depth_mm,xyz): return None
        return [v/1000 for v in xyz]
    def close(self):
        if self.handle:
            h=self.handle;self.handle=None
            if self.lib.fk_close(h): raise RuntimeError(self.error())
