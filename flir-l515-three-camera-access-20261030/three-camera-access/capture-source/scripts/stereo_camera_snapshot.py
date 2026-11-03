"""Bounded camera inventory: no feature writes, stream creation, or acquisition."""
import datetime
import os
import fcntl
import hashlib
import json
import socket
import struct
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

sys.path.append('/usr/lib/python3/dist-packages')
import gi
gi.require_version('Aravis', '0.8')
from gi.repository import Aravis as A, Gio

ROOT = Path(__file__).resolve().parents[1]
LOCK_FDS = [int(v) for v in sys.argv[2].split(',')]
if len(LOCK_FDS)!=2:raise RuntimeError('Two inherited camera locks required')
OUT = Path(sys.argv[1])
OUT.mkdir(parents=True, exist_ok=False)
Path(OUT / 'inspect_camera_features.py').write_bytes(Path(__file__).read_bytes())
NAMES = '''DeviceVendorName DeviceModelName DeviceSerialNumber DeviceFirmwareVersion
DeviceVersion DeviceTemperature DeviceUptime TLParamsLocked AcquisitionStatus
AcquisitionMode AcquisitionFrameRateEnable AcquisitionFrameRate AcquisitionResultingFrameRate
ExposureAuto ExposureTime GainAuto Gain IspEnable PixelFormat Width Height OffsetX OffsetY
SensorWidth SensorHeight WidthMax HeightMax AdcBitDepth
ImageCompressionMode AdaptiveCompressionEnable MaxDatarateThreshold CurrentDatarate
CompressedFrameDropCount GevIEEE1588 GevIEEE1588Status GevIEEE1588Mode
GevIEEE1588ClockId GevIEEE1588ParentClockId GevIEEE1588OffsetFromMaster
GevTimestampTickFrequency GevSupportedOptionSelector GevSupportedOption
TriggerSelector TriggerMode TriggerSource TriggerOverlap TriggerDelay
ActionControl ActionSelector ActionSignalSize ActionQueueSize ActionDeviceKey ActionGroupKey
ActionGroupMask ActionUnconditionalMode ActionQueueEmpty
DecimationSelector DecimationHorizontalMode DecimationVerticalMode
DecimationHorizontal DecimationVertical BinningSelector BinningHorizontalMode
BinningVerticalMode BinningHorizontal BinningVertical DeviceLinkThroughputLimit
PayloadSize GevSCPSPacketSize GevSCPD TransferControl TransferQueueMaxBlockCount'''.split()

def safe(fn):
    try:
        v = fn()
        return v.value_nick if hasattr(v, 'value_nick') else v
    except Exception as e:
        return {'error': str(e)}

def bootstrap(ip):
    result = {}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('10.0.0.20', 0)); s.settimeout(2)
        for ident, (label, cmd, payload) in enumerate([
            ('identity', 0x84, struct.pack('!IHH', 0x48, 0, 176)),
            ('control_privilege', 0x80, struct.pack('!I', 0xa00))], 1):
            s.sendto(struct.pack('!BBHHH', 0x42, 1, cmd, len(payload), ident) + payload, (ip,3956))
            data, peer = s.recvfrom(4096)
            status, ack, length, rid = struct.unpack('!HHHH', data[:8])
            if peer[0] != ip or status != 0 or rid != ident or ack != cmd + 1:
                raise RuntimeError('Unexpected bootstrap reply')
            if label == 'identity':
                b = data[12:]
                result.update({n:b[o:o+l].split(b'\0')[0].decode() for n,o,l in [
                    ('manufacturer',0,32),('model',32,32),('firmware',64,32),('serial',144,16)]})
            else:
                result[label] = struct.unpack('!I', data[8:12])[0]
    return result

NAMES += '''GevCurrentIPConfigurationPersistentIP GevCurrentIPConfigurationDHCP GevCurrentIPConfigurationLLA GevCurrentIPAddress GevCurrentSubnetMask GevCurrentDefaultGateway GevPersistentIPAddress GevPersistentSubnetMask GevPersistentDefaultGateway GevMACAddress UserSetSelector UserSetDefault UserSetDefaultSelector AcquisitionFrameRateAuto BlackLevel Gamma GammaEnable BalanceWhiteAuto TestPattern'''.split()
records=[]
for camera_index,(serial,ip) in enumerate([('19476401','10.0.0.51'),('21440326','10.0.0.52')]):
    r={'serial_expected':serial,'ip':ip,'time_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),
       'host':socket.gethostname(),'feature_writes':False,'image_acquisition':False}
    d=None
    lock=os.fdopen(os.dup(LOCK_FDS[camera_index]),'a')
    expected=os.stat('/tmp/flir-roi-sweep-'+serial+'.lock');actual=os.fstat(lock.fileno())
    if (actual.st_dev,actual.st_ino)!=(expected.st_dev,expected.st_ino):raise RuntimeError('Inherited inventory lock mismatch')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
        r['bootstrap']=bootstrap(ip)
        if r['bootstrap']['serial'] != serial:raise RuntimeError('Serial mismatch')
        if r['bootstrap']['control_privilege'] != 0:raise RuntimeError('Camera already controlled; no takeover')
        d=A.GvDevice.new(Gio.InetAddress.new_from_string('10.0.0.20'),Gio.InetAddress.new_from_string(ip))
        if d is None:raise RuntimeError('No Aravis device')
        r['aravis_is_controller']=d.is_controller()
        r['tl_params_locked']=d.get_integer_feature_value('TLParamsLocked')
        if r['tl_params_locked'] != 0:raise RuntimeError('Acquisition locked; abort inventory')
        xml,size=d.get_genicam_xml()
        raw=xml.encode() if isinstance(xml,str) else bytes(xml)
        (OUT/(serial+'.xml')).write_bytes(raw)
        r['xml']={'bytes':len(raw),'sha256':hashlib.sha256(raw).hexdigest()}
        r['xml']['reported_size']=size
        marker=b'</RegisterDescription>'
        end=raw.index(marker)+len(marker)
        r['xml']['trailing_bytes_hex']=raw[end:].hex()
        document=raw[:end]
        r['xml']['document_sha256']=hashlib.sha256(document).hexdigest()
        tree=ET.fromstring(document)
        for n in tree.iter():n.tag=n.tag.split('}')[-1]
        declarations={n.get('Name'):n for n in tree if n.get('Name')}
        names=NAMES+sorted(n for n in declarations if declarations[n].tag in ('Integer','Float','Boolean','Enumeration','String'))
        r['features']={}
        for name in dict.fromkeys(names):
            n=d.get_feature(name)
            z={'declared_in_xml':name in declarations,'present':n is not None}
            if n is not None and isinstance(n,A.GcFeatureNode):
                z.update(type=type(n).__name__,implemented=safe(n.is_implemented),available=safe(n.is_available),access=safe(n.get_actual_access_mode))
                if not isinstance(n,A.GcCommand) and z['available'] is True and z['access'] in ['ro','rw']:
                    z['value']=safe(n.get_value_as_string)
                if isinstance(n,A.GcEnumeration):
                    z['entries']=[{'name':e.get_name(),'implemented':safe(e.is_implemented),'available':safe(e.is_available)} for e in n.get_entries()]
                elif isinstance(n,(A.GcInteger,A.GcFloat)) and z['available'] is True:
                    z['min']=safe(n.get_min);z['max']=safe(n.get_max);z['increment']=safe(n.get_inc)
            r['features'][name]=z
        r['state']='read_complete'
    except Exception as e:
        r['state']='blocked';r['error']=str(e)
    finally:
        if d is not None and d.is_controller():r['control_released']=safe(d.leave_control)
        lock.close()
    (OUT/(serial+'.json')).write_text(json.dumps(r,indent=2)+'\n')
    records.append(r)
    print(json.dumps({'serial':serial,'state':r['state'],'bootstrap':r.get('bootstrap'),'error':r.get('error')}),flush=True)
(OUT/'inventory.json').write_text(json.dumps(records,indent=2)+'\n')
print('OUTPUT_DIRECTORY='+str(OUT),flush=True)
