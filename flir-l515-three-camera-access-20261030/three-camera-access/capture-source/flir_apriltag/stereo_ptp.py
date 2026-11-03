"""Automatic, bounded PTP stereo acquisition with process-local UDP buffers.

No camera or network action occurs at import. Native transport validates every
frame; reconstruction consumes only complete, matching scheduled pairs.
"""
from collections import deque
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import numpy as np

SERIALS=('19476401','21440326')
SHAPES=((2048,2448),(3000,4096))
HEADER=struct.Struct('<8sIIQQQQQIIIddd')
PROFILE={'mtu':9000,'rx':4096,'rx_usecs':448,'rmem_max':67108864}
RESTORE_FIELDS='TriggerMode TriggerSelector TriggerSource TriggerDelay AcquisitionMode ExposureAuto ExposureTime GainAuto Gain IspEnable PixelFormat ImageCompressionMode AcquisitionFrameRateEnable Width Height OffsetX OffsetY GevSCPSPacketSize GevSCPD DeviceLinkThroughputLimit GevIEEE1588 GevIEEE1588Mode ActionGroupKey ActionGroupMask ChunkModeActive ChunkSelector ChunkEnable'.split()

class CaptureStopped(RuntimeError):pass

def atomic_json(path,value):
    path=Path(path);tmp=path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(json.dumps(value,indent=2)+'\n');tmp.replace(path)

def read_exact(stream,size,*,eof_ok=False):
    chunks=[];remaining=size
    while remaining:
        chunk=stream.read(remaining)
        if not chunk:
            if eof_ok and not chunks:return None
            raise RuntimeError('Native frame stream ended inside a record')
        chunks.append(chunk);remaining-=len(chunk)
    return b''.join(chunks)

def read_frame(stream, shapes=SHAPES):
    raw=read_exact(stream,HEADER.size,eof_ok=True)
    if raw is None:return None
    magic,cam,flags,index,frame_id,camera_ns,scheduled_ns,arrival_ns,width,height,size,exposure,gain,temp=HEADER.unpack(raw)
    if magic!=b'FLIRPTP1' or cam not in (0,1) or flags not in (0,1,2,3,6,7):raise RuntimeError('Invalid native frame header')
    if (height,width)!=shapes[cam] or size!=height*width:raise RuntimeError('Native frame geometry or size mismatch')
    if not all(math.isfinite(x) for x in (exposure,gain,temp)) or not 0<exposure<120000 or temp>=80:raise RuntimeError('Invalid native exposure/gain/temperature')
    if not scheduled_ns<=camera_ns<=scheduled_ns+int((exposure+100)*1000)+5000000:raise RuntimeError('Frame does not match its scheduled timestamp')
    data=read_exact(stream,size)
    now=time.monotonic();arrival=arrival_ns/1e9
    if arrival>now+.1:raise RuntimeError('Native and Python monotonic clocks disagree')
    return {'serial':SERIALS[cam],'camera_index':cam,'schedule_index':index,'frame_id':frame_id,'device_timestamp_ns':camera_ns,
            'scheduled_timestamp_ns':scheduled_ns,'monotonic_s':arrival,'receive_s':time.time()-(now-arrival),'system_timestamp_ns':arrival_ns,
            'exposure_us':exposure,'gain_db':gain,'temperature_c':temp,'test_pattern':bool(flags&1),
            'identity_source':'sensor_chunks_crc' if flags&2 else 'transport_header',
            'bounded_gaps':bool(flags&4),
            'raw':np.frombuffer(data,dtype=np.uint8).reshape(height,width)}

class PairAssembler:
    """Validate every camera sequence before pairing; never use arrival proximity."""
    def __init__(self,max_skew_ns=100000,allow_gaps=False):
        self.expected=[0,0];self.ids=[None,None];self.timestamps=[None,None];self.pending={};self.max_skew_ns=max_skew_ns
        self.allow_gaps=allow_gaps;self.received=[0,0];self.missing=[0,0];self.discarded_pairs=0;self.events=deque()
    def add(self,frame):
        cam=frame['camera_index'];index=frame['schedule_index']
        gap=index-self.expected[cam]
        allowed=self.allow_gaps and frame.get('bounded_gaps') and frame.get('identity_source')=='sensor_chunks_crc'
        if gap<0 or (gap and (not allowed or self.ids[cam] is None)):raise RuntimeError('Native scheduled frame index gap or duplicate')
        if gap>4 or self.missing[cam]+gap>max(2,(index+100)//100):raise RuntimeError('Native missing-frame budget exceeded')
        if self.ids[cam] is not None and frame['frame_id']!=self.ids[cam]+gap+1:raise RuntimeError('Native camera frame ID gap disagrees with schedule')
        if self.timestamps[cam] is not None and frame['device_timestamp_ns']<=self.timestamps[cam]:raise RuntimeError('Non-increasing camera timestamp')
        if gap:self.events.append(dict(kind='missing_frames',camera=SERIALS[cam],first_index=self.expected[cam],next_index=index,count=gap))
        self.missing[cam]+=gap;self.received[cam]+=1
        self.expected[cam]=index+1;self.ids[cam]=frame['frame_id'];self.timestamps[cam]=frame['device_timestamp_ns']
        pair=self.pending.setdefault(index,{})
        pair[cam]=frame
        # Once a camera has advanced past an index, its missing counterpart can
        # never arrive in this monotonic stream. Keep neither half as a pair.
        if allowed:
            for old,parts in list(self.pending.items()):
                if any(k not in parts and self.expected[k]>old for k in (0,1)):
                    del self.pending[old];self.discarded_pairs+=1
                    self.events.append(dict(kind='unpaired_frame_discarded',schedule_index=old,cameras=[SERIALS[k] for k in parts]))
        if len(self.pending)>8:raise RuntimeError('More than eight unmatched scheduled pairs')
        if len(pair)!=2:return None
        left,right=pair[0],pair[1];del self.pending[index]
        if left['scheduled_timestamp_ns']!=right['scheduled_timestamp_ns']:raise RuntimeError('Cameras have different scheduled actions')
        if abs(left['exposure_us']-right['exposure_us'])>100:raise RuntimeError('Stereo exposures differ by more than100us')
        skew=abs(left['device_timestamp_ns']-right['device_timestamp_ns'])
        if skew>self.max_skew_ns:raise RuntimeError(f'Stereo timestamp skew {skew/1000:.3f}us exceeds100us')
        return left,right

class NativeStereoCapture:
    def __init__(self,root,out,seconds,stop_event,*,exposure_us=20000,gain5_db=0,gain12_db=0,test_pattern=False,fps=8,regions=None,live_gain=False,defer_host_restore=False):
        if not 0<seconds<=3600 or not 0<exposure_us<120000 or not all(math.isfinite(v) and v>=0 for v in (gain5_db,gain12_db)):raise ValueError('Invalid capture settings')
        self.root=Path(root);self.out=Path(out);self.seconds=seconds;self.stop_event=stop_event
        self.fps=float(fps)
        self.regions=regions or [(0,0,2448,2048),(0,0,4096,3000)]
        if not 0<self.fps<=30 or exposure_us+2000>1e6/self.fps or len(self.regions)!=2:raise ValueError('Invalid FPS/ROI profile')
        for roi,(h,w) in zip(self.regions,SHAPES):
            if len(roi)!=4 or any(type(v)!=int or v%8 for v in roi):raise ValueError('ROI needs four eight-pixel-aligned integers')
            x,y,rw,rh=roi
            if min(x,y)<0 or min(rw,rh)<64 or x+rw>w or y+rh>h:raise ValueError('ROI outside calibrated image')
        if self.fps>8 and any(max(r[2:])>1024 for r in self.regions):raise ValueError('High rate requires ROIs <=1024 square')
        self.shapes=[(r[3],r[2]) for r in self.regions]
        self.exposure_us=exposure_us;self.gains=(gain5_db,gain12_db);self.test_pattern=test_pattern;self.live_gain=live_gain
        self.condition=threading.Condition();self.pairs=deque(maxlen=6);self.camera_stats={};self.error=None;self.eof=False
        self.proc=None;self.reader=None;self.log=None;self.locks=[];self.original=None;self.before=None;self.owns_hardware=False
        self.closing=False;self.closed=False;self.ready=None;self.state={'state':'new','started_epoch_s':time.time(),'automatic_retry':False}
        self.pair_count=0;self.skews=[];self.validation_result=None
        self.defer_host_restore=defer_host_restore
    def _save(self):atomic_json(self.out/'lifecycle.json',self.state)
    def _call(self,name,args,*,env=None,pass_fds=(),check=True,timeout=60):
        with (self.out/(name+'.log')).open('x') as log:
            result=subprocess.run([str(x) for x in args],cwd=self.root,env=env,pass_fds=pass_fds,stdout=log,stderr=subprocess.STDOUT,timeout=timeout)
        self.state.setdefault('commands',[]).append({'name':name,'returncode':result.returncode});self._save()
        if check and result.returncode:raise RuntimeError(name+' failed; see '+str(self.out/(name+'.log')))
        return result.returncode
    def _output(self,args):return subprocess.check_output(args,cwd=self.root,text=True,timeout=20)
    def _host(self):
        return {'mtu':int(Path('/sys/class/net/enp3s0/mtu').read_text()),'rx':int(re.findall(r'^RX:\s+(\d+)',self._output(['ethtool','-g','enp3s0']),re.M)[-1]),
                'rx_usecs':int(re.search(r'^rx-usecs:\s+(\d+)',self._output(['ethtool','-c','enp3s0']),re.M)[1]),
                'rmem_max':int(self._output(['sysctl','-n','net.core.rmem_max']))}
    def _wait(self,seconds):
        if self.stop_event.wait(seconds):raise CaptureStopped('Capture stopped during startup')
    def _settle(self,startup=False):
        if startup:self._wait(12)
        else:time.sleep(12)
        for _ in range(20):
            if Path('/sys/class/net/enp3s0/carrier').read_text().strip()=='1':return
            if startup:self._wait(1)
            else:time.sleep(1)
        raise RuntimeError('Camera NIC link did not recover')
    def _snapshot(self,label):
        lib=self.root/'data/commissioning/2026-10-14/runtime/root/usr/lib/x86_64-linux-gnu'
        env=dict(os.environ,LD_LIBRARY_PATH=str(lib),GI_TYPELIB_PATH=str(lib/'girepository-1.0'))
        self._call(label,[sys.executable,self.root/'scripts/stereo_camera_snapshot.py',self.out/label,','.join(str(x.fileno()) for x in self.locks[1:])],env=env,pass_fds=tuple(x.fileno() for x in self.locks[1:]))
        rows=json.loads((self.out/label/'inventory.json').read_text())
        from .fleet.camera_inventory import validate_inventory
        expected=[dict(serial=sn,ip=ip,firmware=fw) for sn,ip,fw in zip(SERIALS,['10.0.0.51','10.0.0.52'],['2103.0.340.0','2103.0.333.0'])]
        return validate_inventory(rows,expected)
    def _preflight_existing_control(self):
        # If cameras are already powered, do not disturb an external owner.
        # Register reads are idempotent. A bounded protocol retransmission can
        # survive initial neighbor resolution / a dropped UDP query without
        # retrying acquisition or assuming that an unresponsive camera is free.
        checks=[]
        for sn,ip in zip(SERIALS,['10.0.0.51','10.0.0.52']):
            check=dict(serial=sn,ip=ip,register='0x0a00',attempts=[]);checks.append(check)
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
                sock.bind(('10.0.0.20',0))
                for attempt in range(3):
                    if self.stop_event.is_set():raise CaptureStopped('Capture stopped during control preflight')
                    ident=593+attempt;started=time.monotonic();deadline=started+2
                    row=dict(attempt=attempt+1,request_id=ident);check['attempts'].append(row)
                    try:
                        sock.sendto(struct.pack('!BBHHHI',0x42,1,0x80,4,ident,0xa00),(ip,3956))
                        while True:
                            remaining=deadline-time.monotonic()
                            if remaining<=0:raise socket.timeout()
                            sock.settimeout(remaining);data,peer=sock.recvfrom(1024)
                            if peer!=(ip,3956):continue
                            if len(data)<8:raise RuntimeError(f'Malformed control reply from camera {sn} at {ip}')
                            status,ack,length,rid=struct.unpack('!HHHH',data[:8])
                            if rid!=ident:
                                row.setdefault('ignored_request_ids',[]).append(rid);continue
                            row.update(reply_hex=data.hex(),elapsed_ms=(time.monotonic()-started)*1000)
                            if status!=0 or ack!=0x81 or length!=4 or len(data)!=12:
                                row['state']='invalid_reply'
                                raise RuntimeError(f'Control read rejected by camera {sn} at {ip}: status={status:#x}, ack={ack:#x}')
                            privilege=struct.unpack('!I',data[8:12])[0]
                            row.update(control_privilege=privilege,state='free' if privilege==0 else 'owned')
                            if privilege!=0:
                                raise RuntimeError(f'Powered camera {sn} at {ip} is controlled elsewhere (privilege={privilege}); no power/network change')
                            check['state']='free';break
                    except socket.timeout:
                        row.update(state='timeout',elapsed_ms=(time.monotonic()-started)*1000)
                    finally:
                        atomic_json(self.out/'control-preflight.json',dict(source_ip='10.0.0.20',read_only=True,max_attempts=3,checks=checks))
                    if check.get('state')=='free':break
                    if attempt<2:self._wait(.15)
                else:
                    raise RuntimeError(f'Camera {sn} at {ip} did not answer the read-only control check after 3 attempts; no power/network change. See {self.out/"control-preflight.json"}')
    def start(self):
        self.out.mkdir(parents=True,exist_ok=False)
        try:
            self.state['state']='preflight';self._save()
            if self.stop_event.is_set():raise CaptureStopped('Capture stopped before startup')
            if self._output(['hostname']).strip()!='cs-u-rpm-dt-03':raise RuntimeError('Stereo capture must run on RPM')
            build=json.loads(self._output([sys.executable,str(self.root/'scripts/build_stereo_capture.py')]))
            self.state['native_build']=build;shutil.copy2(build['manifest'],self.out/'build-manifest.json')
            for path in ['/tmp/flir-stereo-network.lock']+['/tmp/flir-roi-sweep-'+s+'.lock' for s in SERIALS]:
                handle=open(path,'a');self.locks.append(handle);fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
            for ip in ['10.0.0.2','10.0.0.51','10.0.0.52']:
                route=json.loads(self._output(['ip','-j','route','get',ip]))[0]
                if route.get('dev')!='enp3s0' or route.get('prefsrc')!='10.0.0.20' or route.get('gateway'):raise RuntimeError('Required direct10.0 camera route is unavailable')
            self._call('power-before',[self.root/'scripts/camera','status'])
            if 'PoE enabled=On' in (self.out/'power-before.log').read_text():self._preflight_existing_control()
            self.original=self._host();self.state['original_host']=self.original;self.owns_hardware=True
            for name,args in [('nic-before',['ethtool','-S','enp3s0']),('kernel-udp-before',['cat','/proc/net/snmp'])]:self._call(name,args)
            changes=[('mtu',['sudo','-n','ip','link','set','dev','enp3s0','mtu',str(PROFILE['mtu'])]),('rx',['sudo','-n','ethtool','-G','enp3s0','rx',str(PROFILE['rx'])]),('rx_usecs',['sudo','-n','ethtool','-C','enp3s0','rx-usecs',str(PROFILE['rx_usecs'])]),('rmem_max',['sudo','-n','sysctl','-w','net.core.rmem_max='+str(PROFILE['rmem_max'])])]
            for key,args in changes:
                if self.stop_event.is_set():raise CaptureStopped('Capture stopped before network changes')
                if self.original[key]!=PROFILE[key]:self._call('set-'+key,args)
            if any(self.original[k]!=PROFILE[k] for k in ['mtu','rx']):self._settle(True)
            self.state['effective_host']=self._host()
            if self.state['effective_host']!=PROFILE:raise RuntimeError('Host tuning readback mismatch')
            if self.stop_event.is_set():raise CaptureStopped('Capture stopped before power on')
            self._call('power-on',[self.root/'scripts/camera','on']);self.state['state']='booting';self._save();self._wait(15)
            self.before=self._snapshot('camera-before')
            native=self.out/'native';native.mkdir()
            env=dict(os.environ,LD_LIBRARY_PATH=build['sdk_library_path'],LD_PRELOAD=build['socket_helper']+':'+build['interface_filter'],FLIR_UDP_RCVBUF_BYTES='8388608')
            pairs=max(1,math.ceil(self.seconds*self.fps));self.state['requested_pairs']=pairs
            args=[build['executable'],'--out',str(native),'--pairs',str(pairs),'--exposure-us',str(self.exposure_us),'--gain5-db',str(self.gains[0]),'--gain12-db',str(self.gains[1]),'--lock-fds',','.join(str(x.fileno()) for x in self.locks[1:])]
            args += ['--fps',str(self.fps),'--roi5',','.join(map(str,self.regions[0])),'--roi12',','.join(map(str,self.regions[1]))]
            self.state.update(requested_fps=self.fps,regions=self.regions,power_policy='leave_on')
            if self.test_pattern:args.append('--test-pattern')
            if self.live_gain:args.append('--live-gain')
            self.log=(self.out/'native.log').open('xb')
            self.proc=subprocess.Popen(args,cwd=self.root,env=env,pass_fds=tuple(x.fileno() for x in self.locks[1:]),stdout=subprocess.PIPE,stderr=self.log,bufsize=0)
            self.state.update(state='synchronizing',native_pid=self.proc.pid,command=args);self._save()
            self.reader=threading.Thread(target=self._read,name='stereo-ptp-reader',daemon=True);self.reader.start()
            deadline=time.monotonic()+80
            while time.monotonic()<deadline:
                if self.stop_event.is_set():raise CaptureStopped('Capture stopped during synchronization')
                if self.error:raise RuntimeError(self.error)
                if (native/'ready.json').exists():
                    self.ready=json.loads((native/'ready.json').read_text());break
                if self.proc.poll() is not None:raise RuntimeError('Native producer stopped before ready; see native.log')
                time.sleep(.05)
            else:raise RuntimeError('Native PTP startup timed out')
            deadline=time.monotonic()+5
            with self.condition:
                while not self.pairs:
                    if self.error:raise RuntimeError(self.error)
                    if self.eof:raise RuntimeError('Native producer ended without a stereo pair')
                    if time.monotonic()>deadline:raise RuntimeError('No scheduled stereo pair within5s')
                    self.condition.wait(.05)
            self._socket_snapshot('sockets-start')
            self.state.update(state='capturing',ready=self.ready,capture_started_epoch_s=time.time());self._save()
            return self
        except Exception as exc:
            if not isinstance(exc,CaptureStopped):self.state['startup_error']=str(exc)
            self.close();raise
    def _socket_snapshot(self,label):
        text=self._output(['ss','-u','-a','-n','-m','-p']);lines=text.splitlines();selected=[]
        for i,line in enumerate(lines):
            if f'pid={self.proc.pid},' in line:selected.extend(lines[i:i+2])
        (self.out/(label+'.txt')).write_text('\n'.join(selected)+'\n')
        sizes=[int(x) for x in re.findall(r'\brb(\d+)', '\n'.join(selected))]
        ports=(self.ready or {}).get('stream_ports',{})
        if set(ports)!=set(SERIALS) or len(set(ports.values()))!=2:raise RuntimeError('Missing unique camera stream ports')
        for serial,port in ports.items():
            found=False
            for i,line in enumerate(lines):
                if f'pid={self.proc.pid},' in line and re.search(r':'+str(port)+r'\s',line):
                    found=bool(re.search(r'\brb16777216\b','\n'.join(lines[i:i+2])))
            if not found:raise RuntimeError('Stream socket buffer not verified for '+serial)

    def _read(self):
        assembler=PairAssembler(allow_gaps=True);times={s:deque(maxlen=64) for s in SERIALS};device_times={s:deque(maxlen=64) for s in SERIALS}
        try:
            while True:
                frame=read_frame(self.proc.stdout,self.shapes)
                if frame is None:break
                frame['roi']=list(self.regions[frame['camera_index']])
                pair=assembler.add(frame);sn=frame['serial'];times[sn].append(frame['monotonic_s']);t=times[sn]
                if assembler.events:
                    with (self.out/'frame-gaps.jsonl').open('a') as log:
                        while assembler.events:log.write(json.dumps(assembler.events.popleft())+'\n')
                device_times[sn].append(frame['device_timestamp_ns']/1e9);dt=device_times[sn]
                with self.condition:
                    self.camera_stats[sn]={'hz':(len(dt)-1)/(dt[-1]-dt[0]) if len(dt)>1 else 0,'arrival_hz':(len(t)-1)/(t[-1]-t[0]) if len(t)>1 else 0,'temperature_c':frame['temperature_c'],'good_frames':assembler.received[frame['camera_index']],'missing_frames':assembler.missing[frame['camera_index']],'discarded_unpaired_frames':assembler.discarded_pairs,'bad_frames':0,'discarded':assembler.discarded_pairs,'frame_id':frame['frame_id'],'exposure_us':frame['exposure_us'],'gain_db':frame['gain_db']}
                    if pair:
                        self.pair_count+=1;self.skews.append(abs(pair[0]['device_timestamp_ns']-pair[1]['device_timestamp_ns'])/1000);self.pairs.append(pair)
                    self.condition.notify_all()
            if assembler.pending and not self.closing:raise RuntimeError('Native stream ended with an unmatched scheduled frame')
        except Exception as exc:
            if not self.closing:
                self.error=str(exc)
                if self.proc.poll() is None:self.proc.send_signal(signal.SIGTERM)
        finally:
            self.state['sequence_accounting']=dict(received=assembler.received,missing=assembler.missing,discarded_unpaired_frames=assembler.discarded_pairs)
            with self.condition:self.eof=True;self.condition.notify_all()
    def latest(self,after=-1,max_age=.4):
        with self.condition:
            if self.error:raise RuntimeError(self.error)
            now=time.monotonic()
            options=[p for p in self.pairs if p[0]['schedule_index']>after and now-min(p[0]['monotonic_s'],p[1]['monotonic_s'])<=max_age]
            return (options[-1],{s:dict(v) for s,v in self.camera_stats.items()}) if options else (None,{})
    def close(self,*,natural=False):
        if self.closed:return self.validation_result
        self.closed=True;self.closing=True;errors=[];native_result=None;differences=None
        if not self.out.exists():return None
        if self.state.get('startup_error'):errors.append(self.state['startup_error'])
        try:
            if self.proc:
                if self.proc.poll() is None:
                    try:self._socket_snapshot('sockets-stop')
                    except Exception as exc:self.state['socket_stop_diagnostic']=str(exc)
                try:
                    if natural:
                        try:self.proc.wait(timeout=10)
                        except subprocess.TimeoutExpired:pass
                    if self.proc.poll() is None:self.proc.send_signal(signal.SIGTERM)
                    self.proc.wait(timeout=30)
                except Exception as exc:
                    errors.append('native shutdown: '+str(exc))
                    if self.proc.poll() is None:
                        self.proc.kill();self.proc.wait(timeout=10)
                if self.reader:self.reader.join(timeout=3)
                if self.reader and self.reader.is_alive():errors.append('Native reader did not finish')
                if self.proc.stdout:self.proc.stdout.close()
                try:
                    native_result=json.loads((self.out/'native/result.json').read_text())
                    if native_result.get('restoration_ok') is not True:errors.append('Native camera restoration failed')
                    if native_result.get('exit_code')!=0 and not (native_result.get('stopped_by_signal') and native_result.get('exit_code') in (130,143) and not natural):errors.append('Native producer failed: '+str(native_result.get('error')))
                except Exception as exc:errors.append('Native final result unreadable: '+str(exc))
                if self.error:errors.append(self.error)
        except Exception as exc:errors.append('shutdown: '+str(exc))
        finally:
            if self.log:self.log.close()
            if self.owns_hardware:
                try:
                    if self.before is not None:
                        after=self._snapshot('camera-after');differences=[]
                        for b,c in zip(self.before,after):
                            for key in RESTORE_FIELDS:
                                old=b['features'][key].get('value');new=c['features'][key].get('value')
                                if old!=new:differences.append([b['serial_expected'],key,old,new])
                        if differences:errors.append('Independent camera restoration mismatch')
                except Exception as exc:errors.append('camera after snapshot: '+str(exc))
                for name,args in [('nic-after',['ethtool','-S','enp3s0']),('kernel-udp-after',['cat','/proc/net/snmp'])]:
                    try:
                        self._call(name,args)
                    except Exception as exc:
                        errors.append(str(exc))
                if self.defer_host_restore:
                    # Fleet remotes still use this NIC even after a native
                    # acquisition failure. The controller restores it only
                    # after all owned source units have stopped.
                    self.state['host_restore_pending']=True
                    self.state['host_restore_owner']='fleet controller after remote shutdown'
                else:
                    try:self.restore_host_network()
                    except Exception as exc:errors.append('host restore: '+str(exc))
                try:
                    self._call('power-final',[self.root/'scripts/camera','status'])
                    self.state['power_policy']='leave_on; no PoE shutdown or timer'
                except Exception as exc:errors.append('final power check: '+str(exc))
            for handle in reversed(self.locks):handle.close()
            self.state.update(state='failed' if errors else 'stopped',finished_epoch_s=time.time(),errors=errors,native_result=native_result,camera_restore_differences=differences,pairs_received=self.pair_count,max_pair_skew_us=max(self.skews,default=None))
            self._save();self.validation_result=self.state
        return self.state

    def restore_host_network(self):
        """Restore only this capture's saved NIC settings; no camera operations."""
        current=self._host()
        if current!=self.original and current!=PROFILE:
            raise RuntimeError('NIC changed outside owned profile; refusing to overwrite it')
        restoration=[('mtu',['sudo','-n','ip','link','set','dev','enp3s0','mtu',str(self.original['mtu'])]),('rx',['sudo','-n','ethtool','-G','enp3s0','rx',str(self.original['rx'])]),('rx_usecs',['sudo','-n','ethtool','-C','enp3s0','rx-usecs',str(self.original['rx_usecs'])]),('rmem_max',['sudo','-n','sysctl','-w','net.core.rmem_max='+str(self.original['rmem_max'])])]
        changed=[];errors=[]
        for key,args in restoration:
            if current[key]==self.original[key]:continue
            try:self._call('restore-'+key,args);changed.append(key)
            except Exception as exc:errors.append(str(exc))
        if any(k in changed for k in ['mtu','rx']):self._settle()
        self.state['restored_host']=self._host()
        if self.state['restored_host']!=self.original:errors.append('Host restoration mismatch')
        if errors:raise RuntimeError('; '.join(errors))
        self.state['host_restore_pending']=False
        self.state['host_restored_epoch_s']=time.time();self._save()


def restore_deferred_host(root,native_out):
    """Controller cleanup after source shutdown; refuses another owner's lock."""
    native_out=Path(native_out);path=native_out/'lifecycle.json'
    if not path.exists():return None
    state=json.loads(path.read_text())
    if not state.get('host_restore_pending'):return None
    from contextlib import ExitStack
    with ExitStack() as locks:
        for name in ['/tmp/flir-stereo-network.lock']+['/tmp/flir-roi-sweep-'+s+'.lock' for s in SERIALS]:
            lock=locks.enter_context(open(name,'a'));fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        capture=NativeStereoCapture(root,native_out,1,threading.Event())
        capture.state=state;capture.original=state['original_host']
        capture.restore_host_network()
        return capture.state['restored_host']
