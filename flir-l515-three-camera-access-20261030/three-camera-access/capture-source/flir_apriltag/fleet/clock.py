"""Four-timestamp host mapping; device receipt fits remain explicitly uncertain."""
from collections import deque
import json
import socket
import threading
import time
import uuid
import numpy as np


class AffineClock:
    def __init__(self,max_drift=.001):
        self.samples=deque(maxlen=240);self.epoch=uuid.uuid4().hex;self.last=None;self.max_drift=max_drift
    def add(self,source_ns,target_ns,uncertainty_ns):
        if self.last is not None and source_ns<=self.last:
            self.samples.clear();self.epoch=uuid.uuid4().hex
        self.last=source_ns;self.samples.append((source_ns,target_ns,max(1,uncertainty_ns)))
    def map(self,source_ns):
        if not self.samples:raise ValueError('Clock has no anchor samples; source domain cannot be mapped')
        if len(self.samples)<4:
            offset=float(np.median([y-x for x,y,_ in self.samples])) if self.samples else 0
            return int(source_ns+offset),1e9
        rows=np.array(self.samples,float);good=rows[rows[:,2]<=np.percentile(rows[:,2],30)]
        if len(good)<3:good=rows
        x0,y0=good[0,:2];x=(good[:,0]-x0)/1e9;y=(good[:,1]-y0)/1e9
        a,b=np.polyfit(x,y,1) if np.ptp(x)>.5 else (1.,float(np.median(y-x)))
        if not 1-self.max_drift < a <1+self.max_drift:
            # A rejected rate must not discard the offset between clock domains.
            offset=float(np.median(rows[:,1]-rows[:,0]))
            spread=float(np.max(np.abs(rows[:,1]-rows[:,0]-offset)))
            return int(source_ns+offset),max(1e9,spread+float(np.max(rows[:,2])))
        residual=np.max(np.abs((a*x+b-y)*1e9))
        age=max(0,source_ns-rows[-1,0],rows[0,0]-source_ns);bound=max(good[:,2])+residual+age*100e-6
        return int(y0+(a*(source_ns-x0)/1e9+b)*1e9),float(bound)
    def exchange(self,t1,t2,t3,t4):
        if not t1<=t4 or not t2<=t3:raise ValueError('Reversed exchange timestamps')
        rtt=(t4-t1)-(t3-t2)
        if rtt<0:raise ValueError('Invalid clock exchange')
        self.add((t2+t3)//2,(t1+t4)//2,rtt/2)


class ClockResponder:
    def __init__(self,bind,port,stop,allowed):
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.sock.bind((bind,port));self.sock.settimeout(.5)
        self.stop=stop;self.allowed=allowed
    def run(self):
        try:
            while not self.stop.is_set():
                try:raw,peer=self.sock.recvfrom(1024)
                except socket.timeout:continue
                t2=time.monotonic_ns()
                if peer[0] not in self.allowed:continue
                try:
                    data=json.loads(raw);data.update(t2=t2,t3=time.monotonic_ns())
                    self.sock.sendto(json.dumps(data).encode(),peer)
                except (ValueError,KeyError,TypeError,AttributeError):continue
        finally:self.sock.close()


class HostSync:
    """Source asks RPM; model maps RPM->source, invert via paired samples."""
    def __init__(self,host,port=8792,log_path=None):
        self.host=host;self.port=port;self.model=AffineClock();self.stop=threading.Event();self.lock=threading.Lock();self.log_path=log_path
    def start(self):
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def run(self):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            sock.settimeout(.4)
            while not self.stop.is_set():
                t1=time.monotonic_ns()
                try:
                    sock.sendto(json.dumps({'t1':t1}).encode(),(self.host,self.port));raw,_=sock.recvfrom(1024);t4=time.monotonic_ns()
                    row=json.loads(raw)
                    if row['t1']!=t1:continue
                    rtt=(t4-t1)-(row['t3']-row['t2'])
                    if rtt<0:continue
                    with self.lock:self.model.add((t1+t4)//2,(row['t2']+row['t3'])//2,rtt/2)
                    if self.log_path:
                        with open(self.log_path,'a') as log:
                            log.write(json.dumps(dict(t1_source=t1,t2_rpm=row['t2'],t3_rpm=row['t3'],t4_source=t4,rtt_ns=rtt,epoch=self.model.epoch))+'\n')
                except (OSError,ValueError,KeyError):pass
                self.stop.wait(.1 if len(self.model.samples)<20 else .5)
    def map(self,source_ns):
        with self.lock:return self.model.map(source_ns)
    def close(self):self.stop.set();self.thread.join(1)
