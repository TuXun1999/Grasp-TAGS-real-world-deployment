"""Foreground interactive controller; durable source units own camera lifetimes."""
import json
import math
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time
import uuid
from urllib.request import urlopen
from .common import ROOT,atomic_json,provenance,digest
from .source import cpu_temperature,enforce_cpu_temperature
from .service import Service
from . import config
from .terminal import EnterInput


class SessionBudget:
    """One controller deadline, including startup, shared by source launches."""
    def __init__(self,seconds,clock=None):
        if isinstance(seconds,bool) or not math.isfinite(seconds) or not 0<seconds<=3600:raise ValueError('Session duration must be finite and within0–3600seconds')
        self.clock=clock or time.monotonic;self.started=self.clock();self.deadline=self.started+seconds
    def expired(self):return self.clock()>=self.deadline
    def source_seconds(self):
        remaining=self.deadline-self.clock()
        if remaining<=0:raise TimeoutError('Session duration elapsed before source startup')
        # Let the controller stop sources first. Keep the existing native1h cap.
        return min(3600,math.ceil(remaining)+30)


def command(host,args,**kwargs):
    cmd=args if host=='rpm' else ['ssh',host,shlex.join([str(x) for x in args])]
    # Only EnterInput owns the operator's stdin. SSH eagerly forwards stdin
    # even when its remote command never reads it.
    if 'input' not in kwargs:kwargs.setdefault('stdin',subprocess.DEVNULL)
    return subprocess.run([str(x) for x in cmd],capture_output=True,text=True,check=True,**kwargs)


def preflight(cfg,names,run_id):
    result={}
    for host in sorted({cfg['cameras'][n]['host'] for n in names}):
        h=cfg['hosts'][host];root=h['root'];py=str(Path(root)/h['python'])
        args=[py,str(Path(root)/'scripts/fleet-node'),'preflight','--host',host]
        result[host]=json.loads(command(host,args,timeout=20).stdout)
        if result[host]['cv2']!='4.14.0':raise RuntimeError(host+' detector version must match4.14.0 before capture')
        if result[host]['free_bytes']<20*1024**3:raise RuntimeError(host+' has less than20GBfree')
        enforce_cpu_temperature(cfg,host+' preflight',temperature=result[host].get('cpu_c'))
    return result


class Owners:
    def __init__(self,cfg,out,names,seconds,record,service=None):
        self.cfg=cfg;self.out=Path(out);self.names=names;self.seconds=seconds;self.record=record;self.units={};self.holders=[]
        self.id='fleet-'+uuid.uuid4().hex[:12];self.service=service
        self.budget=SessionBudget(seconds)
    def start(self):
        for host in sorted({self.cfg['cameras'][n]['host'] for n in self.names},key=lambda h:(h!='rpm',h)):
            h=self.cfg['hosts'][host];root=Path(h['root']);unit=self.id+'-'+host
            remote=root/'data/fleet-sessions'/self.id/host;hcfg=json.loads(json.dumps(self.cfg))
            hcfg['_fleet_controller_host_restore']=host=='rpm'
            # Central target metadata can reload; sources get an embedded snapshot.
            hcfg.pop('target_registry',None)
            # Embed normalized intrinsics so host mirrors do not need historical data trees.
            for c in hcfg['cameras'].values():c['intrinsics_path']='__embedded__'
            cfgfile=self.out/(host+'-config.json');atomic_json(cfgfile,hcfg)
            remote_config=root/'data/fleet-sessions'/(self.id+'-'+host+'-config.json')
            command(host,['mkdir','-p',str(remote_config.parent)])
            if host=='rpm':remote_config.write_bytes(cfgfile.read_bytes())
            else:subprocess.run(['scp',str(cfgfile),host+':'+str(remote_config)],check=True,capture_output=True,stdin=subprocess.DEVNULL)
            source_seconds=self.budget.source_seconds()
            args=[str(root/h['python']),str(root/'scripts/fleet-node'),'source','--host',host,'--config',str(remote_config),'--out',str(remote),'--seconds',str(source_seconds),'--cameras',','.join(self.names)]
            if self.record:args.append('--record')
            runtime=source_seconds+130
            launch=['systemd-run','--user','--collect','--unit',unit,'--working-directory',str(root),
                '--property=RuntimeMaxSec='+str(runtime),'--property=TimeoutStopSec=90','--property=KillMode=mixed',
                '--property=StandardOutput=append:'+str(remote.parent/(host+'.stdout')),
                '--property=StandardError=append:'+str(remote.parent/(host+'.stderr')),*args]
            command(host,['mkdir','-p',str(remote.parent)])
            result=command(host,launch,timeout=20)
            self.units[host]=dict(unit=unit,run=str(remote),command=args,launch_stdout=result.stdout,launch_stderr=result.stderr)
            atomic_json(self.out/'owners.json',self.units)
            if host=='rpm':
                # Native FLIR MTU/RX setup resets the link: finish before remote SDK/transport start.
                wanted={n for n in self.names if self.cfg['cameras'][n]['host']=='rpm'}
                deadline=min(time.monotonic()+100,self.budget.deadline)
                while True:
                    self.health()
                    status=self.service.status() if self.service is not None else {'cameras':{}}
                    if wanted<=set(status['cameras']):break
                    if time.monotonic()>deadline:raise RuntimeError('FLIR network/setup startup deadline')
                    time.sleep(.25)
            # Keep the remote user manager alive without tunnels or enabling linger.
            if host!='rpm':
                hold=['ssh','-n',host,'while systemctl --user is-active --quiet '+shlex.quote(unit)+'.service; do sleep 5; done']
                self.holders.append(subprocess.Popen(hold,stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL))
    def health(self,tolerate=False):
        if self.budget.expired():return [] # Normal expiry is handled by the owner.
        failed=[]
        for host,x in self.units.items():
            try:
                state=command(host,['systemctl','--user','show',x['unit']+'.service','--property=ActiveState','--value'],timeout=5).stdout.strip()
            except (subprocess.CalledProcessError,subprocess.TimeoutExpired,OSError):state='unreachable'
            if self.budget.expired():return []
            if state not in ('active','activating'):
                if not tolerate:raise RuntimeError(host+' source unit '+x['unit']+' is '+state+'; inspect owned source completion/stderr')
                failed.append(host)
        return failed
    def stop(self):
        errors=[]
        for host,x in sorted(self.units.items(),key=lambda item:(item[0]=='rpm',item[0])):
            try:command(host,['systemctl','--user','stop',x['unit']+'.service'],timeout=105)
            except subprocess.CalledProcessError as e:
                # Collected userunits may already be gone; completion.json is authoritative.
                if e.returncode not in (4,5):errors.append(str(e))
            except Exception as e:errors.append(str(e))
        rpm=self.units.get('rpm')
        if rpm:
            pending=Path(rpm['run'])/'flir-native'
            if errors:
                errors.append('Host restoration deferred: source shutdown was not confirmed; inspect '+str(pending/'lifecycle.json'))
            else:
                try:
                    from flir_apriltag.stereo_ptp import restore_deferred_host
                    restored=restore_deferred_host(ROOT,pending)
                    if restored is not None:atomic_json(self.out/'host-restoration.json',dict(state='restored',after_source_units_stopped=True,host=restored))
                except Exception as e:errors.append('Deferred host restoration failed: '+str(e))
        for p in self.holders:
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:p.terminate();p.wait(timeout=3)
        return errors
    def collect(self):
        errors=[]
        for host,x in self.units.items():
            dest=self.out/'hosts'/host;dest.parent.mkdir(exist_ok=True)
            try:
                if host=='rpm':
                    import shutil;shutil.copytree(x['run'],dest)
                else:subprocess.run(['scp','-r',host+':'+x['run'],str(dest)],check=True,capture_output=True,timeout=600,stdin=subprocess.DEVNULL)
                completion=json.loads((dest/'completion.json').read_text())
                if completion['state']!='complete':errors.append(host+': '+str(completion['errors']))
            except Exception as e:errors.append(host+': '+str(e))
        return errors


def run(cfg,out,names,seconds=1200,record=False,pilot=False,reference='flir-12mp',mode='extrinsics',allow_provisional=False,solve_after=True):
    out=Path(out).resolve();provenance(out,dict(cameras=names,seconds=seconds,record=record,pilot=pilot,reference=reference,mode=mode))
    atomic_json(out/'config.json',cfg);(out/'board.json').write_bytes((ROOT/cfg['board']).read_bytes())
    pre=preflight(cfg,names,out.name);atomic_json(out/'preflight.json',pre)
    selected={n:cfg['cameras'][n] for n in names};cfg=dict(cfg,cameras=selected)
    cfg['hosts']=json.loads(json.dumps(cfg['hosts']))
    reserve=sum(c['intrinsics']['image_size'][0]*c['intrinsics']['image_size'][1]*8*c['fps']/1e6 for c in selected.values() if c['kind']=='flir')
    remotes={c['host'] for c in selected.values() if c['host']!='rpm'}
    available=cfg['hosts']['rpm']['budget_mbps']-reserve
    if remotes and available<=0:raise ValueError('No shared RPM ingress remains for remote streams')
    for host in remotes:cfg['hosts'][host]['budget_mbps']=min(cfg['hosts'][host]['budget_mbps'],available/len(remotes))
    atomic_json(out/'effective-config.json',cfg)
    active=config.bundle(ROOT/cfg['active_calibration']);service=Service(cfg,out/'receiver',active,allow_provisional)
    owners=Owners(cfg,out,names,seconds,record,service);errors=[];interrupted=False;terminal=None;stop_reason=None
    def interrupt(*_):
        nonlocal interrupted;interrupted=True
    before={s:signal.signal(s,interrupt) for s in [signal.SIGINT,signal.SIGTERM]}
    try:
        if record:terminal=EnterInput(sys.stdin)
        service.start()
        if record:service.transition('training')
        owners.start();next_status=0;next_health=0
        print(json.dumps(dict(state='starting',url=f'http://{cfg["bind"]}:{cfg["port"]}',out=str(out),pilot=pilot)),flush=True)
        ready_deadline=min(time.monotonic()+100,owners.budget.deadline)
        failed=[]
        while True:
            if interrupted:raise KeyboardInterrupt
            if time.monotonic()>=next_health:
                failed=owners.health(tolerate=not record);next_health=time.monotonic()+3
            expected={n for n in names if cfg['cameras'][n]['host'] not in failed}
            if not expected:raise RuntimeError('No healthy capture sources')
            if expected<=set(service.cameras):break
            if time.monotonic()>ready_deadline:raise RuntimeError('Not all selected cameras produced observations within100s')
            time.sleep(.25)
        print('TRAINING: move and tilt the board. ENTER starts independent validation.' if record else 'Tracking active; Ctrl-C stops owned capture.',flush=True)
        capture_started=time.monotonic()
        while not interrupted and not owners.budget.expired():
            enforce_cpu_temperature(cfg,'RPM controller runtime')
            if cfg.get('_normalize_exposure'):
                metering={n:c.get('photometry') or {} for n,c in service.status()['cameras'].items()}
                if any(m.get('state')=='hardware_limit' for m in metering.values()):raise RuntimeError('Exposure metering reached a hardware gain limit')
                if set(names)<=set(metering) and all(metering[n].get('state')=='matched' for n in names):break
            if pilot and time.monotonic()-capture_started>=5:break
            if record and terminal.poll():
                if service.phase=='training':service.transition('validation');print('VALIDATION: use new positions/tilts. ENTER finishes.',flush=True)
                else:stop_reason='operator_complete';break
            elif not record:time.sleep(.1)
            if time.monotonic()>=next_status:
                failed=owners.health(tolerate=not record)
                if owners.budget.expired():break
                if failed:
                    with service.lock:
                        for name,camera in service.cameras.items():
                            if cfg['cameras'][name]['host'] in failed:camera['quarantined_reason']='source unit stopped; no automatic restart'
                st=service.status();atomic_json(out/'status.json',st)
                if record:print(json.dumps(dict(phase=service.phase,cameras={n:dict(charuco_corners=c.get('charuco_corners',0),training_keyframes=(c.get('recording') or {}).get('training',0),validation_keyframes=(c.get('recording') or {}).get('validation',0),age_s=c['age_s']) for n,c in st['cameras'].items()})),flush=True)
                next_status=time.monotonic()+3
                if record and any(c['state']=='stale' for c in st['cameras'].values()):raise RuntimeError('Selected camera stale5s')
        stop_reason=stop_reason or ('interrupted' if interrupted else 'time_limit' if owners.budget.expired() else 'completed')
        if record and not pilot and (interrupted or service.phase!='validation'):errors.append('Recording incomplete: missing validation transition or interrupted')
        if cfg.get('_normalize_exposure') and not all((service.status()['cameras'].get(n,{}).get('photometry') or {}).get('state')=='matched' for n in names):
            errors.append('Exposure normalization did not converge for every selected camera')
    except KeyboardInterrupt:
        stop_reason='interrupted';errors.append('Interrupted; recording saved as incomplete')
    except Exception as exc:errors.append(str(exc))
    finally:
        if terminal is not None:
            try:terminal.close()
            except OSError as exc:errors.append('Terminal restoration failed: '+str(exc))
        errors.extend(owners.stop())
        if record:
            atomic_json(out/'phases.json',service.transitions)
        service.close();errors.extend(owners.collect())
        for sig,handler in before.items():signal.signal(sig,handler)
        atomic_json(out/'completion.json',dict(state='failed' if errors else 'complete',errors=errors,interrupted=interrupted,stop_reason=stop_reason or 'error',owners=owners.units))
    if errors:raise RuntimeError('\n'.join(errors))
    if record and solve_after:
        from .calibration import solve
        result=solve(out,cfg,mode,reference,pilot)
        print(json.dumps(dict(state='calibration_saved',accepted=result['accepted'],status=result['status'],report=str(out/'report.html'))),flush=True)
    elif record:print(json.dumps(dict(state='recording_saved',accepted=False,solve_performed=False,out=str(out))),flush=True)
    return out
