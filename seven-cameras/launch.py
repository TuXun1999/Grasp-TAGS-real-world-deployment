#!/usr/bin/env python3
"""Deploy or start two bounded camera nodes and a dashboard on your computer."""
import argparse,datetime,hashlib,json,os,re,shlex,signal,socket,subprocess,tempfile,time,uuid,zipfile
from pathlib import Path,PurePosixPath
from urllib.request import urlopen
from dashboard import Dashboard,serve

ROOT=Path(__file__).resolve().parent


def log_excerpt(path):
    """Return a bounded, deduplicated diagnostic without changing the raw log."""
    window=8192
    try:
        with Path(path).open('rb') as stream:
            stream.seek(0,os.SEEK_END);size=stream.tell();stream.seek(0)
            head=stream.read(window)
            chunks=[head if size<=window else head.rsplit(b'\n',1)[0]]
            if size>window:
                offset=max(window,size-window);stream.seek(offset)
                tail=stream.read(window)
                # The tail may start in the middle of a warning or UTF-8 character.
                chunks.append(tail.split(b'\n',1)[-1] if offset else tail)
    except OSError as e:
        return 'Log unavailable: '+str(e)
    lines=[];seen=set()
    for chunk in chunks:
        for line in chunk.decode('utf-8',errors='replace').splitlines():
            line=re.sub(r'\x1b\[[0-?]*[ -/]*[@-~]','',line).strip()
            # GLib varies the process ID and timestamp on otherwise identical warnings.
            line=re.sub(r'^\*\* \(process:\d+\): (\w+) \*\*: \d\d:\d\d:\d\d(?:\.\d+)?: ',r'\1: ',line)
            if line and line not in seen:lines.append(line);seen.add(line)
    useful=[line for line in lines if not (
        re.match(r'^channel \d+: open failed: connect failed: Connection refused$',line)
        or re.match(r'^Connection to .+ closed\.$',line)
        or (line.startswith('{') and '"state": "starting"' in line))]
    lines=useful or lines
    if len(lines)>6:lines=lines[:3]+lines[-3:]
    return '\n'.join(line if len(line)<=280 else line[:277]+'...' for line in lines) or 'No diagnostic output in the source log.'


def source_failure_message(failure):
    message=f"{failure['source']} exited before controller stop (SSH exit status {failure['exitcode']})."
    return message+'\n  '+failure['diagnostic'].replace('\n','\n  ')+'\nFull log: '+failure['log']


def remote_root(value):
    if not re.fullmatch(r'repos/[A-Za-z0-9_./-]+',value) or '..' in PurePosixPath(value).parts:raise ValueError('Remote root must be a relative repos/ path without ..')
    return value


def ssh(target,args,**kwargs):
    return subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=10',target,shlex.join(args)],check=True,text=True,capture_output=True,**kwargs)


def deploy(target,root):
    manifest=json.loads((ROOT/'manifest.json').read_text())
    for name,digest in manifest['files'].items():
        if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest:
            raise ValueError('Local manifest is stale for '+name+'; run python3 update_manifest.py before deployment')
    # Only declared source/calibration files; never upload local runs or keys.
    with tempfile.TemporaryDirectory() as temp:
        archive=Path(temp)/'source.zip'
        with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
            for name in [*manifest['files'],'manifest.json']:z.write(ROOT/name,name)
        ssh(target,['mkdir','-p',str(PurePosixPath(root).parent)])
        check=ssh(target,['test','!','-e',root])  # Never overwrite an existing checkout/environment.
        upload=root+'.zip'
        subprocess.run(['scp',str(archive),target+':'+upload],check=True)
        code='''import pathlib,zipfile,sys,hashlib,json
p=pathlib.Path(sys.argv[1]);p.mkdir()
with zipfile.ZipFile(str(p)+'.zip') as z:
 for n in z.namelist():
  q=pathlib.PurePosixPath(n)
  if q.is_absolute() or '..' in q.parts:raise ValueError('Invalid archive path')
 z.extractall(p)
for n,d in json.loads((p/'manifest.json').read_text())['files'].items():
 if hashlib.sha256((p/n).read_bytes()).hexdigest()!=d:raise ValueError('Hash mismatch '+n)
for n in ['run-node','setup-node']:(p/n).chmod(0o755)
pathlib.Path(str(p)+'.zip').unlink()
print('Source verified; no cameras started')
'''
        return ssh(target,['python3','-c',code,root]).stdout


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--cs0',default='adam@10.0.0.210');p.add_argument('--cs1',default='cs1@10.0.0.211')
    p.add_argument('--remote-root',default='repos/seven-cameras');p.add_argument('--deploy',action='store_true');p.add_argument('--check',action='store_true');p.add_argument('--ready',action='store_true')
    p.add_argument('--profile',default='original-200-120',choices=['original-200-120','print-175-110']);p.add_argument('--seconds',type=int,default=3600);p.add_argument('--port',type=int,default=8788);p.add_argument('--cs0-port',type=int,default=18880);p.add_argument('--cs1-port',type=int,default=18881);a=p.parse_args()
    try:root=remote_root(a.remote_root)
    except ValueError as e:p.error(str(e))
    targets=dict(cs0=a.cs0,cs1=a.cs1)
    if a.deploy:
        for label,target in targets.items():print(label,deploy(target,root),flush=True)
        print('Next run setup-node on each host, then launch.py --check. No acquisition performed.');return
    if a.check:
        for label,target in targets.items():
            command='cd -- '+shlex.quote(root)+' && exec ./run-node --host '+label+' --check'
            r=ssh(target,['bash','-c',command]);print(label,r.stdout,flush=True)
        return
    if not a.ready:p.error('--ready confirms camera power, scene, optics, installed sizes and no other SDK owners')
    if not 1<=a.seconds<=3600:p.error('--seconds must be1–3600')
    ports=[a.port,a.cs0_port,a.cs1_port]
    if len(set(ports))!=3 or any(not 1024<=n<=65535 for n in ports):p.error('Use3 distinct local ports1024–65535')
    for port in ports:
        with socket.socket() as s:s.bind(('127.0.0.1',port))
    cfg=json.loads((ROOT/'config.json').read_text());bundle=json.loads((ROOT/cfg['calibration']).read_text())
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ');session='xun-'+stamp+'-'+uuid.uuid4().hex[:8]
    out=ROOT/'runs'/session;out.mkdir(parents=True);processes=[];logs=[]
    sources=dict(cs0=f'http://127.0.0.1:{a.cs0_port}',cs1=f'http://127.0.0.1:{a.cs1_port}')
    app=Dashboard(sources,session,bundle,a.profile,cfg['profiles'][a.profile],control=True)
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda *_:app.stop.set())
    commands={};deadline=time.monotonic()+a.seconds;failures=[]
    try:
        for label,target in targets.items():
            # SSH-allocated PTY sends SIGHUP on disconnect; node handles it.
            # The independent5s heartbeat and1h bound also limit orphan capture.
            local=a.cs0_port if label=='cs0' else a.cs1_port
            remote='cd -- '+shlex.quote(root)+' && exec ./run-node '+shlex.join(['--host',label,'--ready','--heartbeat-required','--session',session,'--profile',a.profile,'--seconds',str(a.seconds),'--port','8789','--out','runs/'+session])
            cmd=['ssh','-tt','-o','BatchMode=yes','-o','ExitOnForwardFailure=yes','-o','ConnectTimeout=10','-L',f'127.0.0.1:{local}:127.0.0.1:8789',target,remote]
            log=(out/(label+'.log')).open('wb');logs.append(log);commands[label]=cmd
            processes.append(subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT))
        (out/'launch.json').write_text(json.dumps(dict(session=session,commands=commands,sources=sources,rpm_required=False,profile=a.profile,seconds=a.seconds),indent=2)+'\n')
        # Pollers keep heartbeats alive during SDK startup. Serving the UI also
        # lets an operator see pending/failed sources without inventing frames.
        import threading
        def watch():
            while not app.stop.wait(.2):
                if time.monotonic()>=deadline:app.stop.set()
                else:
                    ended=[dict(source=label,exitcode=code) for label,x in zip(targets,processes) if (code:=x.poll()) is not None]
                    if ended:failures.extend(ended);app.stop.set()
        threading.Thread(target=watch,daemon=True).start()
        serve(app,a.port,a.seconds)
    finally:
        app.close()
        for x in processes:
            if x.stdin:x.stdin.close()
        end=time.monotonic()+45
        for x in processes:
            try:x.wait(max(1,end-time.monotonic()))
            except subprocess.TimeoutExpired:x.terminate()
        for log in logs:log.close()
        for failure in failures:
            path=out/(failure['source']+'.log');failure.update(log=str(path),diagnostic=log_excerpt(path))
        errors=[source_failure_message(failure) for failure in failures]
        (out/'completion.json').write_text(json.dumps(dict(state='failed' if failures else 'stopped',errors=errors,source_failures=failures,source_exitcodes=[x.poll() for x in processes],snapshot=app.snapshot(),rpm_required=False),indent=2)+'\n')
    if failures:raise SystemExit('\n\n'.join(errors)+'\nSession: '+str(out))


if __name__=='__main__':main()
