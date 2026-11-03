#!/usr/bin/env python3
"""Build/cache the project-local native stereo producer; no hardware access."""
import fcntl,hashlib,json,os,shutil,subprocess,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
SDK=ROOT/'data/firmware/20261024-5mp-update/runtime/root/opt/spinnaker'
def build():
    sources=[ROOT/'native'/n for n in ['stereo_ptp_capture.cpp','udp_receive_buffer.c','only_camera_network.c']]
    sources += [ROOT/'native/verified_frame_history.hpp',ROOT/'native/frame_identity.hpp',ROOT/'native/checked_boolean.hpp',ROOT/'native/scheduled_sequence.hpp',Path(__file__),SDK/'lib/libSpinnaker.so.4.4.0.246']
    hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    version=subprocess.check_output(['g++','--version'],text=True).splitlines()[0]
    key=hashlib.sha256(json.dumps([hashes,version],sort_keys=True).encode()).hexdigest()[:20]
    base=ROOT/'data/runtime/stereo-ptp';base.mkdir(parents=True,exist_ok=True);dest=base/key
    with (base/'build.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        if not (dest/'manifest.json').exists():
            work=Path(tempfile.mkdtemp(prefix='.building-',dir=base))
            commands=[['g++','-std=c++17','-O2','-pthread',str(sources[0]),'-I',str(SDK/'include'),'-L',str(SDK/'lib'),'-Wl,-rpath,'+str(SDK/'lib'),'-lSpinnaker','-o',str(work/'stereo_ptp_capture')]]
            for name in ['udp_receive_buffer','only_camera_network']:
                commands.append(['gcc','-shared','-fPIC','-O2','-Wall','-Wextra',str(ROOT/'native'/(name+'.c')),'-ldl','-pthread','-o',str(work/(name+'.so'))])
            with (work/'build.log').open('w') as log:
                for cmd in commands:subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,check=True)
            artifacts={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in work.iterdir() if p.name!='build.log'}
            (work/'manifest.json').write_text(json.dumps({'sources':hashes,'compiler':version,'commands':commands,'artifacts':artifacts},indent=2)+'\n')
            work.rename(dest)
        manifest=json.loads((dest/'manifest.json').read_text())
        for name,digest in manifest['artifacts'].items():
            if hashlib.sha256((dest/name).read_bytes()).hexdigest()!=digest:raise RuntimeError('Cached native artifact hash mismatch: '+name)
    return {'directory':str(dest),'executable':str(dest/'stereo_ptp_capture'),'socket_helper':str(dest/'udp_receive_buffer.so'),'interface_filter':str(dest/'only_camera_network.so'),'sdk_library_path':str(SDK/'lib'),'manifest':str(dest/'manifest.json')}
if __name__=='__main__':print(json.dumps(build()))
