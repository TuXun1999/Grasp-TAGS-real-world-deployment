"""Temporary per-user permissions for explicitly identified fleet RealSense units."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import subprocess

PRODUCTS={'0ad3','0b64'}  # D415, L515: add models only after inspection.

def nodes_for(serial):
    matches=[]
    for p in Path('/sys/bus/usb/devices').glob('*'):
        if not (p/'serial').exists() or not (p/'idVendor').exists():continue
        if (p/'idVendor').read_text().strip()!='8086':continue
        if (p/'idProduct').read_text().strip() not in PRODUCTS:continue
        if (p/'serial').read_text().strip().lstrip('0').lower()==serial.lstrip('0').lower():matches.append(p)
    if len(matches)!=1:raise RuntimeError(f'Expected exactly one identified USB camera for {serial}')
    usb=matches[0]
    nodes=[Path('/dev/bus/usb')/f"{int((usb/'busnum').read_text()):03d}"/f"{int((usb/'devnum').read_text()):03d}"]
    for cls in ['video4linux','hidraw']:
        for p in (Path('/sys/class')/cls).glob('*'):
            if (p/'device').resolve().is_relative_to(usb.resolve()):nodes.append(Path('/dev')/p.name)
    return usb,nodes

@contextmanager
def access(serials,out,usb_serials=None):
    locks=[]; originals={}; record=[]
    try:
        for serial in sorted(serials):
            lock=Path(f'/tmp/realsense-{serial}.lock').open('w')
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);locks.append(lock)
            usb_serial=(usb_serials or {}).get(serial,serial)
            usb,nodes=nodes_for(usb_serial)
            record.append(dict(serial=serial,usb_serial=usb_serial,parent=str(usb.resolve()),nodes=list(map(str,nodes))))
            for node in nodes:
                if os.access(node,os.R_OK|os.W_OK):continue
                originals[str(node)]=subprocess.check_output(['getfacl','-cp',str(node)],text=True)
                subprocess.run(['sudo','-n','setfacl','-m',f'u:{os.getuid()}:rw',str(node)],check=True,capture_output=True)
        (out/'temporary-access.json').write_text(json.dumps(dict(devices=record,original_acl=originals),indent=2)+'\n')
        yield
    finally:
        errors=[]
        for node,acl in originals.items():
            try:subprocess.run(['sudo','-n','setfacl','--set-file=-',node],input=acl,text=True,check=True,capture_output=True)
            except BaseException as e:errors.append(str(e))
        (out/'access-restored.json').write_text(json.dumps(dict(restored=not errors,errors=errors),indent=2)+'\n')
        for lock in locks:lock.close()
        if errors:raise RuntimeError('Unable to restore temporary camera ACL: '+str(errors))
