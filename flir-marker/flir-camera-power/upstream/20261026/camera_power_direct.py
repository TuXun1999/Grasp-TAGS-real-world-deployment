#!/usr/bin/env python3
"""Control FLIR PoE directly from a wired Linux computer; never invokes SSH."""
import argparse
import getpass
import ipaddress
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import camera_power as power


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('on','off','status'))
    parser.add_argument('--interface',default=os.environ.get('FLIR_SWITCH_INTERFACE'))
    parser.add_argument('--local-ip',default=os.environ.get('FLIR_SWITCH_LOCAL_IP','10.0.0.249'))
    parser.add_argument('--dry-run',action='store_true')
    parser.add_argument('--credentials-stdin',action='store_true',help=argparse.SUPPRESS)
    args=parser.parse_args()
    if not args.interface or '/' in args.interface or not Path('/sys/class/net',args.interface).is_dir():
        parser.error('Set FLIR_SWITCH_INTERFACE to your wired interface (see ip -br link), or use --interface NAME.')
    address=ipaddress.IPv4Address(args.local_ip)
    if address not in ipaddress.IPv4Network('10.0.0.0/16') or str(address) in ('10.0.0.0',power.SWITCH,'10.0.255.255'):
        parser.error('--local-ip must be an unused host address in 10.0.0.0/16, excluding the switch.')
    power.INTERFACE=args.interface
    power.LOCAL_IP=str(address)
    if args.credentials_stdin:
        if os.geteuid()!=0:
            parser.error('Internal helper requires sudo.')
        credentials=json.loads(sys.stdin.read(16384))
        power.local(args.action,args.dry_run,credentials,require_rpm=False)
        return 0
    power.load_environment()
    credentials={'username':os.environ.get('FLIR_SWITCH_USER','admin'),
                 'password':os.environ.get('FLIR_SWITCH_PASSWORD') or getpass.getpass('Switch password: ')}
    command=['sudo','-n','python3',str(Path(__file__).resolve()),args.action,
             '--interface',args.interface,'--local-ip',str(address),'--credentials-stdin']
    if args.dry_run:command.append('--dry-run')
    env=os.environ.copy()
    for key in ('FLIR_SWITCH_USER','FLIR_SWITCH_PASSWORD'):env.pop(key,None)
    return subprocess.run(command,input=json.dumps(credentials),text=True,env=env).returncode


if __name__=='__main__':
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupted)
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('Interrupted; run status before retrying any power change.',file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        print(f'Direct camera power command failed ({type(exc).__name__}): {exc}',file=sys.stderr)
        sys.exit(1)
