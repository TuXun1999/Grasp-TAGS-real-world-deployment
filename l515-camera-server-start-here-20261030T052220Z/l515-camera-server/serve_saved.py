#!/usr/bin/env python3
"""Serve a saved capture only: this module does not load a camera SDK."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import signal
import threading
import time

p=argparse.ArgumentParser()
p.add_argument('--capture',type=Path,required=True)
p.add_argument('--bind',default='10.0.0.211')
p.add_argument('--port',type=int,default=8774)
p.add_argument('--seconds',type=float,default=1800)
a=p.parse_args()
if not 0<a.seconds<=3600:raise SystemExit('Saved viewer requires a bound<=3600s')
status=json.loads((a.capture/'status.json').read_text())
if status['state']!='stopped':raise SystemExit('Expected completed/stopped capture')
html=(Path(__file__).parent/'viewer.html').read_bytes()
calibration=(a.capture/'calibration.json').read_bytes()
images={key:(a.capture/key.lstrip('/')).read_bytes() for key in ['/color.jpg','/depth.jpg']}
ready=status['latest']['ready_ns']

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass
    def do_GET(self):
        if self.client_address[0] not in {'10.0.0.20','10.0.0.211','127.0.0.1'}:
            self.send_error(403);return
        key=self.path.split('?')[0]
        if key=='/':body=html;ctype='text/html; charset=utf-8'
        elif key=='/status':body=json.dumps(dict(status,state='stopped — saved capture',frame_age_s=max(0,(time.monotonic_ns()-ready)/1e9))).encode();ctype='application/json'
        elif key=='/calibration':body=calibration;ctype='application/json'
        elif key in images:body=images[key];ctype='image/jpeg'
        else:self.send_error(404);return
        self.send_response(200);self.send_header('Content-Type',ctype);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(body)));self.end_headers();self.wfile.write(body)

server=ThreadingHTTPServer((a.bind,a.port),Handler)
stop=threading.Event()
for sig in [signal.SIGTERM,signal.SIGINT]:signal.signal(sig,lambda *_:stop.set())
threading.Thread(target=server.serve_forever,daemon=True).start()
print(json.dumps(dict(mode='saved-files-only',capture=str(a.capture),seconds=a.seconds,camera_opened=False)),flush=True)
stop.wait(a.seconds)
server.shutdown();server.server_close()
