#!/usr/bin/env python3
"""Local three-camera UI, forwarding only read-only fleet APIs; never opens SDKs."""
import argparse
import base64
import json
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import signal
import threading
import time
from urllib.error import HTTPError,URLError
from urllib.parse import urlsplit
from client import CameraClient,CAMERAS

class Proxy:
    def __init__(self,url):self.client=CameraClient(url);self.cache=None;self.cache_time=0;self.lock=threading.Lock();self.preview_cache={};self.preview_locks={n:threading.Lock() for n in CAMERAS}
    def status(self):
        with self.lock:
            if self.cache is None or time.monotonic()-self.cache_time>.2:
                self.cache=self.client.status();self.cache_time=time.monotonic()
            return self.cache
    def image(self,camera):
        # Pair exact preview metadata with pixels. A changing preview is omitted,
        # never overlaid with corners from another image.
        with self.preview_locks[camera]:
            cached=self.preview_cache.get(camera)
            if cached and time.monotonic()-cached[0]<.4:return cached[1]
            for _ in range(2):
                before=self.client.status()['cameras'].get(camera,{})
                image=self.client.preview(camera)
                after=self.client.status()['cameras'].get(camera,{})
                seq=before.get('preview_sequence')
                if seq is not None and seq==after.get('preview_sequence'):
                    d=dict(jpeg_b64=base64.b64encode(image).decode(),preview_sequence=seq,
                           preview_tags=before.get('preview_tags',[]),preview_roi=before.get('preview_roi'),
                           display_rotation_deg=before.get('display_rotation_deg',0))
                    self.preview_cache[camera]=(time.monotonic(),d);return d
            raise RuntimeError('Preview changed during read; waiting for a consistent image')

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--url',default='http://10.0.0.20:8790');p.add_argument('--bind',default='127.0.0.1',choices=['127.0.0.1','::1']);p.add_argument('--port',type=int,default=8788);p.add_argument('--seconds',type=int,default=3600);a=p.parse_args()
    if not 1<=a.seconds<=86400:p.error('--seconds must be1–86400')
    proxy=Proxy(a.url);stop=threading.Event()
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*_):pass
        def do_GET(self):
            path=urlsplit(self.path).path;typ='application/json';code=200
            try:
                if path=='/':body=Path(__file__).with_name('ui.html').read_bytes();typ='text/html; charset=utf-8'
                elif path=='/status':body=json.dumps(proxy.status(),allow_nan=False).encode()
                elif path=='/calibration':body=json.dumps(proxy.client.calibration(),allow_nan=False).encode()
                elif path=='/targets':body=json.dumps(proxy.client.targets(),allow_nan=False).encode()
                elif path=='/tracks':body=json.dumps(proxy.status().get('tracks',{}),allow_nan=False).encode()
                elif path=='/room-context':
                    d=proxy.client.get('/room-context');d['camera_transforms']={n:T for n,T in d.get('camera_transforms',{}).items() if n in CAMERAS};body=json.dumps(d,allow_nan=False).encode()
                elif path.startswith('/image/') and path[7:] in CAMERAS:body=json.dumps(proxy.image(path[7:]),allow_nan=False).encode()
                else:self.send_error(404);return
            except (HTTPError,URLError,OSError,ValueError,RuntimeError) as e:
                code=503;body=json.dumps(dict(error=str(e),state='upstream_unavailable',capture_started=False)).encode()
            self.send_response(code);self.send_header('Content-Type',typ);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(body)));self.end_headers()
            try:self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError):pass
    # IPv4 loopback is the tested default. No public binding or SSH tunnel is created.
    if a.bind=='::1':
        import socket
        ThreadingHTTPServer.address_family=socket.AF_INET6
    server=ThreadingHTTPServer((a.bind,a.port),Handler);server.daemon_threads=True
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,lambda *_:stop.set())
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    print(json.dumps(dict(url=f'http://{a.bind}:{a.port}/',upstream=a.url,read_only=True,cameras=CAMERAS,seconds=a.seconds)),flush=True)
    try:stop.wait(a.seconds)
    finally:server.shutdown();server.server_close();thread.join(2)
if __name__=='__main__':main()
