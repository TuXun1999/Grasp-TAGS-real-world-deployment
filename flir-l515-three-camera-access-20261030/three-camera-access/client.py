"""Read-only camera client. Python3.10+, standard library only; no SDK ownership."""
import argparse
import json
from urllib.error import HTTPError, URLError
from urllib.request import urlopen

CAMERAS=('flir-5mp','flir-12mp','l515')
class CameraClient:
    def __init__(self,url='http://10.0.0.20:8790',timeout=5):
        self.url=url.rstrip('/');self.timeout=timeout
        if not self.url.startswith(('http://','https://')):raise ValueError('Expected HTTP(S) receiver URL')
    def bytes(self,path):
        with urlopen(self.url+path,timeout=self.timeout) as response:return response.read()
    def get(self,path):return json.loads(self.bytes(path))
    def status(self):
        s=self.get('/status')
        s['cameras']={n:c for n,c in s.get('cameras',{}).items() if n in CAMERAS}
        s['camera_poses']={n:p for n,p in s.get('camera_poses',{}).items() if n in CAMERAS}
        return s
    def calibration(self):
        d=self.get('/calibration');d['cameras']={n:c for n,c in d.get('cameras',{}).items() if n in CAMERAS};return d
    def targets(self):return self.get('/targets')
    def preview(self,camera):
        if camera not in CAMERAS:raise ValueError('Unknown camera')
        return self.bytes('/preview/'+camera)
    def observations(self):
        """Fresh snapshot, not a lossless subscription. Poses are T_reference_tag."""
        s=self.status()
        return {n:dict(state=s['cameras'].get(n,{}).get('state','unavailable'),
                       poses=s['camera_poses'].get(n,[])) for n in CAMERAS}
    def subscribe(self):
        """Central track SSE; timing gates can leave this empty. See observations()."""
        with urlopen(self.url+'/events',timeout=self.timeout) as response:
            for line in response:
                if line.startswith(b'data: '):yield json.loads(line[6:])

def main():
    p=argparse.ArgumentParser();p.add_argument('--url',default='http://10.0.0.20:8790');p.add_argument('--camera',choices=CAMERAS);p.add_argument('--save-jpeg');a=p.parse_args();c=CameraClient(a.url)
    if a.save_jpeg:
        if not a.camera:p.error('--save-jpeg requires --camera')
        from pathlib import Path
        dest=Path(a.save_jpeg)
        with dest.open('xb') as f:f.write(c.preview(a.camera))
    print(json.dumps(c.observations(),indent=2))
if __name__=='__main__':main()
