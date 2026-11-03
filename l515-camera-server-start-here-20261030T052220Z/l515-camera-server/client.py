#!/usr/bin/env python3
"""Read-only L515 status/calibration client; Python standard library only."""
import argparse
import json
from urllib.request import urlopen

class L515Client:
    def __init__(self,url='http://127.0.0.1:8774',timeout=5):
        self.url=url.rstrip('/');self.timeout=timeout
    def get(self,path):
        with urlopen(self.url+path,timeout=self.timeout) as response:return response.read()
    def status(self):return json.loads(self.get('/status'))
    def calibration(self):return json.loads(self.get('/calibration'))
    def color_preview(self):return self.get('/color.jpg')
    def depth_preview(self):return self.get('/depth.jpg')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--url',default='http://127.0.0.1:8774');a=p.parse_args()
    c=L515Client(a.url)
    print(json.dumps(dict(status=c.status(),calibration=c.calibration()),indent=2))
