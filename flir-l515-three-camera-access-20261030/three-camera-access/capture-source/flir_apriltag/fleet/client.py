"""No SDK dependency: subscribe to RPM's timestamped fused estimates."""
import json
from urllib.request import urlopen


class Client:
    def __init__(self,url='http://10.0.0.20:8790'):self.url=url.rstrip('/')
    def get(self,path):
        with urlopen(self.url+path,timeout=5) as response:return json.load(response)
    def status(self):return self.get('/status')
    def tracks(self):return self.get('/tracks')
    def subscribe(self):
        with urlopen(self.url+'/events',timeout=5) as response:
            for line in response:
                if line.startswith(b'data: '):yield json.loads(line[6:])
