#!/usr/bin/env python3
"""Inventory RealSense device/profile/options/calibration without starting streams."""
import argparse
import importlib.metadata
import json
from pathlib import Path
import platform
import sys

import pyrealsense2 as rs

p=argparse.ArgumentParser()
p.add_argument('--out',type=Path,required=True)
a=p.parse_args()
a.out.mkdir(parents=True,exist_ok=False)
result=dict(host=platform.node(),python=sys.version,sdk=importlib.metadata.version('pyrealsense2'),acquisition_started=False,devices=[])
ctx=rs.context()
for dev in ctx.query_devices():
    info={}
    for name,value in rs.camera_info.__members__.items():
        if dev.supports(value):
            try: info[name]=dev.get_info(value)
            except RuntimeError as e: info[name]=dict(error=str(e))
    record=dict(info=info,sensors=[])
    for sensor in dev.query_sensors():
        profiles=[]
        for profile in sensor.get_stream_profiles():
            item=dict(stream=str(profile.stream_type()),index=profile.stream_index(),format=str(profile.format()),fps=profile.fps(),uid=profile.unique_id())
            if profile.is_video_stream_profile():
                video=profile.as_video_stream_profile()
                item.update(width=video.width(),height=video.height())
                if (video.width(),video.height()) in [(1024,768),(1920,1080),(640,480),(1280,720)] and profile.fps()==30:
                    try:
                        intr=video.get_intrinsics()
                        item['intrinsics']=dict(width=intr.width,height=intr.height,ppx=intr.ppx,ppy=intr.ppy,fx=intr.fx,fy=intr.fy,model=str(intr.model),coeffs=list(intr.coeffs))
                    except RuntimeError as e: item['intrinsics_error']=str(e)
            profiles.append(item)
        options=[]
        for opt in sensor.get_supported_options():
            item=dict(name=str(opt),id=int(opt))
            try:
                bounds=sensor.get_option_range(opt)
                item.update(value=sensor.get_option(opt),read_only=sensor.is_option_read_only(opt),description=sensor.get_option_description(opt),range=dict(min=bounds.min,max=bounds.max,step=bounds.step,default=bounds.default))
            except RuntimeError as e:item['error']=str(e)
            options.append(item)
        record['sensors'].append(dict(name=sensor.get_info(rs.camera_info.name),profiles=profiles,options=options))
    try:record['depth_scale_m']=dev.first_depth_sensor().get_depth_scale()
    except RuntimeError as e:record['depth_scale_error']=str(e)
    result['devices'].append(record)
(a.out/'inventory.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(dict(host=result['host'],sdk=result['sdk'],devices=[dict(info=d['info'],sensor_profiles={s['name']:len(s['profiles']) for s in d['sensors']}) for d in result['devices']])))
