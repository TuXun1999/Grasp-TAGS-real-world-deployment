#!/usr/bin/env python3
"""Generated native images, metric transforms and offline aggregation; no SDK open."""
import copy,json,time
from pathlib import Path
import cv2
import numpy as np
from detector import Detector
from geometry import Camera,tag_points,transform,inverse
from dashboard import Dashboard
from launch import remote_root
ROOT=Path(__file__).resolve().parent


def main():
    cfg=json.loads((ROOT/'config.json').read_text());bundle=json.loads((ROOT/cfg['calibration']).read_text());checks=[];cv2.setNumThreads(2)
    assert len(cfg['cameras'])==7 and set(cfg['cameras'])==set(bundle['cameras'])
    for profile,sizes in cfg['profiles'].items():
        detector=Detector(bundle,sizes)
        for name,c in bundle['cameras'].items():
            w,h=c['intrinsics']['image_size'];gray=np.full((h,w),255,np.uint8)
            for i,identity in enumerate([1,7]):
                marker=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),identity,220)
                x=w//2-260+i*300;y=h//2-110;gray[y:y+220,x:x+220]=marker
            result=detector.process(name,gray)
            assert sorted(t['tag_id'] for t in result['tags'])==[1,7]
            assert all(t['size_m']==sizes[str(t['tag_id'])] for t in result['tags'])
            tc=np.array(c['T_reference_camera']);T=transform([.1,-.1,2,.4,.2,.1]);model=Camera(c['intrinsics'])
            xy=model.project(tag_points(sizes['7']),T);options=model.pose(tag_points(sizes['7']),xy,square=True)
            assert options and options[0]['rms_px']<1e-5
            np.testing.assert_allclose(options[0]['T_camera_target'],T,atol=1e-5)
            np.testing.assert_allclose(inverse(tc)@tc@T,T,atol=1e-8)
            checks.append(dict(profile=profile,camera=name,ids=[t['tag_id'] for t in result['tags']],native_size=[w,h],coordinate_transform='passed'))
    app=Dashboard({'cs0':'http://invalid','cs1':'http://invalid'},'test',bundle,'original-200-120',cfg['profiles']['original-200-120'])
    packet=dict(session='test',state='running',profile=app.profile,tag_sizes_m=app.sizes,calibration_sha256=app.calibration_hash,cameras={'kinect-1':dict(state='receiving',frame_age_s=.01,capture_hz=30,detection_hz=20,preview_sequence=1)},observations={'kinect-1':dict(age_s=.01,fresh=True,tags=[])},errors=[])
    now=time.monotonic();app.accept('cs0',packet,now-.005,now);assert app.snapshot()['observations']['kinect-1']['fresh']
    app.receipts['cs0']=(now-2,.005);s=app.snapshot();assert not s['observations']['kinect-1']['fresh'] and s['cameras']['kinect-1']['capture_hz']==0
    bad=copy.deepcopy(packet);bad['calibration_sha256']='wrong'
    try:app.accept('cs0',bad,now,now)
    except ValueError:pass
    else:raise AssertionError('Calibration mismatch accepted')
    bad=copy.deepcopy(packet);bad['profile']='print-175-110'
    try:app.accept('cs0',bad,now,now)
    except ValueError:pass
    else:raise AssertionError('Wrong scale accepted')
    for path in ['../escape','/absolute','repos/../escape']:
        try:remote_root(path)
        except ValueError:pass
        else:raise AssertionError('Unsafe remote extraction path')
    app.stop.set();assert not app.snapshot()['observations']['kinect-1']['fresh'] and app.snapshot()['cameras']['kinect-1']['capture_hz']==0
    print(json.dumps(dict(state='passed',camera_opened=False,rpm_required=False,native_image_checks=checks,aggregation='passed',stale_state='passed',config_identity='passed'),indent=2))


if __name__=='__main__':main()
