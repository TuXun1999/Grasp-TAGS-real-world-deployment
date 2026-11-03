#!/usr/bin/env python3
"""Publish calibrated AprilTag poses from one or both independently captured cameras."""
import argparse
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

# Optional extracted Aravis runtime; set environment before loading native libs.
if os.environ.get('FLIR_ARAVIS_RUNTIME') and not os.environ.get('_FLIR_RUNTIME_READY'):
    lib=Path(os.environ['FLIR_ARAVIS_RUNTIME']).resolve()
    if not lib.is_dir():
        raise SystemExit('FLIR_ARAVIS_RUNTIME must name the directory containing libaravis')
    env=os.environ.copy()
    for key,value in [('LD_LIBRARY_PATH',str(lib)),('GI_TYPELIB_PATH',str(lib/'girepository-1.0'))]:
        env[key]=value+(os.pathsep+env[key] if env.get(key) else '')
    env['_FLIR_RUNTIME_READY']='1'
    os.execve(sys.executable,[sys.executable,*sys.argv],env)

import cv2
import numpy as np
HERE=Path(__file__).resolve().parent
if str(HERE.parent) not in sys.path:
    sys.path.append(str(HERE.parent))
from camera_config import CAMERA_ADDRESSES, CAMERA_GAIN_DB, MAIN_CAMERA_ID, SECONDARY_CAMERA_ID
from camera import CAMERAS, SERIAL, atomic_json, import_aravis
from roi_camera import ROICamera
from roi_tracking import CROP_SIZES, FrameRates, SensorRate, TwoTagROIController
from marker_pose import FAMILIES, TagDetector, load_calibration, project
from ros_tag_publisher import TagPosePublisher
from goal_snapshot_capture import capture_goal_snapshot, register_snapshot_service



def utc():
    return datetime.now(timezone.utc).isoformat()


def selected_pose(detections, tag_id, tag_family, tag_size_m):
    tags=[t for t in detections if t['tag_id']==tag_id]
    if not tags:
        return {'valid':False,'reason':'TAG NOT FOUND','tag_id':tag_id,
                'family':tag_family,'tag_size_m':tag_size_m}
    if len(tags)>1:
        return {'valid':False,'reason':'DUPLICATE TAG ID','tag_id':tag_id,
                'family':tag_family,'tag_size_m':tag_size_m,'count':len(tags)}
    return tags[0]


def unavailable_poses(args, reason, frame_id=None):
    return {category:{'valid':False,'reason':reason,'tag_id':tag_id,
                      'family':args.tag_family,'tag_size_m':size,'frame_id':frame_id}
            for category,tag_id,size in (
                ('object',args.object_tag_id,args.object_tag_size_m),
                ('robot',args.robot_tag_id,args.robot_tag_size_m))}


def overlay(image, poses, k, d, model, roi_offset=(0, 0)):
    display=image.copy()
    offset=np.asarray(roi_offset)
    for row,(category,pose) in enumerate(poses.items()):
        color=(70,220,70) if pose['valid'] else (0,180,255)
        if 'corners_px' in pose:
            cv2.polylines(display,[np.rint(np.asarray(pose['corners_px'])-offset).astype(np.int32)],True,color,3)
        if pose['valid']:
            size=pose['tag_size_m']
            obj=np.array([[0.,0,0],[size*.3,0,0],[0,size*.3,0],[0,0,size*.3]])
            uv=project(obj,np.array(pose['rvec']),np.array(pose['tvec_m']),k,d,model)-offset
            if np.isfinite(uv).all() and np.max(np.abs(uv))<1e6:
                uv=np.rint(uv).astype(int)
                for j,c in enumerate([(0,0,255),(0,255,0),(255,0,0)],1):
                    cv2.line(display,tuple(uv[0]),tuple(uv[j]),c,4)
            detail='xyz(m)='+str([round(v,3) for v in pose['tvec_m']])
        else:
            detail=pose['reason']
        label=f"{category} tag {pose['tag_id']}: {detail}"
        cv2.putText(display,label,(25,50+50*row),cv2.FONT_HERSHEY_SIMPLEX,1,color,2)
    return display


def main(argv=None):
    ap=argparse.ArgumentParser(description=__doc__)
    mode=ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--list',action='store_true',help='Discover cameras; no acquisition')
    mode.add_argument('--live',action='store_true',help='Capture after physical readiness and optics checks')
    mode.add_argument('--image',type=Path,help='Publish a pose from one image; no camera access')
    ap.add_argument('--camera',help='Single/secondary camera address; defaults to the configured IP for its serial')
    ap.add_argument('--dual-camera',action='store_true',help='Main tracks object only; secondary tracks robot only; publish both native readings')
    ap.add_argument('--main-camera',help=f'Main camera address; default {CAMERA_ADDRESSES[MAIN_CAMERA_ID]}')
    ap.add_argument('--main-serial',choices=CAMERAS,default=MAIN_CAMERA_ID,help='Main serial; default 19476401')
    ap.add_argument('--main-calibration',type=Path,help='Preferred camera intrinsics; defaults to its matching supplied file')
    ap.add_argument('--serial',choices=CAMERAS,help='Single/secondary serial; defaults to 19476401 single, 21440326 dual')
    ap.add_argument('--interface',help='Optional local wired IPv4 address (not interface name)')
    ap.add_argument('--calibration',type=Path,help='Defaults to the calibration for --serial; unchanged optics only')
    ap.add_argument('--object-tag-id',type=int,help='AprilTag ID rigidly attached to the object')
    ap.add_argument('--robot-tag-id',type=int,help='AprilTag ID rigidly attached to the robot')
    ap.add_argument('--tag-family',choices=FAMILIES,default='tag36h11')
    ap.add_argument('--tag-size-m',type=float,default=.2,help='Shared black-square side in metres, unless overridden per tag')
    ap.add_argument('--object-tag-size-m',type=float,help='Object tag black-square side in metres')
    ap.add_argument('--robot-tag-size-m',type=float,help='Robot tag black-square side in metres')
    ap.add_argument('--seconds',type=float,default=300,help='Bounded live runtime, maximum 3600 s')
    ap.add_argument('--hz','--fps',dest='fps',type=float,default=0.,help='Camera rate cap; 0 disables the limiter')
    ap.add_argument('--resolution','--crop-size',dest='crop_size',type=int,choices=CROP_SIZES,default=512,
                    help='Minimum hardware ROI side; encloses both tags or the one detected tag; 0 keeps full frame')
    ap.add_argument('--roi-search-interval',type=float,default=2.,
                    help='Single-camera mode: full-frame search interval for the missing tag; dual mode searches only after losing its assigned tag')
    ap.add_argument('--pose-hold-seconds',type=float,default=.5,
                    help='Publish marked last-known poses during TAG NOT FOUND for this many seconds; default 0.5, 0 disables')
    ap.add_argument('--exposure-us',type=float,default=20000)
    ap.add_argument('--gain-db',type=float,
                    help=f'Override absolute manual gain for both cameras; defaults by serial: 5 MP {CAMERA_GAIN_DB[MAIN_CAMERA_ID]:g} dB, 12 MP {CAMERA_GAIN_DB[SECONDARY_CAMERA_ID]:g} dB')
    ap.add_argument('--max-rms-px',type=float,default=2.)
    ap.add_argument('--min-gap-px',type=float,default=.1)
    ap.add_argument('--preview',action='store_true',help='Optional desktop preview; Q/Esc stops')
    ap.add_argument('--preview-hz',type=float,default=10.,help='Limit preview work independently of pose publishing')
    ap.add_argument('--opencv-threads',type=int,default=2)
    ap.add_argument('--report-interval',type=float,default=1.,help='Rate/timing log interval in seconds; 0 disables')
    ap.add_argument('--tags-topic',help='TagPoseArray (single) or MultiCameraTagPoseArray (dual) topic; default /flir/FAMILY/tags')
    ap.add_argument('--topic',help='Legacy object PoseStamped topic')
    ap.add_argument('--status-topic',help='Legacy object DiagnosticArray topic')
    ap.add_argument('--frame-id',default='flir_camera_optical_frame',help='Camera optical frame: X right, Y down, Z forward')
    ap.add_argument('--out',type=Path,default=Path('runs')/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ'),
                    help='Camera run metadata; requested goal snapshots are saved by the robot runner')
    ap.add_argument('--ros-args',nargs=argparse.REMAINDER,help='ROS arguments/remappings; place these last')
    args=ap.parse_args(argv)
    if args.list:
        A=import_aravis(); A.update_device_list()
        for i in range(A.get_n_devices()):
            print(json.dumps({'device_id':A.get_device_id(i),'serial':A.get_device_serial_nbr(i),
                              'model':A.get_device_model(i),'address':A.get_device_address(i)}))
        return 0
    args.serial = args.serial or (SECONDARY_CAMERA_ID if args.dual_camera else MAIN_CAMERA_ID)
    args.camera = args.camera or CAMERA_ADDRESSES[args.serial]
    args.main_camera = args.main_camera or CAMERA_ADDRESSES[args.main_serial]
    if args.object_tag_id is None or args.robot_tag_id is None:
        ap.error('--object-tag-id and --robot-tag-id are required for capture')
    if min(args.object_tag_id,args.robot_tag_id)<0 or args.object_tag_id==args.robot_tag_id:
        ap.error('object and robot tag IDs must be distinct, nonnegative integers')
    args.object_tag_size_m = args.object_tag_size_m if args.object_tag_size_m is not None else args.tag_size_m
    args.robot_tag_size_m = args.robot_tag_size_m if args.robot_tag_size_m is not None else args.tag_size_m
    for key in ['tag_size_m','object_tag_size_m','robot_tag_size_m','seconds','exposure_us','max_rms_px','min_gap_px','preview_hz']:
        if not math.isfinite(getattr(args,key)) or getattr(args,key)<=0:
            ap.error(key+' must be finite and positive')
    if args.gain_db is not None and not math.isfinite(args.gain_db):ap.error('gain-db must be finite')
    if not math.isfinite(args.fps) or not 0<=args.fps<=250:ap.error('hz/fps must be finite and between 0 and 250')
    if not math.isfinite(args.report_interval) or args.report_interval<0:ap.error('report-interval must be finite and nonnegative')
    if not math.isfinite(args.roi_search_interval) or args.roi_search_interval<0:
        ap.error('roi-search-interval must be finite and nonnegative')
    if not math.isfinite(args.pose_hold_seconds) or args.pose_hold_seconds<0:
        ap.error('pose-hold-seconds must be finite and nonnegative')
    if args.opencv_threads<1:ap.error('opencv-threads must be positive')
    if args.seconds>3600:ap.error('seconds must be <=3600')
    if args.preview and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        ap.error('--preview requires a desktop display')
    if args.dual_camera:
        if not args.live:ap.error('--dual-camera requires --live')
        from dual_camera import run_dual
        return run_dual(args)
    if args.gain_db is None:
        args.gain_db=CAMERA_GAIN_DB[args.serial]
    if args.calibration is None:
        args.calibration=HERE/'calibration.json' if args.serial==SERIAL else HERE/'calibrations'/f'{args.serial}.json'
    cal,k,d,model=load_calibration(args.calibration)
    if args.live and (cal.get('serial')!=args.serial or cal['image_size']!=list(CAMERAS[args.serial][1])):
        ap.error('Live calibration must match the selected serial and native full-sensor dimensions')
    detector=TagDetector(args.tag_family,args.tag_size_m)
    stopping=False
    def stop(_sig,_frame):
        nonlocal stopping
        stopping=True
    old_handlers={sig:signal.signal(sig,stop) for sig in (signal.SIGINT,signal.SIGTERM)}
    cam=lock=publisher=controller=None;frames=valid=0;failure=None;restore_errors=[];out_created=False
    start=last_frame=last_temp=time.monotonic()
    last_report=last_preview=-math.inf
    rates=FrameRates();sensor_rate=SensorRate();rate_snapshot={};last_capture_key=None
    old_threads=cv2.getNumThreads();cv2.setNumThreads(args.opencv_threads)
    try:
        publisher=TagPosePublisher(args.object_tag_id,args.tag_family,args.frame_id,args.serial,
                                   topic=args.topic,status_topic=args.status_topic,
                                   robot_tag_id=args.robot_tag_id,tags_topic=args.tags_topic,
                                   pose_hold_seconds=args.pose_hold_seconds,
                                   ros_args=['--ros-args',*args.ros_args] if args.ros_args is not None else [])
        args.out.mkdir(parents=True,exist_ok=False);out_created=True
        atomic_json(args.out/'calibration.json',cal)
        atomic_json(args.out/'run.json',{'started_utc':utc(),'parameters':{k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()},
                                       'opencv':cv2.__version__,'numpy':np.__version__,
                                       'timestamp_kind':'host frame receive time, not synchronized sensor time'})
        publisher.node.get_logger().info(
            f'Tags: {publisher.array_publisher.topic_name}; object ID: {args.object_tag_id}; '
            f'robot ID: {args.robot_tag_id}; frame: {args.frame_id}')
        publisher.node.get_logger().info(f'Tag-loss hold: {args.pose_hold_seconds:g}s; buffered poses retain original measurement timestamps.')
        publisher.publish(unavailable_poses(args,'STARTING'))
        if args.live:
            lock=open('/tmp/flir-roi-sweep-'+args.serial+'.lock','a')
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            settings=args.out/'settings';settings.mkdir()
            cam=ROICamera(args,settings);cam.open()
            controller=TwoTagROIController(cam.shape,args.crop_size,cam.offset_increments,cam.dimension_increments,
                                          reacquire_interval_s=args.roi_search_interval)
            register_snapshot_service(publisher, lambda: capture_goal_snapshot(
                cam, detector, args, cal, args.frame_id, stopped=lambda: stopping))
        if args.preview:cv2.namedWindow('FLIR marker pose',cv2.WINDOW_NORMAL)
        while not stopping and publisher.context.ok() and time.monotonic()-start<args.seconds:
            publisher.spin_once()
            cycle_start=time.monotonic()
            image=None
            if args.live:
                raw=cam.read()
                stamp=publisher.now()
                read_end=time.monotonic()
                if time.monotonic()-last_temp>=1:
                    cam.temperature=cam.c.get_float('DeviceTemperature');last_temp=time.monotonic()
                    if not math.isfinite(cam.temperature) or cam.temperature>=70:
                        raise RuntimeError('Temperature stop: invalid reading or >=70 C')
                if raw is None:
                    publisher.publish(unavailable_poses(args,'NO CURRENT FRAME'),stamp)
                    if time.monotonic()-last_frame>5:raise RuntimeError('No complete frame for five seconds')
                    continue
                capture_key=(cam.last_frame_id,cam.last_timestamp_ns)
                if capture_key==last_capture_key:
                    publisher.publish(unavailable_poses(args,'REPEATED CAMERA FRAME'),stamp)
                    if time.monotonic()-last_frame>5:raise RuntimeError('No new frame for five seconds')
                    continue
                last_capture_key=capture_key
                roi=cam.roi
                if raw.shape!=(roi[3],roi[2]):raise ValueError('ROI image dimensions do not match hardware readback')
                # Avoid a full BGR conversion/allocation on the pose-only path.
                convert_start=time.monotonic()
                gray=cv2.cvtColor(raw,cv2.COLOR_BayerRGGB2GRAY)
            else:
                image=cv2.imread(str(args.image))
                stamp=publisher.now()
                if image is None:raise ValueError('Cannot read image '+str(args.image))
                read_end=time.monotonic()
                if [image.shape[1],image.shape[0]]!=cal['image_size']:
                    raise ValueError('Image dimensions do not match calibration; no implicit resizing')
                roi=(0,0,*cal['image_size'])
                convert_start=time.monotonic()
                gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
            last_frame=time.monotonic()
            detect_start=time.monotonic()
            detections=detector.detect(
                gray,k,d,model,
                args.max_rms_px,args.min_gap_px,
                tag_sizes={args.object_tag_id:args.object_tag_size_m,
                           args.robot_tag_id:args.robot_tag_size_m},roi_offset=roi[:2])
            detect_end=time.monotonic()
            poses={category:selected_pose(detections,tag_id,args.tag_family,size)
                   for category,tag_id,size in (
                       ('object',args.object_tag_id,args.object_tag_size_m),
                       ('robot',args.robot_tag_id,args.robot_tag_size_m))}
            frame_id=cam.last_frame_id if cam else None
            poses={category:{**pose,'frame_id':frame_id} for category,pose in poses.items()}
            desired,tracking_mode=(controller.update(roi,poses,detect_end) if controller else (roi,'OFFLINE'))
            # One-shot image mode needs time for ROS discovery, but never
            # refresh the image timestamp or keep replaying the same pose.
            if not args.live:
                deadline=min(start+args.seconds,time.monotonic()+2.0)
                while not stopping and time.monotonic()<deadline and publisher.array_publisher.get_subscription_count()==0:
                    publisher.spin_once(timeout_sec=0.05)
            if stopping:break
            publish_start=time.monotonic()
            publisher.publish(poses,stamp)
            publish_end=time.monotonic()
            frames+=1;valid+=sum(int(pose['valid']) for pose in poses.values())
            rate_snapshot={**rates.add(publish_end,poses),
                           'sensor_hz':sensor_rate.add(cam.last_frame_id,cam.last_timestamp_ns) if cam else 0.,
                           'roi':list(roi),'mode':tracking_mode,
                           'timing_ms':{'read':(read_end-cycle_start)*1000,
                                        'convert':(detect_start-convert_start)*1000,
                                        'detect_pose':(detect_end-detect_start)*1000,
                                        'publish':(publish_end-publish_start)*1000,
                                        'preview':0.,'roi_change':0.,
                                        'receive_to_publish':(publish_end-read_end)*1000}}
            if args.report_interval and publish_end-last_report>=args.report_interval:
                publisher.node.get_logger().info(
                    f"ROI {roi[2]}x{roi[3]} at {roi[:2]} | camera {rate_snapshot['sensor_hz']:.1f} Hz | "
                    f"processed/published {rate_snapshot['processed_hz']:.1f} Hz | "
                    f"valid object {rate_snapshot['object_pose_hz']:.1f}, robot {rate_snapshot['robot_pose_hz']:.1f}, "
                    f"BOTH {rate_snapshot['complete_pose_hz']:.1f} Hz | "
                    f"detection {rate_snapshot['timing_ms']['detect_pose']:.1f} ms | {tracking_mode}")
                last_report=publish_end
            if not args.live or (args.preview and publish_end-last_preview>=1/args.preview_hz):
                preview_start=time.monotonic()
                if image is None:image=cv2.cvtColor(raw,cv2.COLOR_BayerRGGB2BGR)
                shown=overlay(image,poses,k,d,model,roi[:2])
                if not args.live:cv2.imwrite(str(args.out/'annotated.png'),shown)
                if args.preview:
                    scale=min(1.,1280/shown.shape[1]);cv2.imshow('FLIR marker pose',cv2.resize(shown,None,fx=scale,fy=scale))
                    if cv2.waitKey(1)&255 in (27,ord('q')):break
                    try:
                        if cv2.getWindowProperty('FLIR marker pose',cv2.WND_PROP_VISIBLE)<1:break
                    except cv2.error:break
                last_preview=time.monotonic()
                rate_snapshot['timing_ms']['preview']=(last_preview-preview_start)*1000
            if cam and desired!=roi:
                roi_start=time.monotonic()
                cam.set_roi(desired)
                rate_snapshot['timing_ms']['roi_change']=(time.monotonic()-roi_start)*1000
                sensor_rate=SensorRate()
            if not args.live:
                publisher.flush()
                break
    except Exception as exc:
        failure=f'{type(exc).__name__}: {exc}'
        print(failure,file=sys.stderr)
    finally:
        # Publish invalidation before potentially slow camera restoration.
        if publisher is not None and publisher.context.ok():
            try:
                publisher.publish(unavailable_poses(args,'ERROR' if failure else 'STOPPED'))
                publisher.flush()
            except Exception as exc:
                if failure is None:failure=f'ROS shutdown: {exc}'
        if cam:
            try:restore_errors=cam.close()
            except Exception as exc:restore_errors=[str(exc)]
        if lock:lock.close()
        if args.preview:
            try:cv2.destroyAllWindows()
            except cv2.error:pass
        cv2.setNumThreads(old_threads)
        try:
            if publisher is not None:publisher.close()
        except Exception as exc:
            if failure is None:failure=f'ROS cleanup: {exc}'
        finally:
            for sig,handler in old_handlers.items():signal.signal(sig,handler)
        if out_created:
            atomic_json(args.out/'status.json',{'finished_utc':utc(),'state':'failed' if failure or restore_errors else 'stopped',
                                              'frames':frames,'valid_poses':valid,'error':failure,'restore_errors':restore_errors,
                                              'rates_and_timing':rate_snapshot,
                                              'roi_changes':getattr(cam,'roi_changes',0),
                                              'discarded_frames':getattr(cam,'discarded',0),
                                              'rejected_payloads':getattr(cam,'bad_payloads',0),
                                              'header_y_corrections':getattr(cam,'header_y_corrections',0)})
        if restore_errors:print('SETTING RESTORATION ERRORS: '+str(restore_errors),file=sys.stderr)
    return 1 if failure or restore_errors else 0


if __name__=='__main__':
    raise SystemExit(main())
