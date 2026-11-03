"""Independent FLIR acquisition workers and atomic publication of both readings."""
from dataclasses import dataclass
import fcntl
import math
from pathlib import Path
import signal
import threading
import time
from types import SimpleNamespace

import cv2
import numpy as np

from camera import CAMERAS, SERIAL, atomic_json, import_aravis
from camera_config import CAMERA_GAIN_DB
from marker_pose import TagDetector, load_calibration
from roi_camera import ROICamera
from roi_tracking import FrameRates, SensorRate, TwoTagROIController
from ros_tag_publisher import TagPosePublisher
from goal_snapshot_capture import SnapshotBroker, capture_goal_snapshot, register_snapshot_service

HERE=Path(__file__).resolve().parent


def optical_frame(base, serial):
    return f"{base.removesuffix('_optical_frame')}_{serial}_optical_frame"


@dataclass(frozen=True)
class CameraFrame:
    camera_id: str
    stamp_ns: int
    received: float
    sequence: int
    poses: dict
    roi: tuple
    raw: object = None
    rates: object = None
    mode: str = "STARTING"

    @property
    def complete(self):
        return all(self.poses[name]['valid'] for name in ('object','robot'))


def format_camera_report(role, serial, address, frame, *, now_ns, now, error=None,
                         tracked_category=None):
    """Do not confuse valid BOTH-tag frequency with capture/publishing frequency."""
    prefix=f'[{role} {serial} @ {address}]'
    if frame is None:
        return f'{prefix} '+(f'ERROR: {error}' if error else 'STARTING: waiting for the first camera frame')
    age=(now_ns-frame.stamp_ns)/1e9
    stale=age<0 or age>.5 or now-frame.received>.5
    rates=frame.rates or {}
    def hz(key):
        value=rates.get(key)
        return f'{value:.1f} Hz' if value is not None and math.isfinite(value) and not stale and not error else 'n/a'
    def tag_status(category):
        pose=frame.poses[category]
        tag_id=pose.get('tag_id','?')
        state=('STALE' if stale else 'VALID') if pose.get('valid') else str(pose.get('reason','NOT DETECTED'))
        return f'{category}[{tag_id}]={state}'
    state=f'ERROR: {error}' if error else ('STALE SNAPSHOT' if stale else frame.mode)
    roi=f'{frame.roi[2]}x{frame.roi[3]} at {frame.roi[:2]}'
    if tracked_category is not None:
        return (f'{prefix} sensor={hz("sensor_hz")} | processed={hz("processed_hz")} | '
                f'{tracked_category} pose={hz(tracked_category + "_pose_hz")} | '
                f'{tag_status(tracked_category)} | sample age={age:.3f}s | ROI {roi} | {state}')
    return (f'{prefix} sensor={hz("sensor_hz")} | processed={hz("processed_hz")} | '
            f'valid poses: object={hz("object_pose_hz")}, robot={hz("robot_pose_hz")}, '
            f'BOTH={hz("complete_pose_hz")} | {tag_status("object")}; {tag_status("robot")} | '
            f'sample age={age:.3f}s | ROI {roi} | {state}')


def log_camera_report(logger, message, *, error=None):
    # rclpy caches severity per Python callsite. INFO and ERROR must be
    # separate source lines, even when reports alternate between cameras.
    if error:
        logger.error(message)
    else:
        logger.info(message)


class CaptureWorker:
    """Own one camera/stream/detector; only immutable latest snapshots cross threads."""
    def __init__(self, args, out, stop, wake):
        self.args,self.out,self.stop,self.wake=args,out,stop,wake
        self.tracked_category=args.tracked_category
        if self.tracked_category not in ('object', 'robot'):
            raise ValueError('Each dual-camera worker must track object or robot.')
        self.latest=None;self.lock=threading.Lock();self.sequence=0
        self.error=None;self.restore_errors=[];self.finished=threading.Event()
        self.goal_snapshots=SnapshotBroker()
        self.cal,self.k,self.d,self.model=load_calibration(args.calibration)
        if self.cal.get('serial')!=args.serial or self.cal['image_size']!=list(CAMERAS[args.serial][1]):
            raise ValueError(f"Calibration does not match camera {args.serial}.")
        self.thread=threading.Thread(target=self._run,name=f"flir-{args.serial}",daemon=True)

    def snapshot(self):
        with self.lock:return self.latest

    def _publish(self, poses, stamp_ns, received, roi, raw=None, rates=None, mode="TRACKING"):
        self.sequence+=1
        frame=CameraFrame(self.args.serial,stamp_ns,received,self.sequence,poses,tuple(roi),raw,rates,mode)
        with self.lock:self.latest=frame
        self.wake.set()

    def _run(self):
        from run import selected_pose, unavailable_poses
        cam=lock=None;out_created=False
        rates=FrameRates();sensor=SensorRate()
        last_frame=last_temperature=time.monotonic();last_key=None
        try:
            self.out.mkdir(parents=True,exist_ok=False)
            out_created=True
            atomic_json(self.out/'calibration.json',self.cal)
            settings=self.out/'settings';settings.mkdir()
            lock=open(f'/tmp/flir-roi-sweep-{self.args.serial}.lock','a')
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            cam=ROICamera(self.args,settings);cam.open()
            detector=TagDetector(self.args.tag_family,self.args.tag_size_m)
            tag_id=getattr(self.args,f'{self.tracked_category}_tag_id')
            tag_size=getattr(self.args,f'{self.tracked_category}_tag_size_m')
            controller=TwoTagROIController(cam.shape,self.args.crop_size,cam.offset_increments,cam.dimension_increments,
                                          tracked_category=self.tracked_category)
            while not self.stop.is_set():
                if self.tracked_category=='object':
                    self.goal_snapshots.fulfill(lambda: capture_goal_snapshot(
                        cam, detector, self.args, self.cal, optical_frame(self.args.frame_id,self.args.serial),
                        stopped=self.stop.is_set))
                raw=cam.read();stamp_ns=time.time_ns();now=time.monotonic()
                if now-last_temperature>=1:
                    temperature=cam.c.get_float('DeviceTemperature');last_temperature=now
                    if not math.isfinite(temperature) or temperature>=70:
                        raise RuntimeError('Camera temperature invalid or >=70 C')
                key=(cam.last_frame_id,getattr(cam,'last_timestamp_ns',None))
                if raw is None or key==last_key:
                    self._publish(unavailable_poses(self.args,'NO NEW CAMERA FRAME'),stamp_ns,now,cam.roi,
                                  mode='NO NEW CAMERA FRAME')
                    if now-last_frame>5:
                        raise RuntimeError(f'No new accepted frame for five seconds; ROI={cam.roi}; '
                                           f'last rejection={getattr(cam,"last_rejection",None)}')
                    continue
                last_key=key;last_frame=now;roi=cam.roi
                if raw.shape!=(roi[3],roi[2]):raise RuntimeError('ROI image shape/readback mismatch')
                gray=cv2.cvtColor(raw,cv2.COLOR_BayerRGGB2GRAY)
                tags=detector.detect(gray,self.k,self.d,self.model,self.args.max_rms_px,self.args.min_gap_px,
                                     tag_sizes={tag_id:tag_size},roi_offset=roi[:2],tag_ids=(tag_id,))
                poses=unavailable_poses(self.args,'NOT TRACKED BY THIS CAMERA',cam.last_frame_id)
                poses[self.tracked_category]={**selected_pose(tags,tag_id,self.args.tag_family,tag_size),
                                              'frame_id':cam.last_frame_id}
                desired,mode=controller.update(roi,poses,now)
                values={**rates.add(now,poses),'sensor_hz':sensor.add(cam.last_frame_id,cam.last_timestamp_ns)}
                raw.setflags(write=False)
                self._publish(poses,stamp_ns,now,roi,raw,values,mode)
                if desired!=roi:
                    cam.set_roi(desired);sensor=SensorRate()
        except Exception as exc:
            self.error=f'{type(exc).__name__}: {exc}'
        finally:
            self._publish(unavailable_poses(self.args,'ERROR' if self.error else 'STOPPED'),
                          time.time_ns(),time.monotonic(),
                          getattr(cam,'roi',(0,0,*CAMERAS[self.args.serial][1])),mode=self.error or 'STOPPED')
            if cam:
                try:self.restore_errors=cam.close()
                except Exception as exc:self.restore_errors=[str(exc)]
            if lock:lock.close()
            try:
                if out_created:
                    atomic_json(self.out/'status.json',{'error':self.error,'restore_errors':self.restore_errors,
                                'camera_id':self.args.serial,'state':'failed' if self.error or self.restore_errors else 'stopped',
                                'roi_changes':getattr(cam,'roi_changes',0),'discarded':getattr(cam,'discarded',0),
                                'accepted_frames':getattr(cam,'good',0),'rejected_frames':getattr(cam,'bad',0),
                                'timeouts':getattr(cam,'timeouts',0),
                                'header_y_corrections':getattr(cam,'header_y_corrections',0),
                                'last_rejection':getattr(cam,'last_rejection',None)})
            except Exception as exc:
                self.error=self.error or f'Status write failed: {exc}'
            finally:
                self.finished.set();self.wake.set()


def run_dual(args):
    """Both captures always run; publish every native-frame detection together."""
    from run import overlay, unavailable_poses
    main_serial=args.main_serial or next(serial for serial in CAMERAS if serial!=args.serial)
    if main_serial==args.serial:raise ValueError('Main and secondary camera serials must differ')
    main_address=args.main_camera
    if main_address is None:
        aravis=import_aravis();aravis.update_device_list()
        main_address=next((aravis.get_device_id(i) for i in range(aravis.get_n_devices())
                           if aravis.get_device_serial_nbr(i)==main_serial),None)
        if not main_address:
            raise ValueError(f'Cannot discover main camera {main_serial}; pass --main-camera with its current address/device ID.')
    if main_address==args.camera:raise ValueError('Main and secondary camera addresses must differ')
    fallback_args=SimpleNamespace(**vars(args))
    fallback_args.calibration=args.calibration or (HERE/'calibration.json' if args.serial==SERIAL else HERE/'calibrations'/f'{args.serial}.json')
    main_args=SimpleNamespace(**vars(args))
    main_args.serial,main_args.camera=main_serial,main_address
    main_args.calibration=args.main_calibration or (HERE/'calibration.json' if main_serial==SERIAL else HERE/'calibrations'/f'{main_serial}.json')
    main_args.tracked_category='object'
    fallback_args.tracked_category='robot'
    for config in (main_args,fallback_args):
        if config.gain_db is None:
            config.gain_db=CAMERA_GAIN_DB[config.serial]
    stop=threading.Event();wake=threading.Event()
    workers={config.serial:CaptureWorker(config,args.out/f'camera_{config.serial}',stop,wake)
             for config in (main_args,fallback_args)}
    publisher=None;raw_publishers={};failure=None;started=[];out_created=False
    handlers={sig:signal.signal(sig,lambda *_:stop.set()) for sig in (signal.SIGINT,signal.SIGTERM)}
    old_threads=cv2.getNumThreads();cv2.setNumThreads(args.opencv_threads)
    try:
        publisher=TagPosePublisher(args.object_tag_id,args.tag_family,optical_frame(args.frame_id,main_serial),main_serial,
                     topic=args.topic,status_topic=args.status_topic,robot_tag_id=args.robot_tag_id,tags_topic=args.tags_topic,
                     ros_args=['--ros-args',*args.ros_args] if args.ros_args is not None else [],
                     node_name='flir_dual_camera',multi_camera=True,pose_hold_seconds=args.pose_hold_seconds)
        args.out.mkdir(parents=True,exist_ok=False)
        out_created=True
        atomic_json(args.out/'run.json',{'mode':'dual-camera','main_camera':main_address,'main_serial':main_serial,
                    'fallback_camera':args.camera,'fallback_serial':args.serial,
                    'tracked_tags':{main_serial:'object',args.serial:'robot'},
                    'timestamp_kind':'independent host receive timestamps; cameras are not hardware-synchronized'})
        for serial,worker in workers.items():
            topic=publisher.tags_topic+f'/camera_{serial}'
            raw_publishers[serial]=TagPosePublisher(args.object_tag_id,args.tag_family,optical_frame(args.frame_id,serial),serial,
                          topic=topic+'/object_pose',status_topic=topic+'/status',robot_tag_id=args.robot_tag_id,tags_topic=topic,
                          ros_args=['--ros-args',*args.ros_args] if args.ros_args is not None else [],
                          node_name=f'flir_capture_{serial}',pose_hold_seconds=args.pose_hold_seconds)
            worker.thread.start();started.append(worker)
        register_snapshot_service(publisher, workers[main_serial].goal_snapshots.request)
        publisher.node.get_logger().info(f'Main camera {main_serial} ({main_address}); secondary {args.serial} ({args.camera}).')
        publisher.node.get_logger().info(
            f'Tag-loss hold: {args.pose_hold_seconds:g}s; buffered poses are marked and retain original measurement times. '
            'Rate counters below count real detections only, never buffered repeats.')
        publisher.node.get_logger().info(
            f'Dedicated tracking: MAIN tracks OBJECT tag {args.object_tag_id} only; '
            f'SECONDARY tracks ROBOT tag {args.robot_tag_id} only. '
            'ROI follows the assigned tag; full-frame search occurs only after losing that tag.')
        publisher.node.get_logger().info(
            'Rates: sensor = camera acquisition; processed = images processed; assigned-tag pose = valid measurements. '
            'The other tag is intentionally NOT TRACKED by that camera. n/a = unavailable/stale rates. '
            'The ROS bundle contains both cameras; its topic rate is not either camera\'s valid-pose rate.')
        start=time.monotonic();last_report=last_preview=-math.inf
        raw_sequences={};batch_key=None;windows=set()
        while not stop.is_set() and publisher.context.ok() and time.monotonic()-start<args.seconds:
            publisher.spin_once()
            frames={serial:worker.snapshot() for serial,worker in workers.items()}
            for serial,frame in frames.items():
                if frame is not None and raw_sequences.get(serial)!=frame.sequence:
                    raw_publishers[serial].publish(frame.poses,publisher.stamp_from_ns(frame.stamp_ns))
                    raw_sequences[serial]=frame.sequence
            key=tuple(frame.sequence if frame is not None else None for frame in frames.values())
            if key!=batch_key:
                publisher.publish_cameras([
                    (serial,optical_frame(args.frame_id,serial),frame.stamp_ns if frame else time.time_ns(),
                     frame.poses if frame else unavailable_poses(args,'STARTING'))
                    for serial,frame in frames.items()])
                batch_key=key
            now=time.monotonic()
            if args.report_interval and now-last_report>=args.report_interval:
                for serial,frame in frames.items():
                    worker=workers[serial]
                    message=format_camera_report('MAIN' if serial==main_serial else 'SECONDARY',serial,
                        worker.args.camera,frame,now_ns=time.time_ns(),now=now,error=worker.error,
                        tracked_category=worker.args.tracked_category)
                    log_camera_report(publisher.node.get_logger(),message,error=worker.error)
                last_report=now
            if args.preview and now-last_preview>=1/args.preview_hz:
                for serial,frame in frames.items():
                    if frame is None:continue
                    window=f'FLIR {serial}'
                    if window in windows:
                        try:
                            if cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:
                                stop.set();break
                        except cv2.error:
                            stop.set();break
                    else:
                        cv2.namedWindow(window,cv2.WINDOW_NORMAL);windows.add(window)
                    if frame.raw is not None:
                        worker=workers[serial]
                        image=cv2.cvtColor(frame.raw,cv2.COLOR_BayerRGGB2BGR)
                        shown=overlay(image,frame.poses,worker.k,worker.d,worker.model,frame.roi[:2])
                    else:
                        shown=np.zeros((240,640,3),np.uint8)
                        cv2.putText(shown,frame.mode[:65],(12,80),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,180,255),1)
                    scale=min(1.,900/shown.shape[1]);cv2.imshow(window,cv2.resize(shown,None,fx=scale,fy=scale))
                if cv2.waitKey(1)&255 in (27,ord('q')):break
                last_preview=now
            if all(worker.finished.is_set() for worker in workers.values()):
                raise RuntimeError('Both camera workers stopped; inspect per-camera status.json')
            wake.wait(.01);wake.clear()
    except Exception as exc:
        failure=f'{type(exc).__name__}: {exc}'
        if publisher:publisher.node.get_logger().error(failure)
        else:print(failure)
    finally:
        stop.set()
        # Explicitly invalidate BOTH sources before camera restoration.
        if publisher and publisher.context.ok():
            try:
                publisher.publish_cameras([(serial,optical_frame(args.frame_id,serial),time.time_ns(),
                    unavailable_poses(args,'ERROR' if failure else 'STOPPED')) for serial in workers])
                publisher.flush()
            except Exception as exc:failure=failure or str(exc)
        for pub in raw_publishers.values():
            if pub and pub.context.ok():
                try:pub.publish(unavailable_poses(args,'ERROR' if failure else 'STOPPED'));pub.flush()
                except Exception as exc:failure=failure or str(exc)
        for worker in started:
            worker.thread.join(timeout=10.)
            if worker.thread.is_alive():failure=failure or f'Camera {worker.args.serial} restoration did not finish in 10 s'
            if worker.restore_errors:failure=failure or str(worker.restore_errors)
        for pub in [*raw_publishers.values(),publisher]:
            if pub:
                try:pub.close()
                except Exception as exc:failure=failure or f'ROS cleanup: {exc}'
        if args.preview:
            try:cv2.destroyAllWindows()
            except cv2.error:pass
        cv2.setNumThreads(old_threads)
        for sig,handler in handlers.items():signal.signal(sig,handler)
        if out_created:
            atomic_json(args.out/'status.json',{'state':'failed' if failure else 'stopped','error':failure,
                        'cameras':{serial:{'error':worker.error,'restore_errors':worker.restore_errors}
                                   for serial,worker in workers.items()}})
    return int(failure is not None)
