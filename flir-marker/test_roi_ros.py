"""Real ROS DDS delivery of synthetic camera poses; no camera or Spot access."""
import os
from pathlib import Path
import sys
import time
import unittest

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
if '/usr/lib/python3/dist-packages' not in sys.path:sys.path.append('/usr/lib/python3/dist-packages')
from camera_config import CAMERA_ADDRESSES, MAIN_CAMERA_ID as MAIN, SECONDARY_CAMERA_ID as SECONDARY
from camera_pose_fusion import MainCameraPoseFusion
from camera_tag_pose import CameraPoseUnavailable, CameraTagPoseSubscriber
from ros_tag_publisher import TagPosePublisher
from dual_camera import log_camera_report

try:
    import rclpy
    from flir_tag_msgs.msg import MultiCameraTagPoseArray
    ROS_AVAILABLE=True
except ImportError:
    ROS_AVAILABLE=False

FRAMES={serial:f'flir_camera_{serial}_optical_frame' for serial in (MAIN,SECONDARY)}


def poses(frame_id=1,*,camera=MAIN,missing=()):
    offset=0. if camera==MAIN else -1.
    return {name:dict(valid=name not in missing,tag_id=tag_id,family='tag36h11',tag_size_m=size,
                     rvec=[0.,0.,0.],tvec_m=[x+offset,0.,2.],frame_id=frame_id,
                     reason='TAG NOT FOUND' if name in missing else 'TRACKING')
            for name,tag_id,size,x in (('object',7,.2,1.),('robot',1,.12,0.))}


def wait_until(predicate,timeout=2.):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        if predicate():return
        time.sleep(.005)
    raise AssertionError('Timed out waiting for synthetic ROS data')


@unittest.skipUnless(ROS_AVAILABLE,'Build/source ROS Jazzy and flir_tag_msgs first')
class TwoTagROSTests(unittest.TestCase):
    def test_single_camera_brief_loss_holds_only_missing_tag_with_original_measurement_time(self):
        topic=f'/flir/single_hold_test_{os.getpid()}/tags'
        with CameraTagPoseSubscriber(7,1,topic=topic) as reader:
            publisher=TagPosePublisher(7,'tag36h11','flir_camera_optical_frame',MAIN,robot_tag_id=1,
                                       tags_topic=topic,pose_hold_seconds=.2)
            try:
                wait_until(lambda:publisher.array_publisher.get_subscription_count()>0)
                first=publisher.now();publisher.publish(poses(),first)
                original=reader.wait_for_pose(2.,require_fresh=True)
                publisher.publish(poses(2,missing=('object',)))
                wait_until(lambda:reader.read(require_complete=False).frame_id==2)
                held=reader.read()
                self.assertTrue(held.object.buffered);self.assertFalse(held.object.detected)
                self.assertTrue(held.robot.detected);self.assertFalse(held.robot.buffered)
                self.assertEqual(held.object.stamp_ns,original.object.stamp_ns)
                self.assertGreater(held.robot.stamp_ns,original.robot.stamp_ns)
                np.testing.assert_array_equal(held.object.T_camera_tag,original.object.T_camera_tag)
                # The receiver can independently disable publisher-side holds.
                reader.max_hold_age_s=0.
                with self.assertRaises(CameraPoseUnavailable):reader.read()
                self.assertFalse(reader.read_all(require_complete=False)[MAIN].object.usable)
            finally:publisher.close()

    def test_single_camera_contract_is_unchanged_and_new_partial_invalidates_old_pose(self):
        topic=f'/flir/single_roi_test_{os.getpid()}/tags'
        with CameraTagPoseSubscriber(7,1,topic=topic) as reader:
            publisher=TagPosePublisher(7,'tag36h11','flir_camera_optical_frame',MAIN,robot_tag_id=1,
                                       tags_topic=topic,pose_hold_seconds=0.)
            try:
                wait_until(lambda:publisher.array_publisher.get_subscription_count()>0)
                stamp=publisher.now();publisher.publish(poses(),stamp)
                frame=reader.wait_for_pose(2.)
                self.assertEqual(frame.camera_id,MAIN)
                self.assertEqual(frame.stamp_ns,stamp.sec*1_000_000_000+stamp.nanosec)
                np.testing.assert_allclose(frame.object.T_camera_tag[:3,3],[1.,0.,2.])
                publisher.publish(poses(2,missing=('robot',)))
                wait_until(lambda:reader.read(require_complete=False).frame_id==2)
                self.assertIsNone(reader.read(require_complete=False).robot.T_camera_tag)
                with self.assertRaises(CameraPoseUnavailable):reader.read()
            finally:publisher.close()


@unittest.skipUnless(ROS_AVAILABLE,'Build/source ROS Jazzy and flir_tag_msgs first')
class DualCameraROSTests(unittest.TestCase):
    def test_dedicated_tags_fuse_in_main_frame_and_hold_only_the_assigned_tag(self):
        from high_level_policy_spot import read_preparation_poses
        reader,publisher=self.setup_pair(hold_seconds=.5)
        main=poses(missing=('robot',))
        secondary=poses(camera=SECONDARY,missing=('object',))
        main['robot']['reason']=secondary['object']['reason']='NOT TRACKED BY THIS CAMERA'
        self.publish(publisher,main,secondary)
        wait_until(lambda:len(reader.read_all(require_complete=False))==2)
        transform=np.eye(4);transform[0,3]=1.
        fusion=MainCameraPoseFusion(CAMERA_ADDRESSES[MAIN],CAMERA_ADDRESSES[SECONDARY],FRAMES,
                                   main_T_secondary=transform)
        pair=fusion.fuse(reader.read_all(require_complete=False))
        self.assertTrue(pair.fresh_complete)
        self.assertEqual(pair.object.camera_id,MAIN);self.assertEqual(pair.robot.camera_id,SECONDARY)
        self.assertEqual(pair.camera_frame,FRAMES[MAIN])
        np.testing.assert_allclose(pair.object.T_camera_tag[:3,3],[1.,0.,2.])
        np.testing.assert_allclose(pair.robot.T_camera_tag[:3,3],[0.,0.,2.])
        readings=reader.read_all(require_complete=False)
        self.assertFalse(readings[MAIN].robot.usable)
        self.assertFalse(readings[SECONDARY].object.usable)
        self.assertTrue(read_preparation_poses(reader,fusion).fresh_complete)
        lost=poses(2,missing=('object','robot'))
        lost['robot']['reason']='NOT TRACKED BY THIS CAMERA'
        secondary={name:dict(pose,frame_id=2) for name,pose in secondary.items()}
        self.publish(publisher,lost,secondary)
        wait_until(lambda:reader.read_all(require_complete=False)[MAIN].frame_id==2)
        pair=fusion.fuse(reader.read_all(require_complete=False))
        self.assertTrue(pair.object.buffered);self.assertTrue(pair.robot.detected)
        self.assertFalse(reader.read_all(require_complete=False)[MAIN].robot.buffered)
        reader.max_hold_age_s=0.
        with self.assertRaisesRegex(CameraPoseUnavailable,'object tag is missing/stale'):
            fusion.fuse(reader.read_all(require_complete=False))

    def test_alternating_report_severities_use_distinct_real_ros_log_callsites(self):
        _,publisher=self.setup_pair()
        logger=publisher.node.get_logger().get_child('severity_regression')
        for error in (None,'synthetic camera failure',None,'synthetic camera failure',None):
            log_camera_report(logger,'Synthetic report for logging regression test',error=error)
        # A single reused callsite raises ValueError on the first ERROR report.
        self.assertEqual(len(logger.contexts),2)

    def setup_pair(self,hold_seconds=0.):
        topic=f'/flir/dual_roi_test_{os.getpid()}_{self._testMethodName}/tags'
        reader=CameraTagPoseSubscriber(7,1,topic=topic,camera_sources=FRAMES,max_age_s=.5)
        self.addCleanup(reader.close)
        publisher=TagPosePublisher(7,'tag36h11',FRAMES[MAIN],MAIN,robot_tag_id=1,
                                   tags_topic=topic,node_name='dual_test',multi_camera=True,pose_hold_seconds=hold_seconds)
        self.addCleanup(publisher.close)
        wait_until(lambda:publisher.array_publisher.get_subscription_count()>0)
        return reader,publisher

    def publish(self,publisher,main=None,secondary=None,stamps=None):
        now=time.time_ns()
        stamps=stamps or {MAIN:now,SECONDARY:now-1_000_000}
        publisher.publish_cameras([(MAIN,FRAMES[MAIN],stamps[MAIN],main or poses()),
                                    (SECONDARY,FRAMES[SECONDARY],stamps[SECONDARY],secondary or poses(camera=SECONDARY))])
        return stamps

    def test_batch_preserves_two_native_frames_capture_stamps_and_partial_detections(self):
        reader,publisher=self.setup_pair()
        stamps=self.publish(publisher)
        reader.wait_for_pose(2.)
        wait_until(lambda:len(reader.read_all())==2)
        for serial,reading in reader.read_all().items():
            self.assertEqual(reading.camera_frame,FRAMES[serial]);self.assertEqual(reading.stamp_ns,stamps[serial])
        fusion=MainCameraPoseFusion(CAMERA_ADDRESSES[MAIN],CAMERA_ADDRESSES[SECONDARY],FRAMES)
        fusion.calibrate(reader.read_all(require_complete=False))
        self.publish(publisher,poses(2,missing=('robot',)),poses(2,camera=SECONDARY,missing=('object',)))
        wait_until(lambda:reader.read_all(require_complete=False)[MAIN].frame_id==2)
        with self.assertRaises(CameraPoseUnavailable):reader.read()
        readings=reader.read_all(require_complete=False)
        self.assertIsNone(readings[MAIN].robot.T_camera_tag)
        self.assertIsNone(readings[SECONDARY].object.T_camera_tag)
        result=fusion.fuse(readings)
        np.testing.assert_allclose(result.object.T_camera_tag[:3,3],[1.,0.,2.])
        np.testing.assert_allclose(result.robot.T_camera_tag[:3,3],[0.,0.,2.])
        self.assertEqual(result.object.camera_id,MAIN);self.assertEqual(result.robot.camera_id,SECONDARY)

    def test_republishing_bundle_never_refreshes_old_secondary_capture(self):
        reader,publisher=self.setup_pair()
        stamps=self.publish(publisher);reader.wait_for_pose(2.)
        # A new main capture may be published beside an old secondary capture.
        old=time.time_ns()-1_000_000_000
        self.publish(publisher,poses(2,missing=('robot',)),stamps={MAIN:time.time_ns(),SECONDARY:old})
        wait_until(lambda:reader.read_all(require_complete=False)[MAIN].frame_id==2)
        # Old/replayed secondary messages do not replace a newer measurement.
        self.assertEqual(reader.read_all()[SECONDARY].stamp_ns,stamps[SECONDARY])
        reader.max_age_s=.01
        time.sleep(.02)
        self.publish(publisher,poses(3,missing=('robot',)),stamps={MAIN:time.time_ns(),SECONDARY:stamps[SECONDARY]})
        wait_until(lambda:MAIN in reader.read_all(require_complete=False))
        self.assertNotIn(SECONDARY,reader.read_all(require_complete=False))

    def test_future_secondary_is_invalidated_without_discarding_valid_main(self):
        reader,publisher=self.setup_pair()
        self.publish(publisher);reader.wait_for_pose(2.)
        self.publish(publisher,poses(2),stamps={MAIN:time.time_ns(),SECONDARY:time.time_ns()+2_000_000_000})
        wait_until(lambda:reader.read().frame_id==2)
        self.assertNotIn(SECONDARY,reader.read_all(require_complete=False))
        self.assertTrue(reader.read().complete)

    def test_malformed_batch_clears_both_sources(self):
        reader,publisher=self.setup_pair()
        self.publish(publisher);reader.wait_for_pose(2.)
        msg=MultiCameraTagPoseArray();publisher.array_publisher.publish(msg)
        wait_until(lambda:not reader.read_all(require_complete=False))
        with self.assertRaises(CameraPoseUnavailable):reader.read()

    def test_buffered_poses_keep_original_times_expire_on_read_and_cannot_initialize_calibration(self):
        reader,publisher=self.setup_pair(hold_seconds=.2)
        original=self.publish(publisher)
        reader.wait_for_pose(2.,require_fresh=True)
        self.publish(publisher,poses(2,missing=('robot',)),poses(2,camera=SECONDARY,missing=('object','robot')))
        wait_until(lambda:reader.read(require_complete=False).frame_id==2)
        pair=reader.read()
        self.assertTrue(pair.complete);self.assertFalse(pair.fresh_complete)
        self.assertTrue(pair.robot.buffered);self.assertFalse(pair.robot.detected)
        self.assertEqual(pair.robot.stamp_ns,original[MAIN])
        self.assertEqual(pair.robot.measurement_frame_number,1)
        np.testing.assert_allclose(pair.robot.T_camera_tag[:3,3],[0.,0.,2.])
        with self.assertRaises(CameraPoseUnavailable):reader.read(require_fresh=True)
        fusion=MainCameraPoseFusion(CAMERA_ADDRESSES[MAIN],CAMERA_ADDRESSES[SECONDARY],FRAMES)
        with self.assertRaises(CameraPoseUnavailable):fusion.calibrate(reader.read_all(require_complete=False))
        # Expiry is enforced even if NO new message arrives.
        reader.max_hold_age_s=.001
        time.sleep(.005)
        expired=reader.read(require_complete=False)
        self.assertIsNone(expired.robot.T_camera_tag);self.assertFalse(expired.robot.buffered)
        self.assertEqual(expired.robot.reason,'BUFFER EXPIRED')
        self.assertFalse(reader.read_all(require_complete=False)[MAIN].robot.usable)
        with self.assertRaises(CameraPoseUnavailable):reader.read()
        self.publish(publisher,poses(3),poses(3,camera=SECONDARY))
        wait_until(lambda:reader.read(require_complete=False).frame_id==3)
        self.assertTrue(reader.read(require_fresh=True).fresh_complete)

    def test_publisher_shutdown_invalidates_held_poses_immediately(self):
        reader,publisher=self.setup_pair(hold_seconds=.2)
        self.publish(publisher);reader.wait_for_pose(2.)
        self.publish(publisher,poses(2,missing=('object','robot')),poses(2,camera=SECONDARY,missing=('object','robot')))
        wait_until(lambda:reader.read(require_complete=False).frame_id==2)
        self.assertTrue(reader.read().robot.buffered)
        stopped={name:dict(pose,reason='STOPPED') for name,pose in poses(3,missing=('object','robot')).items()}
        self.publish(publisher,stopped,stopped)
        wait_until(lambda:reader.read(require_complete=False).frame_id==3)
        self.assertFalse(reader.read(require_complete=False).robot.usable)
        with self.assertRaises(CameraPoseUnavailable):reader.read()

    def test_inconsistent_flags_and_fake_measurement_timestamps_are_rejected(self):
        _,publisher=self.setup_pair()
        stamp=publisher.now();ns=stamp.sec*1_000_000_000+stamp.nanosec
        record=publisher.make_array(poses(),stamp).tags[0]
        record.buffered=True
        with self.assertRaises(ValueError):CameraTagPoseSubscriber._tag(record,'object',7,MAIN,ns)
        record.buffered=False;record.measurement_stamp=publisher.stamp_from_ns(ns-1)
        with self.assertRaises(ValueError):CameraTagPoseSubscriber._tag(record,'object',7,MAIN,ns)
        record.detected=False;record.buffered=True;record.measurement_stamp=publisher.stamp_from_ns(ns+1)
        with self.assertRaises(ValueError):CameraTagPoseSubscriber._tag(record,'object',7,MAIN,ns)


if __name__=='__main__':unittest.main()
