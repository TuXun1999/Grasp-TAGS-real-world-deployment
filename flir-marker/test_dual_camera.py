"""Hardware-free dual capture, shared-tag calibration and fixed-world fusion tests."""
from contextlib import redirect_stdout
from dataclasses import replace
import io
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation
import torch

sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from bosdyn.client.math_helpers import SE3Pose
from camera_config import CAMERA_ADDRESSES, MAIN_CAMERA_ID as MAIN, SECONDARY_CAMERA_ID as SECONDARY
from camera_pose_fusion import MainCameraPoseFusion
from camera_tag_pose import CameraPoseUnavailable, CameraTagPose, CameraTagPoseArray
from dual_camera import CameraFrame, CaptureWorker, optical_frame, format_camera_report, log_camera_report
import dual_camera
import high_level_policy_spot as policy_runner
import run as runner
from robot import HighLevelSpotEnv, OBS_TERMS

FRAMES={serial:optical_frame('flir_camera_optical_frame',serial) for serial in (MAIN,SECONDARY)}


def transform(x=0.,y=0.,z=0.,yaw=0.):
    result=np.eye(4);result[:3,:3]=Rotation.from_euler('z',yaw).as_matrix();result[:3,3]=[x,y,z]
    return result


def sample(serial,camera_world,body,obj,stamp=1_000_000_000):
    return CameraTagPoseArray(
        object=CameraTagPose(7,'object',.2,True,'TRACKING',np.linalg.inv(camera_world)@obj),
        robot=CameraTagPose(1,'robot',.12,True,'TRACKING',np.linalg.inv(camera_world)@body),
        family='tag36h11',time_utc='test',age_s=0.,frame_id=1,
        camera_frame=FRAMES[serial],stamp_ns=stamp,camera_id=serial)


def missing(reading,category):
    return replace(reading,**{category:replace(getattr(reading,category),detected=False,T_camera_tag=None)})


class FusionTests(unittest.TestCase):
    def setUp(self):
        self.body=transform(.1,.2,.5,.3);self.obj=transform(1.,0.,.2,.1)
        self.other_camera=transform(2.,-1.,1.,1.)
        self.main=sample(MAIN,np.eye(4),self.body,self.obj)
        self.secondary=sample(SECONDARY,self.other_camera,self.body,self.obj,1_010_000_000)
        self.samples={MAIN:self.main,SECONDARY:self.secondary}

    def fusion(self,**kwargs):
        return MainCameraPoseFusion(CAMERA_ADDRESSES[MAIN],CAMERA_ADDRESSES[SECONDARY],FRAMES,**kwargs)

    def test_calibration_from_either_single_shared_tag(self):
        for category in ('object','robot'):
            fusion=self.fusion()
            fusion.calibrate({MAIN:self.main,SECONDARY:missing(self.secondary,category)})
            np.testing.assert_allclose(fusion.main_T_secondary,self.other_camera,atol=1e-12)

    def test_bootstrap_requires_main_both_and_secondary_shared_and_small_skew(self):
        cases=({MAIN:missing(self.main,'robot'),SECONDARY:self.secondary}, {MAIN:self.main},
               {MAIN:self.main,SECONDARY:missing(missing(self.secondary,'object'),'robot')},
               {MAIN:self.main,SECONDARY:replace(self.secondary,stamp_ns=2_000_000_000)})
        for readings in cases:
            with self.subTest(readings=readings),self.assertRaises(CameraPoseUnavailable):self.fusion().calibrate(readings)

    def test_two_shared_tags_must_agree(self):
        bad=replace(self.secondary,robot=replace(self.secondary.robot,T_camera_tag=transform(9,9,9)))
        with self.assertRaisesRegex(CameraPoseUnavailable,'disagree'):
            self.fusion().calibrate({MAIN:self.main,SECONDARY:bad})

    def test_calibration_is_saved_and_loaded_with_camera_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'extrinsics.json';first=self.fusion(extrinsics_path=path);first.calibrate(self.samples)
            data=json.loads(path.read_text())
            self.assertEqual(data['main_camera_ip'],'10.0.0.51')
            self.assertEqual(data['secondary_camera_ip'],'10.0.0.52')
            second=self.fusion(extrinsics_path=path)
            np.testing.assert_allclose(second.main_T_secondary,self.other_camera,atol=1e-12)
            second.calibrate({MAIN:missing(self.main,'robot'),SECONDARY:missing(self.secondary,'object')})
            self.assertTrue(second.fuse(self.samples).complete)

    def test_wrong_calibration_direction_or_nonrigid_transform_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'extrinsics.json';fusion=self.fusion(extrinsics_path=path);fusion.calibrate(self.samples)
            data=json.loads(path.read_text());data['main_camera_id']=SECONDARY;path.write_text(json.dumps(data))
            with self.assertRaises(ValueError):self.fusion(extrinsics_path=path)
        with self.assertRaises(ValueError):self.fusion(main_T_secondary=np.zeros((4,4)))

    def test_ip_change_alone_can_reuse_extrinsics_with_matching_serials_and_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'extrinsics.json';self.fusion(extrinsics_path=path).calibrate(self.samples)
            data=json.loads(path.read_text())
            data['main_camera_ip']='169.255.0.6';data['secondary_camera_ip']='169.254.71.39'
            path.write_text(json.dumps(data));original=path.read_bytes()
            fusion=self.fusion(extrinsics_path=path)
            np.testing.assert_allclose(fusion.main_T_secondary,self.other_camera,atol=1e-12)
            result=fusion.fuse({MAIN:missing(self.main,'robot'),SECONDARY:missing(self.secondary,'object')})
            np.testing.assert_allclose(result.robot.T_camera_tag,self.body,atol=1e-12)
            self.assertEqual(path.read_bytes(),original)

    def test_main_is_preferred_per_tag_even_if_secondary_pose_differs(self):
        fusion=self.fusion(main_T_secondary=self.other_camera)
        bad=replace(self.secondary,object=replace(self.secondary.object,T_camera_tag=transform(9,9,9)))
        result=fusion.fuse({MAIN:self.main,SECONDARY:bad})
        np.testing.assert_allclose(result.object.T_camera_tag,self.obj)
        self.assertEqual(result.object.camera_id,MAIN);self.assertEqual(result.robot.camera_id,MAIN)

    def test_complementary_partial_detections_are_transformed_into_main_frame(self):
        fusion=self.fusion();fusion.calibrate(self.samples)
        for absent in ('object','robot'):
            other='robot' if absent=='object' else 'object'
            result=fusion.fuse({MAIN:missing(self.main,absent),SECONDARY:missing(self.secondary,other)})
            np.testing.assert_allclose(result.object.T_camera_tag,self.obj,atol=1e-12)
            np.testing.assert_allclose(result.robot.T_camera_tag,self.body,atol=1e-12)
            self.assertEqual(getattr(result,absent).camera_id,SECONDARY)
            self.assertEqual(getattr(result,absent).stamp_ns,self.secondary.stamp_ns)
            self.assertEqual(result.camera_frame,FRAMES[MAIN])

    def test_secondary_can_supply_both_tags_when_main_is_absent(self):
        result=self.fusion(main_T_secondary=self.other_camera).fuse({SECONDARY:self.secondary})
        np.testing.assert_allclose(result.object.T_camera_tag,self.obj,atol=1e-12)
        np.testing.assert_allclose(result.robot.T_camera_tag,self.body,atol=1e-12)

    def test_fresh_secondary_beats_buffered_main_pose(self):
        main=replace(self.main,robot=replace(self.main.robot,detected=False,buffered=True,stamp_ns=900_000_000))
        result=self.fusion(main_T_secondary=self.other_camera).fuse({MAIN:main,SECONDARY:self.secondary})
        self.assertEqual(result.robot.camera_id,SECONDARY)
        self.assertTrue(result.robot.detected);self.assertFalse(result.robot.buffered)

    def test_marked_hold_preserves_original_stamp_and_allows_bounded_temporal_mismatch(self):
        secondary=replace(self.secondary,robot=replace(self.secondary.robot,detected=False,buffered=True,stamp_ns=900_000_000))
        result=self.fusion(main_T_secondary=self.other_camera).fuse({MAIN:missing(self.main,'robot'),SECONDARY:secondary})
        self.assertTrue(result.complete);self.assertFalse(result.fresh_complete)
        self.assertTrue(result.robot.buffered);self.assertEqual(result.robot.stamp_ns,900_000_000)
        self.assertEqual(result.stamp_ns,900_000_000)
        np.testing.assert_allclose(result.robot.T_camera_tag,self.body,atol=1e-12)

    def test_buffered_main_detections_cannot_bootstrap_extrinsics(self):
        main=replace(self.main,robot=replace(self.main.robot,detected=False,buffered=True,stamp_ns=900_000_000))
        with self.assertRaises(CameraPoseUnavailable):self.fusion().calibrate({MAIN:main,SECONDARY:self.secondary})

    def test_buffered_secondary_shared_tags_cannot_bootstrap_extrinsics(self):
        secondary=replace(self.secondary,**{
            category:replace(getattr(self.secondary,category),detected=False,buffered=True,stamp_ns=900_000_000)
            for category in ('object','robot')})
        with self.assertRaises(CameraPoseUnavailable):self.fusion().calibrate({MAIN:self.main,SECONDARY:secondary})

    def test_missing_tag_in_both_or_skewed_mixed_pair_raises(self):
        fusion=self.fusion(main_T_secondary=self.other_camera)
        for readings in ({MAIN:missing(self.main,'robot'),SECONDARY:missing(self.secondary,'robot')},
                         {MAIN:missing(self.main,'robot'),SECONDARY:replace(self.secondary,stamp_ns=2_000_000_000)},{}):
            with self.assertRaises(CameraPoseUnavailable):fusion.fuse(readings)

    def test_frame_or_tag_configuration_changes_are_rejected(self):
        fusion=self.fusion();fusion.calibrate(self.samples)
        for bad in (replace(self.secondary,camera_frame='wrong'),
                    replace(self.secondary,object=replace(self.secondary.object,tag_size_m=.3)),
                    replace(self.secondary,family='tag25h9')):
            with self.assertRaises(CameraPoseUnavailable):fusion.fuse({MAIN:self.main,SECONDARY:bad})

    def environment(self,readings=None,**kwargs):
        robot=Mock();robot.body_T_AprilTag=SE3Pose.from_identity();robot.body_apriltag_id=1
        measured={name:torch.zeros(size) for name,size in OBS_TERMS[:4]}
        measured['ee_pose_in_robot_frame']=torch.tensor([0.,0.,0.,1.,0.,0.,0.])
        robot.get_high_level_obs.return_value=measured
        reader=Mock(spec=['camera_sources','read_all']);reader.camera_sources=FRAMES
        reader.read_all.return_value=self.samples if readings is None else readings
        env=HighLevelSpotEnv(robot,Mock(),(.2,0.,0.),camera_pose_reader=reader,**kwargs)
        return env,reader

    def test_world_init_bootstraps_extrinsics_but_fails_without_shared_tag(self):
        env,_=self.environment();env.define_world_pose()
        np.testing.assert_allclose(env.main_T_secondary,self.other_camera,atol=1e-12)
        env,_=self.environment({MAIN:self.main})
        with self.assertRaises(CameraPoseUnavailable):env.define_world_pose()
        env.low_level_env.step.assert_not_called()

    def test_saved_extrinsics_skip_world_calibration_and_allow_split_or_secondary_only_tags(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'extrinsics.json'
            self.fusion(extrinsics_path=path).calibrate(self.samples)
            original=path.read_bytes()
            for readings in ({MAIN:missing(self.main,'robot'),SECONDARY:missing(self.secondary,'object')},
                             {SECONDARY:self.secondary}):
                env,_=self.environment(readings,camera_extrinsics_path=path)
                with patch.object(env.camera_fusion,'calibrate',side_effect=AssertionError('Must reuse saved extrinsics')):
                    world=env.define_world_pose()
                np.testing.assert_allclose(world,self.obj,atol=1e-12)
                np.testing.assert_allclose(env.main_T_secondary,self.other_camera,atol=1e-12)
                self.assertTrue(env.camera_tag_poses.fresh_complete)
                self.assertEqual(path.read_bytes(),original)
                env.low_level_env.step.assert_not_called()

    def test_missing_extrinsics_file_requires_main_both_and_secondary_shared_then_saves(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'extrinsics.json'
            for readings in ({MAIN:missing(self.main,'robot'),SECONDARY:self.secondary},
                             {MAIN:self.main},
                             {MAIN:self.main,SECONDARY:missing(missing(self.secondary,'object'),'robot')}):
                env,_=self.environment(readings,camera_extrinsics_path=path)
                with self.assertRaises(CameraPoseUnavailable):env.define_world_pose()
                self.assertFalse(path.exists());self.assertIsNone(env.camera_T_world)
                env.low_level_env.step.assert_not_called()
            env,_=self.environment({MAIN:self.main,SECONDARY:missing(self.secondary,'object')},
                                   camera_extrinsics_path=path)
            env.define_world_pose()
            self.assertTrue(path.exists())
            np.testing.assert_allclose(json.loads(path.read_text())['main_T_secondary'],self.other_camera,atol=1e-12)

    def test_preparation_reuses_saved_extrinsics_without_reading_main_only_or_recalibrating(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'extrinsics.json';self.fusion(extrinsics_path=path).calibrate(self.samples)
            fusion=self.fusion(extrinsics_path=path)
            reader=Mock();reader.read_all.return_value={
                MAIN:missing(self.main,'robot'),SECONDARY:missing(self.secondary,'object')}
            with patch.object(fusion,'calibrate',side_effect=AssertionError('No preparation recalibration')):
                pair=policy_runner.read_preparation_poses(reader,fusion)
            np.testing.assert_allclose(pair.object.T_camera_tag,self.obj,atol=1e-12)
            np.testing.assert_allclose(pair.robot.T_camera_tag,self.body,atol=1e-12)
            reader.read.assert_not_called();reader.read_all.assert_called_once_with(require_complete=False)

    def test_preparation_without_saved_extrinsics_still_reads_main_fresh_pair(self):
        reader=Mock();reader.read.return_value=self.main
        self.assertIs(policy_runner.read_preparation_poses(reader),self.main)
        reader.read.assert_called_once_with(require_fresh=True);reader.read_all.assert_not_called()

    def test_saved_extrinsics_do_not_bypass_preparation_missing_buffered_or_skew_checks(self):
        reader=Mock();fusion=self.fusion(main_T_secondary=self.other_camera)
        held=replace(self.main,robot=replace(self.main.robot,detected=False,buffered=True,stamp_ns=900_000_000))
        for readings in ({MAIN:missing(self.main,'robot'),SECONDARY:missing(self.secondary,'robot')},
                         {MAIN:held,SECONDARY:missing(self.secondary,'robot')},
                         {MAIN:missing(self.main,'robot'),SECONDARY:replace(self.secondary,stamp_ns=2_000_000_000)}):
            reader.read_all.return_value=readings
            with self.assertRaises(CameraPoseUnavailable):policy_runner.read_preparation_poses(reader,fusion)

    def test_preparation_wait_retries_partial_pair_and_validates_timeout(self):
        reader=Mock();fusion=self.fusion(main_T_secondary=self.other_camera)
        reader.read_all.side_effect=[{MAIN:missing(self.main,'robot')},self.samples]
        with patch.object(policy_runner.time,'sleep') as sleep:
            pair=policy_runner.read_preparation_poses(reader,fusion,timeout_sec=1.)
        self.assertTrue(pair.fresh_complete);self.assertEqual(reader.read_all.call_count,2)
        sleep.assert_called_once()
        for timeout in (0.,-1.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):policy_runner.read_preparation_poses(reader,fusion,timeout_sec=timeout)

    def test_wrong_body_tag_calibration_cannot_write_extrinsic_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'extrinsics.json'
            env,_=self.environment(camera_extrinsics_path=path);env.robot_tag_id=2
            with self.assertRaises(CameraPoseUnavailable):env.define_world_pose()
            self.assertFalse(path.exists())

    def test_fallback_and_return_preserve_63d_observations_world_and_goal(self):
        env,reader=self.environment();env.define_world_pose()
        world=env.camera_T_world.copy();goal=env.camera_T_goal.copy()
        body=transform(.2,.1,.5,.4);obj=transform(1.08,.03,.2,.2)
        main=sample(MAIN,np.eye(4),body,obj,2_000_000_000)
        secondary=sample(SECONDARY,self.other_camera,body,obj,2_010_000_000)
        reader.read_all.return_value={MAIN:main,SECONDARY:secondary};full=env.get_observations()
        for partial in ({MAIN:missing(main,'robot'),SECONDARY:missing(secondary,'object')},
                        {SECONDARY:secondary},{MAIN:main,SECONDARY:secondary}):
            reader.read_all.return_value=partial;torch.testing.assert_close(env.get_observations(),full)
            np.testing.assert_array_equal(env.camera_T_world,world);np.testing.assert_array_equal(env.camera_T_goal,goal)

    def test_fallback_does_not_reset_action_history_or_deadline(self):
        env,reader=self.environment();env.define_world_pose()
        env.last_action=torch.arange(12,dtype=torch.float32).reshape(1,12)/10
        action=env.last_action.clone();env._deadline=123.
        reader.read_all.return_value={MAIN:missing(self.main,'robot'),SECONDARY:self.secondary};obs=env.get_observations()
        torch.testing.assert_close(obs[:,41:50],action[:,:9]);torch.testing.assert_close(env.last_action,action)
        self.assertEqual(env._deadline,123.);env.low_level_env.step.assert_not_called()

    def test_initialized_world_and_observations_accept_permitted_marked_hold(self):
        env,reader=self.environment();env.define_world_pose()
        expected=env.get_observations();world=env.camera_T_world.copy();goal=env.camera_T_goal.copy()
        main=replace(self.main,robot=replace(self.main.robot,detected=False,buffered=True,stamp_ns=900_000_000))
        reader.read_all.return_value={MAIN:main,SECONDARY:missing(self.secondary,'robot')}
        torch.testing.assert_close(env.get_observations(),expected)
        self.assertTrue(env.camera_tag_poses.robot.buffered)
        np.testing.assert_array_equal(env.camera_T_world,world);np.testing.assert_array_equal(env.camera_T_goal,goal)
        env.low_level_env.step.assert_not_called()

    def test_missing_or_stale_tag_stops_before_low_level_target(self):
        env,reader=self.environment();env.define_world_pose()
        for readings in ({MAIN:missing(self.main,'robot'),SECONDARY:missing(self.secondary,'robot')},{}):
            reader.read_all.return_value=readings
            with redirect_stdout(io.StringIO()),self.assertRaises(CameraPoseUnavailable):env.step(torch.zeros(1,12))
            env.low_level_env.step.assert_not_called()

    def test_world_initialization_rejects_buffered_pose_even_with_provided_extrinsics(self):
        main=replace(self.main,robot=replace(self.main.robot,detected=False,buffered=True,stamp_ns=900_000_000))
        env,_=self.environment({MAIN:main,SECONDARY:missing(self.secondary,'robot')},main_T_secondary=self.other_camera)
        with self.assertRaises(CameraPoseUnavailable):env.define_world_pose()
        self.assertIsNone(env.camera_T_world);env.low_level_env.step.assert_not_called()


class CameraReportTests(unittest.TestCase):
    def test_healthy_and_failed_reports_keep_their_respective_severities(self):
        logger=Mock()
        for message,error in (('main healthy',None),('secondary failed','camera error'),
                              ('secondary healthy',None),('main failed','camera error')):
            log_camera_report(logger,message,error=error)
        self.assertEqual([call.args[0] for call in logger.info.call_args_list],['main healthy','secondary healthy'])
        self.assertEqual([call.args[0] for call in logger.error.call_args_list],['secondary failed','main failed'])

    def frame(self,**kwargs):
        frame=CameraFrame(SECONDARY,1_000_000_000,1.,1,
            {'object':{'tag_id':7,'valid':True},'robot':{'tag_id':1,'valid':False,'reason':'TAG NOT FOUND'}},
            (0,0,512,512),rates=dict(sensor_hz=50.,processed_hz=20.,object_pose_hz=20.,robot_pose_hz=0.,complete_pose_hz=0.))
        return replace(frame,**kwargs)

    def report(self,frame,**kwargs):
        return format_camera_report('SECONDARY',SECONDARY,CAMERA_ADDRESSES[SECONDARY],frame,
                                    now_ns=1_010_000_000,now=1.01,**kwargs)

    def test_zero_both_rate_does_not_hide_valid_single_tag_and_processing_rates(self):
        message=self.report(self.frame())
        for text in ('SECONDARY 21440326 @ 10.0.0.52','sensor=50.0 Hz','processed=20.0 Hz',
                     'object=20.0 Hz','robot=0.0 Hz','BOTH=0.0 Hz','object[7]=VALID','robot[1]=TAG NOT FOUND'):
            self.assertIn(text,message)

    def test_no_frame_reports_startup_or_actual_failure_not_zero_hz(self):
        self.assertIn('STARTING',self.report(None))
        message=self.report(None,error='Unexpected camera serial')
        self.assertIn('ERROR: Unexpected camera serial',message);self.assertNotIn('0.0 Hz',message)

    def test_missing_rate_data_is_unavailable_not_zero(self):
        message=self.report(self.frame(rates=None,mode='NO NEW CAMERA FRAME'))
        self.assertIn('sensor=n/a',message);self.assertIn('BOTH=n/a',message)
        self.assertIn('NO NEW CAMERA FRAME',message)

    def test_stale_snapshot_cannot_keep_advertising_old_valid_rate(self):
        message=self.report(self.frame(stamp_ns=1,received=0.))
        self.assertIn('STALE SNAPSHOT',message);self.assertIn('object[7]=STALE',message)
        self.assertIn('processed=n/a',message);self.assertNotIn('50.0 Hz',message)

    def test_rejected_tag_shows_the_pose_validation_reason(self):
        frame=self.frame();poses={**frame.poses,'robot':dict(tag_id=1,valid=False,reason='HIGH REPROJECTION ERROR')}
        self.assertIn('robot[1]=HIGH REPROJECTION ERROR',self.report(replace(frame,poses=poses)))

    def test_dedicated_report_shows_only_assigned_tag_and_rate(self):
        message=self.report(self.frame(),tracked_category='robot')
        self.assertIn('robot pose=0.0 Hz',message)
        self.assertIn('robot[1]=TAG NOT FOUND',message)
        self.assertNotIn('object[7]',message)
        self.assertNotIn('BOTH=',message)


class IndependentCaptureTests(unittest.TestCase):
    def test_both_workers_acquire_concurrently_and_restore_their_own_camera(self):
        self.run_workers(single_tag=False)

    def test_both_cameras_activate_roi_when_each_can_see_only_one_tag(self):
        self.run_workers(single_tag=True)

    def test_requests_capture_fresh_snapshots_in_main_worker_and_resume_tracking(self):
        self.run_workers(single_tag=True,request_snapshot=True)

    def run_workers(self,*,single_tag,request_snapshot=False):
        barrier=threading.Barrier(2);stop=threading.Event();wake=threading.Event();created=[]
        class FakeCamera:
            def __init__(self,args,out):
                self.shape=(2448,2048) if args.serial==MAIN else (4096,3000)
                self.roi=(0,0,*self.shape);self.offset_increments=(4,2);self.dimension_increments=(4,2)
                self.last_frame_id=self.last_timestamp_ns=0;self.c=Mock();self.c.get_float.return_value=25.
                self.roi_changes=self.discarded=0;self.close=Mock(return_value=[]);created.append(self)
            def open(self):barrier.wait(timeout=3.)
            def read(self):
                self.last_frame_id+=1;self.last_timestamp_ns+=20_000_000
                return np.zeros((self.roi[3],self.roi[2]),np.uint8)
            def set_roi(self,roi):self.roi=roi;self.roi_changes+=1
        detector=Mock()
        def detections(*args,**kwargs):
            visible=7 if threading.current_thread().name==f'flir-{MAIN}' else 1
            return [dict(tag_id=i,family='tag36h11',tag_size_m=size,valid=True,
                corners_px=[[x,500],[x+40,500],[x+40,540],[x,540]],rvec=[0.,0.,0.],tvec_m=[0.,0.,1.])
                for i,size,x in ((7,.2,700),(1,.12,1800)) if not single_tag or i==visible]
        detector.detect.side_effect=detections
        folder=Path(__file__).resolve().parent
        with tempfile.TemporaryDirectory() as tmp,patch('dual_camera.ROICamera',FakeCamera), \
                patch('dual_camera.TagDetector',return_value=detector), \
                patch('dual_camera.capture_goal_snapshot') as capture, \
                patch('dual_camera.open',return_value=Mock()),patch('dual_camera.fcntl.flock'):
            workers=[]
            for serial,cal in ((MAIN,folder/'calibration.json'),(SECONDARY,folder/'calibrations/21440326.json')):
                args=NS(serial=serial,calibration=cal,tag_family='tag36h11',tag_size_m=.2,crop_size=512,
                        frame_id='flir_camera_optical_frame',
                        tracked_category='object' if serial==MAIN else 'robot',
                        object_tag_id=7,robot_tag_id=1,object_tag_size_m=.2,robot_tag_size_m=.12,max_rms_px=2.,min_gap_px=.1)
                workers.append(CaptureWorker(args,Path(tmp)/serial,stop,wake))
            for worker in workers:worker.thread.start()
            try:
                deadline=time.monotonic()+3.
                while time.monotonic()<deadline:
                    if all(worker.snapshot() and worker.snapshot().roi[2:]==(512,512) for worker in workers):break
                    wake.wait(.02);wake.clear()
                snapshots={worker.args.serial:worker.snapshot() for worker in workers}
                self.assertTrue(all(frame and frame.roi[2:]==(512,512) for frame in snapshots.values()))
                self.assertTrue(snapshots[MAIN].poses['object']['valid'])
                self.assertFalse(snapshots[MAIN].poses['robot']['valid'])
                self.assertEqual(snapshots[MAIN].mode,'TRACKING OBJECT TAG')
                self.assertFalse(snapshots[SECONDARY].poses['object']['valid'])
                self.assertTrue(snapshots[SECONDARY].poses['robot']['valid'])
                self.assertEqual(snapshots[SECONDARY].mode,'TRACKING ROBOT TAG')
                for serial,category in ((MAIN,'object'),(SECONDARY,'robot')):
                    other='robot' if category=='object' else 'object'
                    self.assertEqual(snapshots[serial].poses[other]['reason'],'NOT TRACKED BY THIS CAMERA')
                    self.assertNotIn('corners_px',snapshots[serial].poses[other])
                self.assertEqual({call.kwargs['tag_ids'] for call in detector.detect.call_args_list},{(7,),(1,)})
                if request_snapshot:
                    capture_threads=[]
                    def requested(*args,**kwargs):
                        capture_threads.append(threading.current_thread().name)
                        return f'snapshot-{len(capture_threads)}'
                    capture.side_effect=requested
                    main_worker=next(worker for worker in workers if worker.args.serial==MAIN)
                    for index in (1,2):
                        self.assertEqual(main_worker.goal_snapshots.request(timeout_sec=2.),f'snapshot-{index}')
                    self.assertEqual(capture_threads,[f'flir-{MAIN}']*2)
                    self.assertEqual(main_worker.snapshot().roi[2:],(512,512))
                else:
                    capture.assert_not_called()
                self.assertFalse(any(Path(tmp).glob('*/goal_snapshots')))
            finally:
                stop.set()
                for worker in workers:worker.thread.join(timeout=3.)
            for worker in workers:
                self.assertFalse(worker.thread.is_alive());self.assertIsNone(worker.error)
            for camera in created:
                self.assertGreater(camera.roi_changes,0)
                camera.close.assert_called_once()


class DualCLIAndCleanupTests(unittest.TestCase):
    def test_robot_runner_requires_saved_extrinsics_before_loading_policy_or_robot(self):
        with tempfile.TemporaryDirectory() as tmp:
            args=policy_runner.build_parser().parse_args([
                '--high-level-policy','unused.pt','--camera-dual',
                '--camera-object-tag-id','7','--camera-robot-tag-id','1',
                '--camera-extrinsics',str(Path(tmp)/'missing.json')])
            reader=Mock();reader.camera_sources=FRAMES
            with patch('camera_tag_pose.CameraTagPoseSubscriber',return_value=reader), \
                    patch.object(policy_runner.torch.jit,'load') as load,patch('robot.SPOT') as robot:
                with self.assertRaisesRegex(ValueError,'Dedicated dual-camera tracking requires'):
                    policy_runner.main(args)
            load.assert_not_called();robot.assert_not_called();reader.close.assert_called_once()

    def args(self,out):
        with patch('dual_camera.run_dual',return_value=0) as dispatch:
            result=runner.main(['--live','--dual-camera','--object-tag-id','7','--robot-tag-id','1','--out',str(out)])
        self.assertEqual(result,0)
        return dispatch.call_args.args[0]

    def test_default_ips_and_serials_dispatch_without_starting_single_camera(self):
        with patch.object(runner,'ROICamera') as single_camera:args=self.args(Path('unused-test-output'))
        single_camera.assert_not_called()
        self.assertEqual((args.main_camera,args.main_serial),('10.0.0.51',MAIN))
        self.assertEqual((args.camera,args.serial),('10.0.0.52',SECONDARY))

    def test_preexisting_output_is_not_overwritten_and_no_worker_starts(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=Path(tmp);marker=out/'status.json';marker.write_text('existing user data')
            args=self.args(out);publisher=Mock();publisher.context.ok.return_value=True
            with patch('dual_camera.TagPosePublisher',return_value=publisher),patch.object(threading.Thread,'start') as start:
                self.assertEqual(dual_camera.run_dual(args),1)
            start.assert_not_called();self.assertEqual(marker.read_text(),'existing user data');publisher.close.assert_called_once()

    def test_dual_loop_publishes_both_partial_frames_together_without_restamping(self):
        with tempfile.TemporaryDirectory() as tmp:
            args=self.args(Path(tmp)/'new-run');main=Mock();main.context.ok.side_effect=[True,False,True]
            main.tags_topic='/flir/tag36h11/tags'
            raw=[Mock(),Mock()]
            for publisher in raw:publisher.context.ok.return_value=True
            created={}
            def worker(config,out,stop,wake):
                instance=Mock();instance.args=config;instance.error=None;instance.restore_errors=[]
                instance.finished.is_set.return_value=False;instance.thread.is_alive.return_value=False
                is_main=config.serial==MAIN
                frame=CameraFrame(config.serial,1_000_000_000 if is_main else 990_000_000,1.,1,
                    {'object':{'valid':is_main},'robot':{'valid':not is_main}},(0,0,512,512))
                instance.snapshot.return_value=frame;created[config.serial]=instance
                return instance
            with patch('dual_camera.TagPosePublisher',side_effect=[main,*raw]), \
                    patch('dual_camera.CaptureWorker',side_effect=worker), \
                    patch('dual_camera.register_snapshot_service') as snapshot_service:
                result=dual_camera.run_dual(args)
                self.assertEqual(result,0,main.node.get_logger().error.call_args)
            snapshot_service.assert_called_once_with(main,created[MAIN].goal_snapshots.request)
            readings=main.publish_cameras.call_args_list[0].args[0]
            self.assertEqual([row[0] for row in readings],[MAIN,SECONDARY])
            self.assertEqual([row[2] for row in readings],[1_000_000_000,990_000_000])
            self.assertFalse(readings[0][3]['robot']['valid']);self.assertTrue(readings[1][3]['robot']['valid'])
            self.assertEqual(created[MAIN].args.tracked_category,'object')
            self.assertEqual(created[SECONDARY].args.tracked_category,'robot')
            main.publish.assert_not_called()
            for instance in created.values():instance.thread.start.assert_called_once();instance.thread.join.assert_called_once()


if __name__=='__main__':unittest.main()
