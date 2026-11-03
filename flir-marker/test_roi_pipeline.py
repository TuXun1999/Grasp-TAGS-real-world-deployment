"""Hardware-free ROI geometry, transport, ROS contract, and publisher tests."""
from contextlib import ExitStack
import math
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from camera import Camera
from marker_pose import TagDetector, load_calibration, project, tag_points
from roi_camera import ROICamera, DUPLICATED_Y_HEADER_EVIDENCE
from roi_tracking import FrameRates, SensorRate, TwoTagROIController, roi_header_kind
import run as runner


def corner_pose(x, y, size=40, tag_id=7, valid=True):
    return dict(valid=valid, reason="TRACKING", tag_id=tag_id, family="tag36h11", tag_size_m=.2,
                corners_px=[[x,y], [x+size,y], [x+size,y+size], [x,y+size]],
                rvec=[.1,.2,.3], tvec_m=[.1,.2,2.])


class ROIControllerTests(unittest.TestCase):
    def setUp(self):
        self.controller=TwoTagROIController((2448,2048))
        self.full=self.controller.full_roi
        self.poses=dict(object=corner_pose(1000,900), robot=corner_pose(1200,900,tag_id=1))

    def test_crop_encloses_both_tags_with_margin_and_aligned_native_pixels(self):
        roi,_=self.controller.update(self.full,self.poses,0.)
        x,y,w,h=roi
        self.assertEqual((w,h),(512,512))
        self.assertEqual((x%4,y%2),(0,0))
        self.assertLessEqual(x+24,1000)
        self.assertGreaterEqual(x+w-24,1240)
        self.assertLessEqual(y+24,900)
        self.assertGreaterEqual(y+h-24,940)

    def test_separated_tags_expand_roi_instead_of_cropping_out_robot(self):
        self.poses["robot"]=corner_pose(1800,1200,tag_id=1)
        roi,_=self.controller.update(self.full,self.poses,0.)
        self.assertGreater(roi[2],512)
        self.assertEqual(roi[3],512)
        self.assertGreaterEqual(roi[0]+roi[2]-24,1840)

    def test_three_frames_without_either_tag_return_to_full_search_without_cached_pose(self):
        crop,_=self.controller.update(self.full,self.poses,0.)
        partial={name:{"valid":False,"reason":"TAG NOT FOUND"} for name in ("object","robot")}
        for tick in (.1,.2):
            self.assertEqual(self.controller.update(crop,partial,tick)[0],crop)
        self.assertEqual(self.controller.update(crop,partial,.3)[0],self.full)

    def test_either_tag_can_activate_roi_by_itself(self):
        for category in ('object','robot'):
            with self.subTest(category=category):
                controller=TwoTagROIController((4096,3000))
                poses={name:(self.poses[name] if name==category else {'valid':False}) for name in ('object','robot')}
                roi,mode=controller.update(controller.full_roi,poses,0.)
                self.assertEqual(roi[2:],(512,512))
                self.assertEqual((roi[0]%4,roi[1]%2),(0,0))
                self.assertEqual(mode,f'TRACKING {category.upper()} TAG')
                corners=np.asarray(self.poses[category]['corners_px'])
                self.assertTrue(np.all(corners.min(axis=0)>=np.asarray(roi[:2])+24))
                self.assertTrue(np.all(corners.max(axis=0)<=np.asarray(roi[:2])+np.asarray(roi[2:])-24))

    def test_one_visible_tag_does_not_count_as_a_lost_frame(self):
        crop,_=self.controller.update(self.full,self.poses,0.)
        partial=dict(self.poses,robot={'valid':False,'reason':'TAG NOT FOUND'})
        for tick in (.1,.2,.3,.6,.9):
            crop,mode=self.controller.update(crop,partial,tick)
            self.assertNotEqual(crop,self.full)
            self.assertEqual(mode,'TRACKING OBJECT TAG')
            self.assertEqual(self.controller.misses,0)

    def test_roi_shrinks_to_one_tag_and_expands_again_for_both(self):
        both=dict(self.poses,robot=corner_pose(1800,1200,tag_id=1))
        crop,_=self.controller.update(self.full,both,0.)
        self.assertGreater(crop[2],512)
        partial=dict(both,robot={'valid':False})
        crop,_=self.controller.update(crop,partial,.3)
        self.assertEqual(crop[2:],(512,512))
        crop,mode=self.controller.update(crop,both,.6)
        self.assertGreater(crop[2],512)
        self.assertEqual(mode,'TRACKING BOTH TAGS')

    def test_periodic_search_can_recover_tag_outside_the_crop(self):
        partial=dict(self.poses,robot={'valid':False})
        crop,_=self.controller.update(self.full,partial,0.)
        self.assertEqual(self.controller.update(crop,partial,1.99)[0],crop)
        full,mode=self.controller.update(crop,partial,2.)
        self.assertEqual(full,self.full);self.assertEqual(mode,'SEARCHING FOR MISSING TAG')
        both=dict(self.poses,robot=corner_pose(1800,1200,tag_id=1))
        crop,mode=self.controller.update(full,both,2.01)
        self.assertGreater(crop[2],512)
        self.assertNotEqual(crop,self.full)
        self.assertEqual(mode,'TRACKING BOTH TAGS')

    def test_search_returns_to_single_tag_crop_without_waiting_for_both(self):
        partial=dict(self.poses,robot={'valid':False})
        crop,_=self.controller.update(self.full,partial,0.)
        full,_=self.controller.update(crop,partial,2.)
        crop,mode=self.controller.update(full,partial,2.01)
        self.assertEqual(crop[2:],(512,512));self.assertEqual(mode,'TRACKING OBJECT TAG')
        self.assertNotEqual(self.controller.update(crop,partial,3.99)[0],self.full)
        self.assertEqual(self.controller.update(crop,partial,4.02)[0],self.full)

    def test_both_tag_tracking_does_not_force_periodic_search(self):
        crop,_=self.controller.update(self.full,self.poses,0.)
        self.assertEqual(self.controller.update(crop,self.poses,10.)[0],crop)

    def test_periodic_search_can_be_disabled_without_disabling_loss_reacquisition(self):
        controller=TwoTagROIController((2448,2048),reacquire_interval_s=0.)
        partial=dict(self.poses,robot={'valid':False})
        crop,_=controller.update(self.full,partial,0.)
        self.assertEqual(controller.update(crop,partial,100.)[0],crop)
        missing={name:{'valid':False} for name in ('object','robot')}
        for tick in (100.1,100.2):self.assertEqual(controller.update(crop,missing,tick)[0],crop)
        self.assertEqual(controller.update(crop,missing,100.3)[0],self.full)

    def test_nonfinite_other_corners_do_not_prevent_single_tag_roi(self):
        partial=dict(self.poses,robot=dict(self.poses['robot'],corners_px=[[float('nan'),0]]*4))
        crop,mode=self.controller.update(self.full,partial,0.)
        self.assertEqual(crop[2:],(512,512));self.assertEqual(mode,'TRACKING OBJECT TAG')

    def test_rejected_pose_can_supply_corners_but_is_not_promoted_to_valid(self):
        partial=dict(object=corner_pose(1000,900,valid=False),robot={'valid':False})
        crop,mode=self.controller.update(self.full,partial,0.)
        self.assertEqual(crop[2:],(512,512));self.assertEqual(mode,'TRACKING OBJECT TAG')
        self.assertFalse(partial['object']['valid']);self.assertFalse(partial['robot']['valid'])

    def test_single_tag_at_sensor_edge_respects_region_increments_and_bounds(self):
        controller=TwoTagROIController((4096,3000))
        poses=dict(object={'valid':False},robot=corner_pose(4040,2940,tag_id=1))
        roi,_=controller.update(controller.full_roi,poses,0.)
        self.assertEqual((roi[0]%4,roi[1]%2),(0,0))
        self.assertLessEqual(roi[0]+roi[2],4096);self.assertLessEqual(roi[1]+roi[3],3000)
        self.assertGreaterEqual(roi[0]+roi[2],4080);self.assertGreaterEqual(roi[1]+roi[3],2980)

    def test_invalid_search_intervals_are_rejected(self):
        for interval in (-1.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):TwoTagROIController((4096,3000),reacquire_interval_s=interval)

    def test_assigned_tag_roi_ignores_other_visible_tag_and_does_not_search_for_it(self):
        poses=dict(self.poses,robot=corner_pose(1800,1400,tag_id=1))
        for category in ('object','robot'):
            with self.subTest(category=category):
                controller=TwoTagROIController((2448,2048),tracked_category=category)
                crop,mode=controller.update(controller.full_roi,poses,0.)
                self.assertEqual(crop[2:],(512,512))
                self.assertEqual(mode,f'TRACKING {category.upper()} TAG')
                corners=np.asarray(poses[category]['corners_px'])
                self.assertTrue(np.all(corners.min(axis=0)>=np.asarray(crop[:2])+24))
                self.assertTrue(np.all(corners.max(axis=0)<=np.asarray(crop[:2])+np.asarray(crop[2:])-24))
                self.assertEqual(controller.update(crop,poses,100.)[0],crop)

    def test_assigned_roi_follows_moving_tag(self):
        controller=TwoTagROIController((2448,2048),tracked_category='object')
        crop,_=controller.update(controller.full_roi,self.poses,0.)
        moved=dict(self.poses,object=corner_pose(1400,1200),robot=corner_pose(100,100,tag_id=1))
        updated,mode=controller.update(crop,moved,.3)
        self.assertNotEqual(updated,crop)
        self.assertEqual(updated[2:],(512,512))
        self.assertEqual(mode,'TRACKING OBJECT TAG')
        self.assertTrue(np.all(np.asarray(moved['object']['corners_px'])>=np.asarray(updated[:2])+24))
        self.assertTrue(np.all(np.asarray(moved['object']['corners_px'])<=np.asarray(updated[:2])+np.asarray(updated[2:])-24))

    def test_losing_assigned_tag_reacquires_even_when_other_tag_is_visible(self):
        controller=TwoTagROIController((2448,2048),tracked_category='object')
        crop,_=controller.update(controller.full_roi,self.poses,0.)
        wrong_tag_only=dict(self.poses,object={'valid':False,'reason':'TAG NOT FOUND'})
        for tick in (.1,.2):
            self.assertEqual(controller.update(crop,wrong_tag_only,tick)[0],crop)
        full,_=controller.update(crop,wrong_tag_only,.3)
        self.assertEqual(full,controller.full_roi)
        recovered,_=controller.update(full,dict(self.poses,object=corner_pose(1700,1200)),.31)
        self.assertNotEqual(recovered,controller.full_roi)
        self.assertEqual(recovered[2:],(512,512))

    def test_invalid_assigned_category_is_rejected(self):
        with self.assertRaises(ValueError):TwoTagROIController((2448,2048),tracked_category='chair')

    def test_updates_are_limited_to_four_hz(self):
        crop,_=self.controller.update(self.full,self.poses,0.)
        moved=dict(object=corner_pose(1150,900),robot=corner_pose(1350,900,tag_id=1))
        self.assertEqual(self.controller.update(crop,moved,.1)[0],crop)
        self.assertNotEqual(self.controller.update(crop,moved,.3)[0],crop)

    def test_wide_crop_can_shrink_again_when_tags_come_closer(self):
        wide=dict(self.poses,robot=corner_pose(1800,900,tag_id=1))
        crop,_=self.controller.update(self.full,wide,0.)
        narrower,_=self.controller.update(crop,self.poses,.5)
        self.assertEqual(narrower[2:],(512,512))

    def test_zero_resolution_keeps_full_sensor(self):
        controller=TwoTagROIController((2448,2048),size=0)
        self.assertEqual(controller.update((100,200,512,512),self.poses,0.)[0],self.full)

    def test_controller_handles_twelve_mp_without_global_sensor_changes(self):
        controller=TwoTagROIController((4096,3000),size=768)
        poses=dict(object=corner_pose(3000,2100),robot=corner_pose(3300,2300,tag_id=1))
        crop,_=controller.update(controller.full_roi,poses,0.)
        self.assertEqual(crop[2:],(768,768))
        self.assertGreater(crop[0],2448)
        self.assertEqual(self.controller.full_roi,self.full)

    def test_too_large_union_uses_full_frame_but_one_finite_tag_can_crop_safely(self):
        self.poses["robot"]=corner_pose(2400,1800,size=48,tag_id=1)
        self.poses["object"]=corner_pose(0,0)
        self.assertEqual(self.controller.update(self.full,self.poses,0.)[0],self.full)
        self.poses["object"]["corners_px"][0][0]=math.nan
        roi,mode=self.controller.update(self.full,self.poses,.1)
        self.assertEqual(roi[2:],(512,512));self.assertEqual(mode,'TRACKING ROBOT TAG')
        self.assertEqual(roi[0]+roi[2],2448)
        self.assertLessEqual(roi[1]+roi[3],2048)
        self.assertLessEqual(roi[0],2400);self.assertLessEqual(roi[1],1800)
        self.poses['robot']['corners_px'][0][0]=math.nan
        self.assertEqual(self.controller.update(self.full,self.poses,.2)[0],self.full)


class NativePoseGeometryTests(unittest.TestCase):
    def test_real_detector_produces_same_metric_poses_from_full_and_roi_pixels(self):
        k=np.array([[1000.,0,1224.],[0,1000.,1024.],[0,0,1.]])
        d=np.zeros(5)
        rv=np.array([2.75,.18,.04])
        image=np.full((2048,2448),255,np.uint8)
        sizes={7:.2,1:.12}
        dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        for tag_id,x in ((7,-.18),(1,.18)):
            uv=project(tag_points(sizes[tag_id]),rv,np.array([x,0.,2.]),k,d,"pinhole")
            tag=cv2.aruco.generateImageMarker(dictionary,tag_id,240)
            transform=cv2.getPerspectiveTransform(np.float32([[0,0],[239,0],[239,239],[0,239]]),uv.astype(np.float32))
            rendered=cv2.warpPerspective(tag,transform,(2448,2048),borderValue=255)
            image=np.minimum(image,rendered)
        detector=TagDetector("tag36h11",.2)
        full=detector.detect(image,k,d,"pinhole",tag_sizes=sizes)
        crop=detector.detect(image[840:1352,1000:1512],k,d,"pinhole",tag_sizes=sizes,roi_offset=(1000,840))
        self.assertEqual({p["tag_id"] for p in full},{7,1})
        self.assertEqual(len(crop),2)
        for a,b in zip(full,crop):
            self.assertTrue(a["valid"],a["reason"])
            self.assertTrue(b["valid"],b["reason"])
            self.assertEqual(b["tag_size_m"],sizes[b["tag_id"]])
            np.testing.assert_allclose(a["corners_px"],b["corners_px"],atol=1e-4)
            np.testing.assert_allclose(a["T_camera_tag"],b["T_camera_tag"],atol=1e-5)

    def test_fisheye_solver_receives_full_sensor_corners_not_crop_pixels(self):
        detector=TagDetector("tag36h11",.2)
        quad=np.array([[[10.,20.],[70.,20.],[70.,80.],[10.,80.]]])
        detector.detector=Mock()
        detector.detector.detectMarkers.return_value=([quad],np.array([[7]]),[])
        with patch("marker_pose.estimate_tag_pose",return_value={"valid":False}) as solve:
            detector.detect(np.zeros((128,128),np.uint8),np.eye(3),np.zeros(4),"fisheye",roi_offset=(400,600))
        np.testing.assert_allclose(solve.call_args.args[0],quad+[400,600])
        self.assertEqual(solve.call_args.args[4],"fisheye")

    def test_assigned_id_skips_pose_estimation_for_other_visible_tags(self):
        detector=TagDetector('tag36h11',.2)
        quad=np.array([[[10.,20.],[70.,20.],[70.,80.],[10.,80.]]])
        detector.detector=Mock()
        detector.detector.detectMarkers.return_value=([quad,quad],np.array([[1],[7]]),[])
        with patch('marker_pose.estimate_tag_pose',return_value={'valid':False}) as solve:
            tags=detector.detect(np.zeros((128,128),np.uint8),np.eye(3),np.zeros(4),'fisheye',
                                 tag_sizes={7:.2},tag_ids=(7,))
        solve.assert_called_once()
        self.assertEqual([tag['tag_id'] for tag in tags],[7])

    def test_preview_corners_are_converted_back_to_roi_coordinates(self):
        pose=corner_pose(1010,850,valid=False)
        with patch.object(cv2,"polylines") as draw:
            runner.overlay(np.zeros((512,512,3),np.uint8),{"object":pose},
                           np.eye(3),np.zeros(5),"pinhole",roi_offset=(1000,840))
        np.testing.assert_array_equal(draw.call_args.args[1][0],[[10,10],[50,10],[50,50],[10,50]])

    def test_duplicate_requested_id_is_invalid(self):
        selected=runner.selected_pose([corner_pose(0,0),corner_pose(100,100)],7,"tag36h11",.2)
        self.assertFalse(selected["valid"])
        self.assertEqual(selected["reason"],"DUPLICATE TAG ID")


class ROICameraTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.cam=ROICamera.__new__(ROICamera)
        self.cam.out=Path(self.temp.name)
        self.cam.c=Mock();self.cam.stream=Mock()
        self.cam.roi=(100,200,64,64);self.cam.shape=(2448,2048)
        self.cam.offset_increments=(4,2);self.cam.dimension_increments=(4,2)
        self.cam.known_y_quirk=False;self.cam.header_y_corrections=0
        self.cam.good=self.cam.bad=self.cam.discarded=self.cam.timeouts=self.cam.bad_payloads=0
        self.cam.roi_changes=0;self.cam.last_rejection=None
        self.cam.serial='19476401';self.cam.firmware='1702.2.1.0'
        self.cam.A=SimpleNamespace(BufferStatus=SimpleNamespace(SUCCESS=0),Buffer=Mock())
        self.buffer=Mock()
        self.buffer.get_status.return_value=0
        for name,value in (("x",100),("y",200),("width",64),("height",64)):
            getattr(self.buffer,"get_image_"+name).return_value=value
        self.buffer.get_data.return_value=bytes(64*64)
        self.buffer.get_frame_id.return_value=42;self.buffer.get_timestamp.return_value=123456
        self.cam.stream.timeout_pop_buffer.return_value=self.buffer
        self.cam.stream.try_pop_buffer.return_value=None

    def test_exact_header_and_payload_accept_frame_and_capture_timestamp(self):
        self.assertEqual(self.cam.read().shape,(64,64))
        self.assertEqual(self.cam.last_frame_id,42)
        self.assertEqual(self.cam.last_timestamp_ns,123456)
        self.cam.c.get_integer.assert_not_called()
        self.cam.stream.push_buffer.assert_called_once_with(self.buffer)

    def test_known_y_quirk_requires_fresh_full_roi_readback(self):
        self.cam.known_y_quirk=True
        self.buffer.get_image_y.return_value=100
        self.cam.c.get_region.return_value=self.cam.roi
        self.assertIsNotNone(self.cam.read())
        self.cam.c.get_region.assert_called_once_with()
        self.assertEqual(self.cam.header_y_corrections,1)

    def test_unrecognized_or_unconfirmed_quirk_is_rejected(self):
        self.buffer.get_image_y.return_value=100
        self.assertIsNone(self.cam.read())
        self.cam.known_y_quirk=True
        self.cam.c.get_region.return_value=(100,202,64,64)
        self.assertIsNone(self.cam.read())

    def test_open_enables_only_observed_device_firmware_pairs(self):
        cases=(('19476401','1702.2.1.0',True),('19476401','2103.0.340.0',True),('21440326','2103.0.333.0',True),
               ('21440326','2103.0.340.0',False),('19476401','2103.0.341.0',False),
               ('21440326','1702.2.1.0',False),('21440326','other',False),('unknown','2103.0.333.0',False))
        for serial,firmware,expected in cases:
            with self.subTest(serial=serial,firmware=firmware),patch.object(Camera,'open'):
                self.cam.serial=serial
                self.cam.c.get_device_serial_number.return_value=serial
                self.cam.c.get_region.return_value=(0,0,4096,3000)
                self.cam.c.get_string.side_effect=lambda key:firmware if key=='DeviceFirmwareVersion' else 'All'
                self.cam.c.get_integer_increment.return_value=2
                self.cam.c.get_integer_bounds.return_value=(0,4096)
                self.cam.c.get_gain_bounds.return_value=(0.,48.)
                self.cam.c.get_integer.return_value=1000
                self.cam.c.gv_get_packet_size.return_value=1400
                self.cam.open()
                self.assertEqual(self.cam.known_y_quirk,expected)

    def updated_main_duplicate_header(self):
        # Exact main-camera failure captured in runs/20261026T201955.063997Z.
        self.cam.serial='19476401';self.cam.firmware='2103.0.340.0'
        self.cam.known_y_quirk=(self.cam.serial,self.cam.firmware) in DUPLICATED_Y_HEADER_EVIDENCE
        self.cam.roi=(1040,860,516,936)
        self.cam.c.get_region.return_value=self.cam.roi
        for name,value in (('x',1040),('y',1040),('width',516),('height',936)):
            getattr(self.buffer,'get_image_'+name).return_value=value
        self.buffer.get_data.return_value=bytes(482976)

    def test_updated_main_firmware_accepts_exact_reported_frame_after_readback_and_payload_checks(self):
        self.updated_main_duplicate_header()
        self.assertTrue(self.cam.known_y_quirk)
        raw=self.cam.read()
        self.assertEqual(raw.shape,(936,516));self.assertEqual(self.cam.good,1);self.assertEqual(self.cam.bad,0)
        self.cam.c.get_region.assert_called_once_with()
        self.assertEqual(self.cam.header_y_corrections,1)
        correction=json.loads((self.cam.out/'first-header-y-correction.json').read_text())
        self.assertEqual(correction['camera_id'],'19476401')
        self.assertEqual(correction['firmware'],'2103.0.340.0')
        self.assertEqual(correction['header_roi'],[1040,1040,516,936])
        self.assertEqual(correction['readback_roi'],[1040,860,516,936])
        self.assertEqual(self.cam.last_frame_id,42);self.assertEqual(self.cam.last_timestamp_ns,123456)
        self.cam.stream.push_buffer.assert_called_once_with(self.buffer)

    def test_updated_main_firmware_still_rejects_changed_hardware_readback(self):
        self.updated_main_duplicate_header()
        for readback in ((1044,860,516,936),(1040,862,516,936),(1040,860,520,936),(1040,860,516,938)):
            with self.subTest(readback=readback):
                self.cam.c.get_region.return_value=readback
                self.assertIsNone(self.cam.read())
                self.assertEqual(self.cam.last_rejection['readback_roi'],readback)
                self.assertEqual(self.cam.last_rejection['firmware'],'2103.0.340.0')
        self.assertEqual(self.cam.header_y_corrections,0);self.assertEqual(self.cam.good,0)

    def test_updated_main_firmware_still_rejects_truncated_payload(self):
        self.updated_main_duplicate_header()
        self.buffer.get_data.return_value=bytes(482975)
        self.assertIsNone(self.cam.read())
        self.assertEqual(self.cam.last_rejection['reason'],'payload length')
        self.assertEqual(self.cam.header_y_corrections,0);self.assertEqual(self.cam.good,0)
        self.assertFalse((self.cam.out/'first-header-y-correction.json').exists())

    def test_updated_main_firmware_does_not_mask_other_header_mismatches(self):
        self.updated_main_duplicate_header()
        for field,value in (('x',1044),('y',862),('width',520),('height',938)):
            with self.subTest(field=field):
                getter=getattr(self.buffer,'get_image_'+field);original=getter.return_value
                getter.return_value=value
                self.assertIsNone(self.cam.read())
                getter.return_value=original
        self.cam.c.get_region.assert_not_called()
        self.assertEqual(self.cam.header_y_corrections,0)

    def test_unknown_main_firmware_remains_rejected_with_useful_diagnostics(self):
        self.updated_main_duplicate_header()
        self.cam.firmware='unrecognized';self.cam.known_y_quirk=False
        self.assertIsNone(self.cam.read())
        self.assertEqual(self.cam.last_rejection['firmware'],'unrecognized')
        self.assertFalse(self.cam.last_rejection['known_y_header_quirk'])
        self.assertIsNone(self.cam.last_rejection['readback_roi'])
        self.cam.c.get_region.assert_not_called()

    def secondary_duplicate_header(self):
        # Reproduce the actual rejected secondary frame from 20261023T021405.
        self.cam.serial='21440326';self.cam.firmware='2103.0.333.0';self.cam.known_y_quirk=True
        self.cam.shape=(4096,3000);self.cam.roi=(1948,2070,512,512)
        self.cam.c.get_region.return_value=self.cam.roi
        for name,value in (('x',1948),('y',1948),('width',512),('height',512)):
            getattr(self.buffer,'get_image_'+name).return_value=value
        self.buffer.get_data.return_value=bytes(512*512)

    def test_observed_secondary_header_is_corrected_only_after_readback_and_payload_validation(self):
        self.secondary_duplicate_header()
        raw=self.cam.read()
        self.assertEqual(raw.shape,(512,512));self.assertEqual(self.cam.good,1);self.assertEqual(self.cam.bad,0)
        self.assertEqual(self.cam.header_y_corrections,1)
        correction=json.loads((self.cam.out/'first-header-y-correction.json').read_text())
        self.assertEqual(correction['camera_id'],'21440326')
        self.assertEqual(correction['firmware'],'2103.0.333.0')
        self.assertEqual(correction['header_roi'],[1948,1948,512,512])
        self.assertEqual(correction['readback_roi'],[1948,2070,512,512])
        self.assertEqual(self.cam.last_frame_id,42);self.assertEqual(self.cam.last_timestamp_ns,123456)
        self.cam.stream.push_buffer.assert_called_once_with(self.buffer)

    def test_secondary_correction_rejects_any_changed_active_roi_field(self):
        self.secondary_duplicate_header()
        for readback in ((1952,2070,512,512),(1948,2072,512,512),(1948,2070,516,512),(1948,2070,512,514)):
            with self.subTest(readback=readback):
                self.cam.c.get_region.return_value=readback
                self.assertIsNone(self.cam.read())
        self.assertEqual(self.cam.header_y_corrections,0);self.assertEqual(self.cam.good,0)

    def test_secondary_correction_rejects_truncated_payload_and_does_not_record_acceptance(self):
        self.secondary_duplicate_header()
        self.buffer.get_data.return_value=bytes(512*512-1)
        self.assertIsNone(self.cam.read())
        self.assertEqual(self.cam.last_rejection['reason'],'payload length')
        self.assertEqual(self.cam.header_y_corrections,0);self.assertEqual(self.cam.good,0)
        self.assertFalse((self.cam.out/'first-header-y-correction.json').exists())

    def test_secondary_correction_never_accepts_unrelated_header_mismatches(self):
        self.secondary_duplicate_header()
        for field,value in (('x',1952),('y',2072),('width',516),('height',514)):
            with self.subTest(field=field):
                getter=getattr(self.buffer,'get_image_'+field);original=getter.return_value
                getter.return_value=value
                self.assertIsNone(self.cam.read())
                getter.return_value=original
        self.cam.c.get_region.assert_not_called()
        self.assertEqual(self.cam.header_y_corrections,0)

    def test_truncated_payload_is_rejected_even_with_success_status(self):
        self.buffer.get_data.return_value=bytes(64*64-1)
        self.assertIsNone(self.cam.read())
        self.assertEqual(self.cam.bad_payloads,1)
        self.cam.stream.push_buffer.assert_called_once_with(self.buffer)

    def test_freshest_buffer_wins_and_discarded_buffer_is_returned(self):
        older=Mock();older.get_status.return_value=0
        self.cam.stream.timeout_pop_buffer.return_value=older
        self.cam.stream.try_pop_buffer.side_effect=[self.buffer,None]
        self.assertIsNotNone(self.cam.read())
        self.assertEqual(self.cam.discarded,1)
        self.assertEqual(self.cam.stream.push_buffer.call_count,2)

    def test_roi_change_replaces_stream_and_checks_readback_before_restart(self):
        desired=(120,220,512,512)
        self.cam.c.get_region.return_value=desired
        self.cam.c.get_payload.return_value=512*512
        self.assertTrue(self.cam.set_roi(desired))
        self.assertEqual(self.cam.roi,desired)
        self.assertEqual(self.cam.c.create_stream.return_value.push_buffer.call_count,8)
        self.cam.c.start_acquisition.assert_called_once()
        calls=self.cam.c.method_calls
        self.assertEqual(calls[0][0],"stop_acquisition")

    def test_invalid_roi_does_not_change_hardware(self):
        for roi in ((101,200,512,512),(-4,0,512,512),(2400,0,512,512),(0,0,513,512)):
            with self.subTest(roi=roi),self.assertRaises(ValueError):self.cam.set_roi(roi)
        self.cam.c.stop_acquisition.assert_not_called()

    def test_mismatched_roi_readback_never_restarts_stream(self):
        self.cam.c.get_region.return_value=(0,0,512,512)
        with self.assertRaisesRegex(RuntimeError,"readback mismatch"):
            self.cam.set_roi((120,220,512,512))
        self.cam.c.start_acquisition.assert_not_called()

    def test_close_zeroes_offsets_before_original_settings_restoration(self):
        self.cam.original={"region":[0,0,2448,2048]}
        with patch.object(Camera,"close",return_value=[]) as restore:
            self.assertEqual(self.cam.close(),[])
        self.cam.c.set_integer.assert_any_call("OffsetX",0)
        self.cam.c.set_integer.assert_any_call("OffsetY",0)
        restore.assert_called_once()

    def test_camera_serial_selects_native_dimensions_without_opening_device(self):
        with patch("camera.import_aravis"):
            cam=Camera(SimpleNamespace(serial="21440326"),self.cam.out)
        self.assertEqual(cam.shape,(4096,3000))
        self.assertEqual(cam.model,"Blackfly S BFS-PGE-122S6C")

    def test_restoration_sets_dimensions_before_nonzero_startup_offsets(self):
        self.cam.original={"region":[1000,500,1024,512],"IspEnable":False,
                           "PixelFormat":"BayerRG8","ExposureTime":20000.,"Gain":0.,
                           "AcquisitionFrameRate":12.,"AcquisitionFrameRateEnable":True,
                           "AcquisitionMode":"Continuous","TriggerMode":"Off",
                           "GainAuto":"Off","ExposureAuto":"Off"}
        self.cam.read_settings=Mock(return_value=self.cam.original)
        self.assertEqual(Camera.close(self.cam),[])
        writes=[call.args for call in self.cam.c.set_integer.call_args_list]
        self.assertEqual(writes,[("OffsetX",0),("OffsetY",0),("Width",1024),
                                ("Height",512),("OffsetX",1000),("OffsetY",500)])

    def test_both_supplied_calibrations_have_matching_sensor_identity_and_model(self):
        folder=Path(__file__).resolve().parent
        for file,serial,shape,model in ((folder/"calibration.json","19476401",[2448,2048],"fisheye"),
                (folder/"calibrations/21440326.json","21440326",[4096,3000],"pinhole")):
            with self.subTest(serial=serial):
                calibration,_,_,actual_model=load_calibration(file)
                self.assertEqual(calibration["serial"],serial)
                self.assertEqual(calibration["image_size"],shape)
                self.assertEqual(actual_model,model)


class RateTests(unittest.TestCase):
    def test_camera_hz_includes_skipped_frames_but_pose_rate_does_not(self):
        sensor=SensorRate()
        sensor.add(1,1_000_000_000)
        self.assertAlmostEqual(sensor.add(3,1_040_000_000),50.)
        poses=dict(object={"valid":True},robot={"valid":True})
        rates=FrameRates();rates.add(0.,poses)
        values=rates.add(.04,dict(poses,robot={"valid":False}))
        self.assertAlmostEqual(values["processed_hz"],25.)
        self.assertEqual(values["complete_pose_hz"],0.)
        self.assertEqual(values["object_pose_hz"],25.)

    def test_device_frame_wrap_and_timestamp_reset(self):
        sensor=SensorRate();sensor.add(65535,1_000_000_000)
        self.assertEqual(sensor.add(0,1_020_000_000),50.)
        self.assertEqual(sensor.add(1,0),0.)


class ROSRunnerTests(unittest.TestCase):
    def run_mocked_camera(self, *, detection_error=None, request_snapshot=False):
        class FakeCamera:
            def __init__(self):
                self.roi=(0,0,2448,2048);self.shape=(2448,2048)
                self.offset_increments=(4,2);self.dimension_increments=(4,2)
                self.last_frame_id=self.last_timestamp_ns=0
                self.roi_changes=self.discarded=self.bad_payloads=self.header_y_corrections=0
                self.c=Mock();self.c.get_float.return_value=25.
                self.open=Mock();self.close=Mock(return_value=[])
            def read(self):
                self.last_frame_id+=1;self.last_timestamp_ns+=20_000_000
                return np.full((self.roi[3],self.roi[2]),128,np.uint8)
            def set_roi(self,roi):self.roi=roi;self.roi_changes+=1
        cam=FakeCamera()
        publisher=Mock()
        publisher.context.ok.side_effect=[True,True,False,True] if detection_error is None else [True,True]
        publisher.now.side_effect=["CAPTURE1","CAPTURE2"]
        capture=Mock(return_value='requested snapshot')
        publisher.snapshot_capture=capture
        def register(pub,callback):
            pub.snapshot_callback=callback
        def spin():
            if request_snapshot and cam.last_frame_id==1:
                publisher.snapshot_callback()
        publisher.spin_once.side_effect=spin
        detector=Mock()
        detector.detect.return_value=[corner_pose(1000,900),corner_pose(1200,900,tag_id=1)]
        detector.detect.side_effect=detection_error
        with tempfile.TemporaryDirectory() as tmp,ExitStack() as stack:
            stack.enter_context(patch.object(runner,"TagPosePublisher",return_value=publisher))
            stack.enter_context(patch.object(runner,"register_snapshot_service",side_effect=register))
            stack.enter_context(patch.object(runner,"capture_goal_snapshot",capture))
            stack.enter_context(patch.object(runner,"ROICamera",return_value=cam))
            stack.enter_context(patch.object(runner,"TagDetector",return_value=detector))
            stack.enter_context(patch.object(runner,"open",return_value=Mock()))
            stack.enter_context(patch.object(runner.fcntl,"flock"))
            result=runner.main(["--live","--camera","MOCK","--object-tag-id","7","--robot-tag-id","1",
                                "--hz","0","--resolution","512","--report-interval","0","--out",str(Path(tmp)/"run")])
            self.assertFalse((Path(tmp)/"run/poses.jsonl").exists())
            self.assertFalse((Path(tmp)/"run/latest-pose.json").exists())
            self.assertFalse((Path(tmp)/"run/goal_snapshots").exists())
        cam.close.assert_called_once();publisher.close.assert_called_once()
        return result,publisher,detector,cam

    def test_live_roi_keeps_same_frame_array_contract_and_original_capture_stamp(self):
        result,publisher,detector,cam=self.run_mocked_camera()
        self.assertEqual(result,0)
        self.assertEqual(detector.detect.call_count,2)
        self.assertEqual(detector.detect.call_args_list[0].kwargs["roi_offset"],(0,0))
        self.assertNotEqual(detector.detect.call_args_list[1].kwargs["roi_offset"],(0,0))
        for index,stamp in ((1,"CAPTURE1"),(2,"CAPTURE2")):
            poses,actual_stamp=publisher.publish.call_args_list[index].args
            self.assertEqual(actual_stamp,stamp)
            self.assertEqual(poses["object"]["frame_id"],poses["robot"]["frame_id"])
            self.assertEqual(set(poses),{"object","robot"})
        self.assertGreater(cam.roi_changes,0)
        publisher.snapshot_capture.assert_not_called()

    def test_detection_failure_invalidates_and_restores_camera(self):
        result,publisher,_,_=self.run_mocked_camera(detection_error=RuntimeError("detector failed"))
        self.assertEqual(result,1)
        final=publisher.publish.call_args.args[0]
        self.assertFalse(final["object"]["valid"])
        self.assertFalse(final["robot"]["valid"])
        self.assertEqual(final["object"]["reason"],"ERROR")

    def test_snapshot_capture_occurs_only_when_service_is_requested(self):
        result,publisher,detector,cam=self.run_mocked_camera(request_snapshot=True)
        self.assertEqual(result,0)
        publisher.snapshot_capture.assert_called_once()
        self.assertIs(publisher.snapshot_capture.call_args.args[0],cam)
        self.assertIs(publisher.snapshot_capture.call_args.args[1],detector)
        self.assertNotEqual(detector.detect.call_args_list[1].kwargs['roi_offset'],(0,0))

    def test_bad_rate_is_rejected_before_camera_or_ros_setup(self):
        with patch.object(runner,"ROICamera") as camera,patch.object(runner,"TagPosePublisher") as publisher:
            with self.assertRaises(SystemExit):
                runner.main(["--live","--camera","MOCK","--object-tag-id","7","--robot-tag-id","1","--hz","nan"])
        camera.assert_not_called();publisher.assert_not_called()

    def test_bad_roi_search_interval_is_rejected_before_camera_or_ros_setup(self):
        with patch.object(runner,'ROICamera') as camera,patch.object(runner,'TagPosePublisher') as publisher:
            with self.assertRaises(SystemExit):
                runner.main(['--live','--dual-camera','--object-tag-id','7','--robot-tag-id','1',
                             '--roi-search-interval','-1'])
        camera.assert_not_called();publisher.assert_not_called()


if __name__=="__main__":
    unittest.main()
