"""Deterministic tag-loss holding tests: no ROS, cameras, or robot commands."""
from copy import deepcopy
import unittest

from pose_buffer import TagPoseBuffer


def poses(frame=1):
    return {name:dict(valid=True,tag_id=tag_id,family='tag36h11',tag_size_m=size,
                     rvec=[0.,0.,0.],tvec_m=[x,0.,2.],frame_id=frame,reason='TRACKING')
            for name,tag_id,size,x in (('object',7,.2,1.),('robot',1,.12,0.))}


def missing(frame=2):
    return {name:dict(pose,valid=False,reason='TAG NOT FOUND') for name,pose in poses(frame).items()}


class TagPoseBufferTests(unittest.TestCase):
    def setUp(self):self.buffer=TagPoseBuffer(.2)

    def apply(self,reading,stamp=1_000_000_000,now=None,camera='19476401',frame='main_optical'):
        return self.buffer.apply(reading,camera_id=camera,camera_frame=frame,
                                 stamp_ns=stamp,now_ns=stamp if now is None else now)

    def test_fresh_and_held_records_keep_correct_flags_original_time_and_frame(self):
        first=self.apply(poses())
        self.assertTrue(first['object']['valid']);self.assertFalse(first['object']['buffered'])
        held=self.apply(missing(2),1_100_000_000)
        for name in ('object','robot'):
            self.assertFalse(held[name]['valid']);self.assertTrue(held[name]['buffered'])
            self.assertEqual(held[name]['measurement_stamp_ns'],1_000_000_000)
            self.assertEqual(held[name]['measurement_frame_number'],1)
            self.assertEqual(held[name]['frame_id'],2)
            self.assertEqual(held[name]['tvec_m'],first[name]['tvec_m'])

    def test_repeated_missing_frames_do_not_refresh_original_measurement(self):
        self.apply(poses())
        for stamp in (1_050_000_000,1_100_000_000,1_200_000_000):
            self.assertTrue(self.apply(missing(),stamp)['object']['buffered'])
        expired=self.apply(missing(),1_200_000_001)
        self.assertFalse(expired['object']['buffered']);self.assertFalse(expired['object']['valid'])
        self.assertEqual(expired['object']['measurement_stamp_ns'],0)

    def test_uses_original_capture_age_not_publication_time(self):
        self.apply(poses(),now=1_150_000_000)
        self.assertFalse(self.apply(missing(),1_160_000_000,now=1_210_000_000)['robot']['buffered'])

    def test_each_tag_is_held_independently_and_real_reacquisition_replaces_cache(self):
        self.apply(poses())
        partial=missing();partial['object']=poses(2)['object']
        partial['object']['tvec_m']=[3.,0.,2.]
        result=self.apply(partial,1_100_000_000)
        self.assertTrue(result['object']['valid']);self.assertTrue(result['robot']['buffered'])
        later=self.apply(missing(3),1_250_000_000)
        self.assertTrue(later['object']['buffered']);self.assertFalse(later['robot']['buffered'])
        self.assertEqual(later['object']['tvec_m'],[3.,0.,2.])
        self.assertEqual(later['object']['measurement_stamp_ns'],1_100_000_000)

    def test_no_buffer_exists_until_a_real_detection(self):
        self.assertFalse(self.apply(missing())['object']['buffered'])

    def test_disabled_hold_never_returns_buffered_measurements(self):
        self.buffer=TagPoseBuffer(0)
        self.apply(poses());self.assertFalse(self.apply(missing(),1_010_000_000)['object']['buffered'])

    def test_camera_streams_cannot_borrow_each_others_pose(self):
        self.apply(poses())
        other=self.apply(missing(),1_010_000_000,camera='21440326',frame='secondary_optical')
        self.assertFalse(other['object']['buffered'])
        self.assertTrue(self.apply(missing(),1_020_000_000)['object']['buffered'])

    def test_changed_frame_tag_id_family_or_size_cannot_reuse_old_pose(self):
        for change in ({'tag_id':8},{'family':'tag25h9'},{'tag_size_m':.3}):
            self.buffer=TagPoseBuffer(.2);self.apply(poses())
            reading=missing();reading['object'].update(change)
            self.assertFalse(self.apply(reading,1_010_000_000)['object']['buffered'])
        self.buffer=TagPoseBuffer(.2);self.apply(poses())
        self.assertFalse(self.apply(missing(),1_010_000_000,frame='changed_optical')['object']['buffered'])

    def test_capture_errors_shutdown_and_rejected_poses_clear_cache(self):
        for reason in ('ERROR','STOPPED','STARTING','NO NEW CAMERA FRAME','NO CURRENT FRAME',
                       'REPEATED CAMERA FRAME','DUPLICATE TAG ID','HIGH REPROJECTION ERROR','AMBIGUOUS / TILT TAG',
                       'NOT TRACKED BY THIS CAMERA'):
            with self.subTest(reason=reason):
                self.buffer=TagPoseBuffer(.2);self.apply(poses())
                invalid={name:dict(pose,reason=reason) for name,pose in missing().items()}
                self.assertFalse(self.apply(invalid,1_010_000_000)['object']['buffered'])
                self.assertFalse(self.apply(missing(),1_020_000_000)['object']['buffered'])

    def test_replayed_fresh_frame_does_not_refresh_the_cached_stamp(self):
        self.apply(poses(),1_050_000_000)
        replay=poses();replay['object']['tvec_m']=[9.,0.,2.]
        self.apply(replay,1_000_000_000,now=1_060_000_000)
        held=self.apply(missing(),1_100_000_000)
        self.assertEqual(held['object']['measurement_stamp_ns'],1_050_000_000)
        self.assertEqual(held['object']['tvec_m'],[1.,0.,2.])

    def test_input_and_returned_data_do_not_mutate_the_cache(self):
        original=poses();expected=deepcopy(original)
        returned=self.apply(original)
        self.assertEqual(original,expected)
        original['object']['tvec_m'][0]=8.;returned['object']['tvec_m'][0]=9.
        self.assertEqual(self.apply(missing(),1_010_000_000)['object']['tvec_m'][0],1.)

    def test_invalid_time_limit_is_rejected(self):
        for value in (-1.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):TagPoseBuffer(value)


if __name__=='__main__':unittest.main()
