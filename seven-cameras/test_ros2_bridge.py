"""Fast SDK/ROS-free regression checks. Run: python3 test_ros2_bridge.py."""
import copy
import json
import math
from pathlib import Path
import unittest

from ros2_core import PoseSelector, demo_packet, inverse, matrix, multiply, quaternion

ROOT = Path(__file__).resolve().parent
PROFILE = 'original-200-120'
SIZES = {'7': .2, '1': .12, '2': .146}
IDENTITY = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]]


def bundle():
    main = [[0., -1., 0., .5], [1., 0., 0., -.2], [0., 0., 1., .1], [0., 0., 0., 1.]]
    secondary = copy.deepcopy(IDENTITY); secondary[0][3] = 1.
    return dict(id='fixture', reference='flir-12mp', cameras={
        'flir-5mp': dict(T_reference_camera=main), 'flir-12mp': dict(T_reference_camera=secondary)})


def packet(b=None, seq=1):
    b = b or bundle()
    p = demo_packet(b, SIZES, PROFILE, 'flir-5mp', seq)
    p['observations']['flir-5mp']['frame']['received_ns'] = seq*1000000
    return p


class CoreTests(unittest.TestCase):
    def setUp(self):
        self.b = bundle(); self.selector = PoseSelector(self.b, SIZES, PROFILE)

    def run_packet(self, p, clock=100., age=0.):
        return self.selector.process(p, int(clock*1e9), clock, age)

    def test_main_frame_identity_and_tag_sizes(self):
        s, raw, updates = self.run_packet(packet())
        self.assertEqual(len(raw), 2); self.assertEqual(len(updates), 2)
        self.assertTrue(s['targets']['object']['valid'])
        self.assertAlmostEqual(s['targets']['object']['T_main_tag'][0][3], .2)
        self.assertEqual(s['frame_id'], 'flir_camera_optical_frame')

    def test_extrinsic_direction_with_rotation(self):
        p = packet(); obs = p['observations'].pop('flir-5mp'); obs['camera'] = 'flir-12mp'
        for tag in obs['tags']:
            target_in_main = tag['T_camera_tag']
            tag['T_camera_tag'] = multiply(inverse(self.b['cameras']['flir-12mp']['T_reference_camera']),
                                          multiply(self.b['cameras']['flir-5mp']['T_reference_camera'], target_in_main))
        p['observations']['flir-12mp'] = obs; p['cameras'] = {'flir-12mp': dict(state='receiving')}
        s, _, _ = self.run_packet(p)
        self.assertAlmostEqual(s['targets']['object']['T_main_tag'][0][3], .2)
        self.assertAlmostEqual(s['targets']['robot']['T_main_tag'][0][3], -.2)

    def test_repeated_frame_never_republishes_or_refreshes_time(self):
        p = packet(); first, _, updates = self.run_packet(p)
        stamp = first['targets']['object']['stamp_ns']
        later, raw, updates = self.run_packet(p, 100.1)
        self.assertEqual(raw, []); self.assertEqual(updates, [])
        self.assertEqual(later['targets']['object']['stamp_ns'], stamp)
        self.assertAlmostEqual(later['targets']['object']['age_s'], .1)
        stale, _, updates = self.run_packet(p, 100.251)
        self.assertFalse(stale['targets']['object']['valid']); self.assertEqual(updates, [])

    def test_round_trip_and_source_decode_cost_are_counted(self):
        p = packet(seq=1000); p['observations']['flir-5mp']['frame']['host_receipt_ns'] = 900000000
        s, _, _ = self.run_packet(p, age=.16)
        self.assertFalse(s['targets']['object']['valid'])

    def test_reordered_frame_does_not_regress(self):
        self.run_packet(packet(seq=1)); self.run_packet(packet(seq=2), 100.01)
        s, _, updates = self.run_packet(packet(seq=1), 100.02)
        self.assertFalse(s['targets']['object']['valid']); self.assertEqual(updates, [])

    def test_epoch_change_allows_counter_restart(self):
        self.run_packet(packet(seq=9)); p = packet(seq=1)
        p['observations']['flir-5mp']['frame']['epoch'] = 'new-camera-start'
        s, _, updates = self.run_packet(p, 100.01)
        self.assertTrue(s['targets']['object']['valid']); self.assertEqual(len(updates), 2)

    def test_invalid_and_unknown_size_rejected(self):
        for field, value in [('ambiguous', True), ('duplicate_id', True), ('buffered', True),
                             ('pose_valid', False), ('size_m', .175), ('rms_px', 2.1), ('rms_px', float('nan'))]:
            with self.subTest(field=field):
                p = packet(); p['observations']['flir-5mp']['tags'][0][field] = value
                s, _, _ = self.run_packet(p)
                self.assertFalse(s['targets']['object']['valid'])

    def test_duplicate_tag_in_one_view_is_not_resolved_by_other(self):
        p = packet(); p['observations']['flir-5mp']['tags'].append(copy.deepcopy(p['observations']['flir-5mp']['tags'][0]))
        s, raw, _ = self.run_packet(p)
        self.assertEqual(s['targets']['object']['reason'], 'duplicate_id')
        self.assertTrue(all(v['tag_id'] != 7 for v in raw))

    def test_config_mismatch_rejected_and_stop_clears_validity(self):
        for field, value in [('profile', 'print-175-110'), ('state', 'stopped'), ('reference', 'different')]:
            p = packet(); p[field] = value
            s, _, updates = self.run_packet(p)
            self.assertFalse(s['targets']['robot']['valid']); self.assertEqual(updates, [])

    def test_calibration_mismatch_and_missing_epoch_rejected(self):
        for mutate in [lambda o: o.update(calibration_id='other'), lambda o: o['frame'].pop('epoch')]:
            p = packet(); mutate(p['observations']['flir-5mp'])
            s, _, _ = self.run_packet(p)
            self.assertFalse(s['targets']['object']['valid'])

    def test_pin_never_falls_back_silently(self):
        self.selector = PoseSelector(self.b, SIZES, PROFILE, pins={'object': 'flir-12mp'})
        s, _, _ = self.run_packet(packet())
        self.assertFalse(s['targets']['object']['valid']); self.assertTrue(s['targets']['robot']['valid'])

    def test_invalid_matrix_or_negative_depth(self):
        for transform in [copy.deepcopy(IDENTITY), [[float('nan')]*4]*4,
                          [[-1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 2.], [0., 0., 0., 1.]]]:
            p = packet(); p['observations']['flir-5mp']['tags'][0]['T_camera_tag'] = transform
            s, _, _ = self.run_packet(p)
            self.assertFalse(s['targets']['object']['valid'])

    def test_half_turn_quaternion(self):
        for axis in range(3):
            t = copy.deepcopy(IDENTITY)
            for k in range(3): t[k][k] = 1. if k == axis else -1.
            q = quaternion(matrix(t))
            self.assertAlmostEqual(abs(q[axis]), 1.); self.assertAlmostEqual(sum(v*v for v in q), 1.)

    def test_real_seven_camera_bundle_is_rigid_and_both_profiles_valid(self):
        cfg = json.loads((ROOT/'config.json').read_text()); b = json.loads((ROOT/cfg['calibration']).read_text())
        for profile, sizes in cfg['profiles'].items():
            selector = PoseSelector(b, sizes, profile)
            p = demo_packet(b, sizes, profile, 'flir-5mp', 1)
            s, _, updates = selector.process(p, 100000000000, 100.)
            self.assertTrue(s['targets']['object']['valid']); self.assertEqual(len(updates), 2)


if __name__ == '__main__':
    unittest.main()
