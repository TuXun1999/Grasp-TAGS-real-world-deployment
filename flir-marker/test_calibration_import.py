"""Offline checks of the October calibration import; no cameras, ROS nodes or Spot commands."""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from camera_config import CAMERA_ADDRESSES, MAIN_CAMERA_ID as MAIN, SECONDARY_CAMERA_ID as SECONDARY
from camera_pose_fusion import MainCameraPoseFusion, rigid_transform
from camera_tag_pose import CameraTagPose, CameraTagPoseArray
from marker_pose import estimate_tag_pose, load_calibration, project, tag_points

FRAMES = {serial: f'flir_camera_{serial}_optical_frame' for serial in (MAIN, SECONDARY)}


class CalibrationImportTests(unittest.TestCase):
    def setUp(self):
        self.active = json.loads((ROOT/'camera_extrinsics.json').read_text())
        self.pair = json.loads((ROOT/self.active['source']['file']).read_text())

    def test_active_intrinsics_match_serial_matched_connected_calibration(self):
        for serial, role, active, size, model in (
                (MAIN, 'flir-5mp', 'flir-marker/calibration.json', [2448, 2048], 'fisheye'),
                (SECONDARY, 'flir-12mp', 'flir-marker/calibrations/21440326.json', [4096, 3000], 'pinhole')):
            with self.subTest(serial=serial):
                data, k, d, actual_model = load_calibration(ROOT/active)
                expected = self.pair['cameras'][role]
                np.testing.assert_array_equal(k, expected['intrinsics']['K'])
                np.testing.assert_array_equal(d, expected['intrinsics']['distortion'])
                self.assertEqual(data['source_intrinsics'], expected['intrinsics'])
                self.assertEqual(data['source']['intrinsics_id'], expected['intrinsics_id'])
                self.assertTrue(data['accepted']);self.assertTrue(all(data['quality_checks'].values()))
                self.assertEqual(data['serial'], serial);self.assertEqual(data['image_size'], size)
                self.assertEqual(actual_model, model);self.assertEqual(k.shape, (3, 3))
                self.assertEqual(len(d), 4 if model == 'fisheye' else 5)

    def test_import_converts_reference_12mp_to_main_5mp_in_the_correct_direction(self):
        self.assertEqual(self.active['main_camera_id'], MAIN)
        self.assertEqual(self.active['secondary_camera_id'], SECONDARY)
        self.assertEqual(self.active['main_camera_ip'], CAMERA_ADDRESSES[MAIN])
        self.assertEqual(self.active['secondary_camera_ip'], CAMERA_ADDRESSES[SECONDARY])
        self.assertEqual(self.active['main_camera_frame'], FRAMES[MAIN])
        self.assertEqual(self.active['secondary_camera_frame'], FRAMES[SECONDARY])
        matrix = rigid_transform(self.active['main_T_secondary'])
        reference_T_main = rigid_transform(self.pair['cameras']['flir-5mp']['T_reference_camera'])
        reference_T_secondary = rigid_transform(self.pair['cameras']['flir-12mp']['T_reference_camera'])
        np.testing.assert_allclose(matrix, np.linalg.inv(reference_T_main) @ reference_T_secondary, atol=1e-12)
        point = np.array([.2, -.3, 2., 1.])
        np.testing.assert_allclose(reference_T_main @ matrix @ point, reference_T_secondary @ point, atol=1e-12)
        self.assertAlmostEqual(np.linalg.norm(matrix[:3, 3]), self.active['camera_center_distance_m'])

    def test_pair_and_third_camera_goal_conversion_use_the_same_calibration(self):
        from third_camera import ThirdCameraCalibration
        third = ThirdCameraCalibration()
        self.assertEqual(third.data, self.pair)
        np.testing.assert_allclose(np.asarray(self.active['main_T_secondary']) @ third.main_from_third(SECONDARY),
                                   third.main_from_third(MAIN), atol=1e-12)

    def test_source_acceptance_metric_limitations_and_hashes_are_preserved(self):
        self.assertIs(self.active['accepted'], self.pair['accepted'])
        self.assertIs(self.active['metric_accuracy_verified'], False)
        self.assertEqual(self.active['status'], self.pair['status'])
        self.assertEqual(self.active['timing'], self.pair['timing'])
        self.assertEqual(self.active['note'], self.pair['note'])
        source = self.active['source']
        for path_key, hash_key in (('file', 'sha256'), ('targets_file', 'targets_sha256')):
            self.assertEqual(hashlib.sha256((ROOT/source[path_key]).read_bytes()).hexdigest(), source[hash_key])
        for serial in (MAIN, SECONDARY):
            record = source['intrinsics'][serial]
            self.assertEqual(hashlib.sha256((ROOT/record['file']).read_bytes()).hexdigest(), record['sha256'])
            self.assertEqual(hashlib.sha256((ROOT/record['source_file']).read_bytes()).hexdigest(), record['source_sha256'])
        self.assertEqual(self.active['tag_configuration'], ['tag36h11', 7, .2, 1, .12])

    def test_calibration_source_paths_resolve_inside_the_repository(self):
        source = self.active['source']
        paths = [source[key] for key in ('file', 'targets_file')]
        for record in source['intrinsics'].values():
            paths.extend([record['file'], record['source_file']])
        for path in paths:
            with self.subTest(path=path):
                self.assertFalse(Path(path).is_absolute())
                resolved = (ROOT/path).resolve(strict=True)
                self.assertTrue(resolved.is_relative_to(ROOT))

    def test_reorganized_bundle_manifests_match_every_packaged_file(self):
        for relative in ('flir-marker/calibrations/source-20261026', 'flir-marker/extrinsics/source-20261026',
                         'flir-marker/flir-camera-power/upstream/20261026',
                         'confirmed-tags-200-120mm-and-extrinsics/confirmed-tags-and-extrinsics'):
            bundle = ROOT/relative
            manifest = bundle/'MANIFEST.sha256'
            expected = set()
            for line in manifest.read_text().splitlines():
                digest, name = line.split(maxsplit=1)
                with self.subTest(bundle=relative, name=name):
                    path = (bundle/name).resolve(strict=True)
                    self.assertTrue(path.is_relative_to(bundle))
                    self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), digest)
                    expected.add(name)
            actual = {path.name for path in bundle.iterdir()
                      if path.is_file() and path.name != 'MANIFEST.sha256'}
            self.assertEqual(actual, expected)

    def test_active_fusion_maps_split_detections_to_main_frame(self):
        fusion = MainCameraPoseFusion(CAMERA_ADDRESSES[MAIN], CAMERA_ADDRESSES[SECONDARY], FRAMES,
                                     extrinsics_path=ROOT/'camera_extrinsics.json')
        obj = np.eye(4);obj[:3, 3] = [.5, .2, 2.]
        robot = np.eye(4);robot[:3, 3] = [.1, -.3, 1.5]
        stamp = 1_000_000_000
        readings = {}
        for serial in (MAIN, SECONDARY):
            to_native = np.eye(4) if serial == MAIN else np.linalg.inv(fusion.main_T_secondary)
            object_tag = CameraTagPose(7, 'object', .2, True, 'TRACKING', to_native @ obj,
                                      camera_id=serial, stamp_ns=stamp)
            robot_tag = CameraTagPose(1, 'robot', .12, True, 'TRACKING', to_native @ robot,
                                     camera_id=serial, stamp_ns=stamp)
            if serial == MAIN:
                robot_tag = replace(robot_tag, detected=False, T_camera_tag=None)
            else:
                object_tag = replace(object_tag, detected=False, T_camera_tag=None)
            readings[serial] = CameraTagPoseArray(object_tag, robot_tag, 'tag36h11', 'synthetic', 0., 1,
                                                  FRAMES[serial], stamp, serial)
        fused = fusion.fuse(readings)
        self.assertTrue(fused.fresh_complete)
        self.assertEqual(fused.object.camera_id, MAIN);self.assertEqual(fused.robot.camera_id, SECONDARY)
        np.testing.assert_allclose(fused.object.T_camera_tag, obj, atol=1e-12)
        np.testing.assert_allclose(fused.robot.T_camera_tag, robot, atol=1e-12)

    def test_each_updated_lens_model_supports_synthetic_projection_and_pose_recovery(self):
        for path in ('flir-marker/calibration.json', 'flir-marker/calibrations/21440326.json'):
            with self.subTest(path=path):
                _, k, d, model = load_calibration(ROOT/path)
                rv = np.array([.25, -.35, .1]);tv = np.array([.1, -.05, 1.5])
                corners = project(tag_points(.2), rv, tv, k, d, model)
                pose = estimate_tag_pose(corners, .2, k, d, model, min_gap_px=0.)
                self.assertTrue(pose['valid'], pose)
                np.testing.assert_allclose(pose['tvec_m'], tv, atol=1e-6)
                np.testing.assert_allclose(np.array(pose['T_camera_tag'])[:3, :3], cv2.Rodrigues(rv)[0], atol=1e-5)


if __name__ == '__main__':
    unittest.main()
