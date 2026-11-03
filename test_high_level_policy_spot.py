"""XY/yaw goal stopping tests: synthetic observations, no camera or Spot commands."""
from contextlib import redirect_stdout
import io
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np
import torch

import high_level_policy_spot as runner
from camera_tag_pose import CameraPoseUnavailable
from robot import OBS_TERMS


def observation(x, y=0., yaw=0.):
    obs = torch.zeros(1, 63)
    obs[0, 60:62] = torch.tensor([x, y])
    obs[0, 62] = yaw
    return obs


class GoalStopTests(unittest.TestCase):
    def environment(self, readings):
        env = Mock()
        env.last_action = torch.zeros(1, 12)
        env.get_observations.return_value = readings[0]
        self.executed = []

        def step(action):
            self.executed.append(action.detach().clone())
            env.last_action = action.detach().clone()
            return readings[min(len(self.executed), len(readings)-1)]

        env.step.side_effect = step
        policy = Mock(return_value=torch.tensor(
            [[.4, 0., .2, .01, -.02, .03, -.04, .05, .01, 0., 0., 0.]]))
        return env, policy

    def run_silently(self, env, policy, steps, threshold=.02, angular_threshold=10.):
        with redirect_stdout(io.StringIO()) as output:
            runner.run_policy(env, policy, steps, threshold, angular_threshold)
        return output.getvalue()

    def test_goal_observation_slice_matches_actual_named_observation_layout(self):
        start = 0
        found = set()
        for name, size in OBS_TERMS:
            if name == 'obj_to_goal_pos_local':
                self.assertEqual((runner.GOAL_POSITION_OBS_SLICE.start, runner.GOAL_POSITION_OBS_SLICE.stop),
                                 (start, start+size))
                self.assertEqual(size, 2)
                found.add(name)
            elif name == 'obj_to_goal_rot_local':
                self.assertEqual(runner.GOAL_YAW_OBS_INDEX, start)
                self.assertEqual(size, 1)
                found.add(name)
            start += size
        self.assertEqual(found, {'obj_to_goal_pos_local', 'obj_to_goal_rot_local'})
        self.assertEqual(sum(size for _, size in OBS_TERMS), 63)

    def test_outside_goal_keeps_running_high_level_policy(self):
        env, policy = self.environment([observation(.2), observation(.1)])
        self.assertEqual(self.run_silently(env, policy, 3), '')
        self.assertEqual(policy.call_count, 3)
        for action in self.executed:
            torch.testing.assert_close(action, policy.return_value)

    def test_goal_distance_is_xy_vector_norm_not_individual_axis(self):
        env, policy = self.environment([observation(.016, .016)])  # ~2.26 cm > 2 cm.
        self.run_silently(env, policy, 1)
        policy.assert_called_once()
        env, policy = self.environment([observation(-.01, .01)])
        self.run_silently(env, policy, 1)
        policy.assert_not_called()
        torch.testing.assert_close(self.executed[0], torch.zeros(1, 12))

    def test_xy_inside_goal_still_requires_yaw_inside_goal(self):
        for yaw_degrees in (15., -15., 180.):
            with self.subTest(yaw_degrees=yaw_degrees):
                env, policy = self.environment([observation(.01, yaw=np.deg2rad(yaw_degrees))])
                self.assertEqual(self.run_silently(env, policy, 1), '')
                policy.assert_called_once()

    def test_yaw_is_absolute_wrapped_and_converted_from_radians(self):
        for yaw_degrees in (5., -5., 355., -355.):
            with self.subTest(yaw_degrees=yaw_degrees):
                env, policy = self.environment([observation(.01, yaw=np.deg2rad(yaw_degrees))])
                output = self.run_silently(env, policy, 1)
                policy.assert_not_called()
                self.assertIn('yaw error=5.00 deg < 10 deg', output)

    def test_both_thresholds_must_be_satisfied_in_the_same_observation(self):
        env, policy = self.environment([
            observation(.03, yaw=0.), observation(.01, yaw=np.deg2rad(20.)),
            observation(.01, yaw=np.deg2rad(5.)), observation(.1, yaw=np.deg2rad(30.))])
        output = self.run_silently(env, policy, 5)
        self.assertEqual(policy.call_count, 2)
        self.assertEqual(output.count('Goal reached:'), 1)
        expected_hold = policy.return_value.clone();expected_hold[:, :3] = 0.
        for action in self.executed[2:]:
            torch.testing.assert_close(action, expected_hold)

    def test_reached_goal_latches_zero_base_and_last_arm_target_even_after_distance_increases(self):
        env, policy = self.environment([observation(.2), observation(.01), observation(.3)])
        original_action = policy.return_value.clone()
        output = self.run_silently(env, policy, 4)
        self.assertEqual(policy.call_count, 1)
        self.assertEqual(len(self.executed), 4)  # Continue streaming, not early cleanup.
        self.assertEqual(output.count('Goal reached:'), 1)
        expected_hold = original_action.clone();expected_hold[:, :3] = 0.
        for action in self.executed[1:]:
            torch.testing.assert_close(action, expected_hold)
        torch.testing.assert_close(policy.return_value, original_action)  # No in-place mutation.
        torch.testing.assert_close(env.last_action, expected_hold)

    def test_initially_inside_goal_never_evaluates_policy(self):
        env, policy = self.environment([observation(.01)])
        self.run_silently(env, policy, 3)
        policy.assert_not_called()
        self.assertEqual(len(self.executed), 3)
        for action in self.executed:
            torch.testing.assert_close(action, torch.zeros(1, 12))

    def test_zero_threshold_disables_stopping(self):
        env, policy = self.environment([observation(0.)])
        self.assertEqual(self.run_silently(env, policy, 3, threshold=0.), '')
        self.assertEqual(policy.call_count, 3)

    def test_zero_angular_threshold_disables_stopping(self):
        env, policy = self.environment([observation(0.)])
        self.assertEqual(self.run_silently(env, policy, 3, angular_threshold=0.), '')
        self.assertEqual(policy.call_count, 3)

    def test_threshold_is_strict_and_customizable(self):
        env, policy = self.environment([observation(.125)])
        self.run_silently(env, policy, 1, threshold=.125)
        policy.assert_called_once()  # Equal is not smaller.
        env, policy = self.environment([observation(.125)])
        self.run_silently(env, policy, 1, threshold=.126)
        policy.assert_not_called()

    def test_invalid_distance_aborts_without_policy_or_action(self):
        for distance in (float('nan'), float('inf')):
            env, policy = self.environment([observation(distance)])
            with self.assertRaisesRegex(ValueError, 'distance must be finite'):
                self.run_silently(env, policy, 1)
            policy.assert_not_called();env.step.assert_not_called()

    def test_angular_threshold_is_strict_and_customizable_in_degrees(self):
        obs = observation(.01).to(torch.float64)
        obs[0, 62] = np.deg2rad(10.)
        env, policy = self.environment([obs])
        self.run_silently(env, policy, 1, angular_threshold=10.)
        policy.assert_called_once()  # Equal is not smaller.
        env, policy = self.environment([obs])
        self.run_silently(env, policy, 1, angular_threshold=11.)
        policy.assert_not_called()

    def test_invalid_yaw_aborts_without_policy_or_action(self):
        for yaw in (float('nan'), float('inf'), -float('inf')):
            env, policy = self.environment([observation(.01, yaw=yaw)])
            with self.assertRaisesRegex(ValueError, 'yaw error must be finite'):
                self.run_silently(env, policy, 1)
            policy.assert_not_called();env.step.assert_not_called()

    def test_hold_does_not_suppress_camera_failure_or_existing_cleanup_path(self):
        env, policy = self.environment([observation(.01)])
        env.step.side_effect = CameraPoseUnavailable('Camera data expired')
        with self.assertRaises(CameraPoseUnavailable):
            self.run_silently(env, policy, 3)
        policy.assert_not_called();self.assertEqual(env.step.call_count, 1)

    def test_invalid_threshold_rejected_before_hardware_setup(self):
        for threshold in (-.1, float('nan'), float('inf'), -float('inf')):
            with self.assertRaisesRegex(ValueError, '--goal-stop-distance'):
                runner.main(SimpleNamespace(steps=1, goal_stop_distance=threshold))

    def test_invalid_angular_threshold_rejected_before_hardware_setup(self):
        for threshold in (-1., float('nan'), float('inf'), -float('inf')):
            with self.assertRaisesRegex(ValueError, '--goal-stop-angular-distance'):
                runner.main(SimpleNamespace(steps=1, goal_stop_distance=.02,
                                            goal_stop_angular_distance=threshold))

    def test_cli_default_and_override(self):
        required = ['--high-level-policy', 'unused.pt', '--camera-object-tag-id', '7', '--camera-robot-tag-id', '1']
        args = runner.build_parser().parse_args(required)
        self.assertEqual(args.goal_stop_distance, .05)
        self.assertEqual(args.goal_stop_angular_distance, 10.)
        args = runner.build_parser().parse_args(required+[
            '--goal-stop-distance', '.03', '--goal-stop-angular-distance', '5'])
        self.assertEqual(args.goal_stop_distance, .03)
        self.assertEqual(args.goal_stop_angular_distance, 5.)


if __name__ == '__main__':
    unittest.main()
