"""Repeated camera goals, live-world rebasing and persistent-picker behavior."""

from contextlib import redirect_stdout
from dataclasses import replace
import io
import json
from pathlib import Path
from queue import Queue
import tempfile
from types import SimpleNamespace as NS
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np
import torch

import goal_snapshot as goals
from goal_picker import SnapshotGoalPicker
import high_level_policy_spot as runner
import test_goal_snapshot as fixtures
import test_high_level_policy_spot as policy_fixtures

sys.path.insert(0, str(Path(__file__).resolve().parent / "flir-marker"))


class RebaseTests(unittest.TestCase):
    def test_each_goal_uses_current_object_origin_and_preserves_arm_and_relic_history(self):
        snapshot, _ = fixtures.fixture()
        helper = fixtures.WorldAndRunnerTests()
        current = snapshot.camera_T_object.copy()
        env, reader = helper.environment(current)
        env.last_action[0, 3:10] = torch.tensor([.01, .02, -.01, .03, 0., -.02, 0.])
        previous = env.last_action.clone()
        reference = torch.arange(7)
        leg_history = torch.arange(12)
        env.low_level_env.arm_joint_reference = reference
        env.low_level_env.leg_actions_buf = leg_history
        first = goals.SelectedGoal((-.4, 0., 0.), snapshot)
        np.testing.assert_allclose(env.set_camera_goal(first.camera_T_goal), [-.4, 0., 0.], atol=1e-7)
        # Simulate the object translating and rotating before another submission.
        motion = np.eye(4)
        angle = .3
        motion[:2, :2] = [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
        motion[:2, 3] = [-.35, .07]
        current = snapshot.camera_T_object @ motion
        reading = reader.read.return_value
        reader.read.return_value = replace(reading, object=replace(reading.object, T_camera_tag=current))
        second = goals.SelectedGoal((-.8, 0., 0.), snapshot)
        actual = env.set_camera_goal(second.camera_T_goal)
        relative = np.linalg.inv(current) @ second.camera_T_goal
        expected = [relative[0, 3], relative[1, 3], np.arctan2(relative[1, 0], relative[0, 0])]
        np.testing.assert_allclose(actual, expected, atol=1e-7)
        self.assertGreater(abs(actual[1]), .01)  # Rebased y/yaw must not be forced to zero.
        self.assertAlmostEqual(actual[2], -.3, places=6)
        np.testing.assert_array_equal(env.camera_T_world, current)
        np.testing.assert_array_equal(env.camera_T_goal, second.camera_T_goal)
        torch.testing.assert_close(env.last_action, previous)
        self.assertIs(env.low_level_env.arm_joint_reference, reference)
        self.assertIs(env.low_level_env.leg_actions_buf, leg_history)
        env.low_level_env.step.assert_not_called()

    def test_rebased_goal_can_point_positive_x_even_on_original_negative_side(self):
        snapshot, _ = fixtures.fixture()
        current = goals.SelectedGoal((-.8, 0., 0.), snapshot).camera_T_goal
        env, _ = fixtures.WorldAndRunnerTests().environment(current)
        target = goals.SelectedGoal((-.3, 0., 0.), snapshot)
        np.testing.assert_allclose(env.set_camera_goal(target.camera_T_goal), [.5, 0., 0.], atol=1e-7)


class SessionTests(unittest.TestCase):
    def session(self, tmp, outcomes):
        snapshot, _ = fixtures.fixture()
        snapshot.save(tmp)
        selections = [goals.SelectedGoal((-.4 * (i + 1), 0., 0.), snapshot) for i in range(len(outcomes))]
        helper = fixtures.WorldAndRunnerTests()
        args = helper.args()
        env, reader = helper.environment(snapshot.camera_T_object)
        env.low_level_env.control_period_s = 0.
        picker = Mock(is_open=True)
        picker.poll_goal.side_effect = [None, *selections[1:]]
        completed = []

        def status(text, *, busy):
            if not busy:
                completed.append(text)
                if len(completed) == len(outcomes):
                    picker.is_open = False

        picker.set_status.side_effect = status
        submitted = []
        actual_set = env.set_camera_goal

        def retarget(target):
            submitted.append(target.copy())
            return actual_set(target)

        env.set_camera_goal = Mock(side_effect=retarget)
        calls = []

        def execute(_env, _policy, *_args, **kwargs):
            index = len(calls)
            calls.append(kwargs)
            env.last_action = env.last_action.clone()
            env.last_action[0, :3] = torch.tensor([.4, 0., .3])
            env.last_action[0, 3:9] = .02  # The existing gripper-offset clamp is zero.
            reading = reader.read.return_value
            reader.read.return_value = replace(
                reading, object=replace(reading.object, T_camera_tag=selections[index].camera_T_goal))
            return outcomes[index]

        with patch.object(runner, "run_policy", side_effect=execute), \
                patch.object(runner, "GOAL_POSE_WORLD"), redirect_stdout(io.StringIO()):
            runner.run_goal_session(env, Mock(), picker, selections[0], args)
        return env, picker, snapshot, submitted, completed, calls

    def test_two_targets_reuse_snapshot_hold_between_moves_and_archive_each_live_world(self):
        with tempfile.TemporaryDirectory() as tmp:
            env, picker, snapshot, submitted, completed, calls = self.session(tmp, ["goal_reached", "goal_reached"])
            self.assertEqual(len(submitted), 2)
            self.assertEqual(env.set_camera_goal.call_count, 2)
            first = json.loads(snapshot.path.with_name("goal_0001.json").read_text())
            second = json.loads(snapshot.path.with_name("goal_0002.json").read_text())
            np.testing.assert_allclose(first["GOAL_POSE_WORLD"], [-.4, 0., 0.], atol=1e-7)
            np.testing.assert_allclose(second["GOAL_POSE_WORLD"], [-.4, 0., 0.], atol=1e-7)
            np.testing.assert_array_equal(second["camera_T_world"], submitted[0])
            np.testing.assert_array_equal(second["camera_T_target"], submitted[1])
            self.assertEqual(second["result"], "goal_reached")
            self.assertEqual(len(completed), 2)
            self.assertTrue(all(call["stop_on_goal"] for call in calls))
            for call in env.low_level_env.step.call_args_list:
                torch.testing.assert_close(call.args[0][:, :3], torch.zeros(1, 3))
                torch.testing.assert_close(call.args[0][:, 3:9], torch.full((1, 6), .02))
                self.assertEqual(call.args[0][0, 9].item(), 0.)
            # Two end holds and an idle hold, at the configured decimation.
            self.assertEqual(env.low_level_env.step.call_count, 3 * env.low_level_updates_per_action)

    def test_step_budget_is_reported_as_limit_and_explicitly_holds_before_picker_reopens(self):
        with tempfile.TemporaryDirectory() as tmp:
            env, picker, snapshot, _, completed, _ = self.session(tmp, ["step_limit"])
            self.assertIn("step limit", completed[0])
            self.assertNotIn("reached.", completed[0])
            data = json.loads(snapshot.path.with_name("goal_0001.json").read_text())
            self.assertEqual(data["result"], "step_limit")
            torch.testing.assert_close(env.last_action[:, :3], torch.zeros(1, 3))

    def test_main_requests_snapshot_after_grasp_and_resumes_tracking_before_picker(self):
        helper = fixtures.WorldAndRunnerTests()
        snapshot, wire = fixtures.fixture()
        with tempfile.TemporaryDirectory() as tmp:
            env, reader = helper.environment(snapshot.camera_T_object)
            robot = Mock()
            robot.body_T_AprilTag.to_matrix.return_value = np.eye(4)
            robot._arm_stow.return_value = True
            events = []
            robot.close_gripper.side_effect = lambda: events.append("gripper_closed")
            sample = reader.read.return_value
            def read(**kwargs):
                events.append("tracking_poses")
                return sample
            reader.read.side_effect = read
            reader.main_camera_id, reader.camera_frame = "19476401", "camera_optical"
            def request(_timeout):
                self.assertEqual(events[-1], "gripper_closed")
                events.append("snapshot_requested")
                return wire
            reader.request_goal_snapshot = Mock(side_effect=request)
            picker_instance = Mock(is_open=True)
            def create_picker(saved, **kwargs):
                self.assertEqual(events[-1], "tracking_poses")
                events.append("picker_opened")
                picker_instance.wait_for_goal.return_value = goals.SelectedGoal((-.2, 0., 0.), saved)
                return picker_instance
            with patch("camera_tag_pose.CameraTagPoseSubscriber", return_value=reader), \
                    patch("goal_picker.SnapshotGoalPicker", side_effect=create_picker) as picker, \
                    patch.object(runner.torch.jit, "load"), patch("robot.SPOT", return_value=robot), \
                    patch("robot.SpotReLICEnvPLAY") as low_level, patch("robot.HighLevelSpotEnv", return_value=env) as factory, \
                    patch.object(runner, "run_goal_session") as session, patch.object(runner.time, "sleep"):
                with redirect_stdout(io.StringIO()):
                    runner.main(helper.args("--enable-joint-commands", "--goal-snapshot-dir", tmp))
                robot.power_on_stand.assert_called_once()
                robot.close_gripper.assert_called_once()
                reader.request_goal_snapshot.assert_called_once_with(15.)
                self.assertLess(events.index("gripper_closed"), events.index("snapshot_requested"))
                self.assertLess(events.index("snapshot_requested"), events.index("picker_opened"))
                low_level.assert_called_once()
                factory.assert_called_once()
                session.assert_called_once()
                low_level.return_value.close.assert_called_once()
                picker_instance.close.assert_called_once()
                reader.close.assert_called_once()


class PolicySessionTests(unittest.TestCase):
    def helper(self, readings):
        helper = policy_fixtures.GoalStopTests()
        env, policy = helper.environment(readings)
        return helper, env, policy

    def test_early_goal_stop_sends_hold_and_next_move_does_not_inherit_latch(self):
        _, env, policy = self.helper([policy_fixtures.observation(.01)])
        env.last_action[:, 3:10] = .02
        with redirect_stdout(io.StringIO()):
            result = runner.run_policy(env, policy, 20, .02, stop_on_goal=True)
        self.assertEqual(result, "goal_reached")
        policy.assert_not_called()
        self.assertEqual(env.step.call_count, 1)
        torch.testing.assert_close(env.last_action[:, 3:10], torch.full((1, 7), .02))
        env.get_observations.return_value = policy_fixtures.observation(.5)
        env.step.side_effect = lambda action: policy_fixtures.observation(.5)
        self.assertEqual(runner.run_policy(env, policy, 1, .02, stop_on_goal=True), "step_limit")
        policy.assert_called_once()

    def test_final_allowed_action_reaching_goal_counts_as_reached(self):
        _, env, policy = self.helper([policy_fixtures.observation(.5), policy_fixtures.observation(.01)])
        self.assertEqual(runner.run_policy(env, policy, 1, .02, stop_on_goal=True), "goal_reached")
        self.assertEqual(policy.call_count, 1)
        self.assertEqual(env.step.call_count, 2)
        torch.testing.assert_close(env.last_action[:, :3], torch.zeros(1, 3))

    def test_finish_request_is_checked_during_move(self):
        _, env, policy = self.helper([policy_fixtures.observation(.5)])
        result = runner.run_policy(env, policy, 100, .02, stop_on_goal=True, stop_requested=lambda: True)
        self.assertEqual(result, "stopped")
        env.step.assert_not_called()
        policy.assert_not_called()


class PersistentPickerTests(unittest.TestCase):
    def test_independent_cli_limits_default_and_overrides(self):
        helper = fixtures.WorldAndRunnerTests()
        args = helper.args()
        self.assertEqual(args.goal_negative_max_distance, goals.DEFAULT_NEGATIVE_X_DISTANCE_M)
        self.assertEqual(args.goal_max_distance, goals.DEFAULT_POSITIVE_X_DISTANCE_M)
        args = helper.args("--goal-negative-max-distance", ".2", "--goal-positive-max-distance", "1.5")
        self.assertEqual(args.goal_negative_max_distance, .2)
        self.assertEqual(args.goal_max_distance, 1.5)
        self.assertEqual(helper.args("--goal-max-distance", "1.0").goal_negative_max_distance,
                         goals.DEFAULT_NEGATIVE_X_DISTANCE_M)
        for value in ("nan", "inf", "0", "-1"):
            with self.assertRaisesRegex(ValueError, "--goal-negative-max-distance"):
                runner.main(helper.args("--goal-negative-max-distance", value))

    def test_nonblocking_picker_reads_the_same_snapshot_for_successive_camera_targets(self):
        snapshot, _ = fixtures.fixture()
        picker = SnapshotGoalPicker.__new__(SnapshotGoalPicker)
        picker.snapshot = snapshot
        picker._goals = Queue(maxsize=1)
        self.assertIsNone(picker.poll_goal())
        for x in (-.4, -.7):
            picker._goals.put_nowait(x)
            selected = picker.poll_goal()
            self.assertIs(selected.snapshot, snapshot)
            self.assertEqual(selected.pose_snapshot, (x, 0., 0.))
            expected = snapshot.camera_T_object.copy()
            expected[:3, 3] += x * expected[:3, 0]
            np.testing.assert_allclose(selected.camera_T_goal, expected)

    def test_positive_axis_option_is_still_confined_to_tag_x(self):
        snapshot, _ = fixtures.fixture()
        args = fixtures.WorldAndRunnerTests().args()
        self.assertEqual(args.goal_axis_direction, "both")
        geometry = goals.GoalGeometry(snapshot, allow_positive=True)
        self.assertGreater(geometry.motion.positive_distance_m, .1)
        for x in (-.3, .3):
            self.assertEqual(geometry.motion.constrain(x), (x, 0., 0.))
            point = geometry.project([[0., 0., 0.]], x)[0]
            self.assertAlmostEqual(geometry.mouse_x(point), x, places=8)

    def test_gui_stays_open_disables_duplicate_submits_and_accepts_another_after_completion(self):
        from PIL import ImageTk

        snapshot, _ = fixtures.fixture()
        geometry = goals.GoalGeometry(snapshot)
        tk = Mock()
        root = tk.Tk.return_value
        root.winfo_screenwidth.return_value = 1280
        root.winfo_screenheight.return_value = 1000
        canvas = tk.Canvas.return_value
        submitted = []
        status = Mock(side_effect=[{"text": "Goal reached", "busy": False}, None])

        def interact():
            bindings = {call.args[0]: call.args[1] for call in canvas.bind.call_args_list}
            accept = tk.Button.call_args_list[0].kwargs["command"]
            start = geometry.project([[0., 0., 0.]])[0]
            finish = geometry.project([[0., 0., 0.]], -.4)[0]
            bindings["<ButtonPress-1>"](NS(x=start[0], y=start[1]))
            bindings["<B1-Motion>"](NS(x=finish[0], y=finish[1]))
            bindings["<ButtonRelease-1>"](NS())
            accept()
            accept()  # Ignored while the controller is busy.
            self.assertEqual(len(submitted), 1)
            root.destroy.assert_not_called()
            refresh = next(call.args[1] for call in root.after.call_args_list
                           if call.args[1].__name__ == "refresh_status")
            refresh()
            accept()  # Retry/new submission is allowed after completion.
            self.assertEqual(len(submitted), 2)
            root.destroy.assert_not_called()

        root.mainloop.side_effect = interact
        with patch.dict(sys.modules, {"tkinter": tk}), patch.object(ImageTk, "PhotoImage"):
            goals.select_goal(snapshot, on_submit=submitted.append, poll_status=status)
        self.assertTrue(all(abs(s.pose_snapshot[0] - geometry.motion.constrain(-.4)[0]) < 1e-8
                            for s in submitted))


if __name__ == "__main__":
    unittest.main()
