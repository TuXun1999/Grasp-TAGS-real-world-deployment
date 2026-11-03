"""Hardware-free command handoff, display backpressure and rendering tests."""

from collections import deque
from contextlib import redirect_stdout
import io
from queue import Empty, Full
import unittest
from unittest.mock import Mock, patch

import torch

import base_command_visualizer as display
import high_level_policy_spot as runner
from camera_tag_pose import CameraPoseUnavailable
from robot import HighLevelSpotEnv


class CommandHandoffTests(unittest.TestCase):
    def environment(self, viewer):
        # Exercise the real step implementation without Spot, cameras or sleeps.
        env = HighLevelSpotEnv.__new__(HighLevelSpotEnv)
        env._require_world = Mock()
        env.get_camera_tag_poses = Mock()
        env.get_observations = Mock(return_value=torch.zeros(1, 63))
        env.low_level_env = Mock(control_period_s=0.)
        env.low_level_updates_per_action = 2
        env.base_command_visualizer = viewer
        env._deadline = 0.
        return env

    def test_display_receives_clipped_command_before_low_level_once_per_high_level_step(self):
        calls = Mock()
        env = self.environment(calls.viewer)
        calls.attach_mock(env.low_level_env.step, "low_level")
        action = torch.tensor([[2., .4, -3., .02, -.03, 0., 0., 0., 0., 0., 0., 0.]])
        original = action.clone()
        env.step(action)
        self.assertEqual([call[0] for call in calls.mock_calls],
                         ["viewer.update", "low_level", "low_level"])
        kwargs = calls.viewer.update.call_args.kwargs
        self.assertEqual(set(kwargs), {"vx", "vtheta"})
        self.assertAlmostEqual(kwargs["vx"], .6)
        self.assertAlmostEqual(kwargs["vtheta"], -.6)
        for call in env.low_level_env.step.call_args_list:
            executed = call.args[0]
            torch.testing.assert_close(executed[:, :3], torch.tensor([[.6, 0., -.6]]))
            torch.testing.assert_close(executed[:, 3:10], original[:, 3:10])
        torch.testing.assert_close(action, original)

    def test_standing_hold_is_displayed_as_zero(self):
        viewer = Mock()
        env = self.environment(viewer)
        env.step(torch.zeros(1, 12))
        viewer.update.assert_called_once_with(vx=0., vtheta=0.)
        self.assertEqual(env.low_level_env.step.call_count, 2)

    def test_expired_camera_prevents_display_and_execution(self):
        viewer = Mock()
        env = self.environment(viewer)
        env.get_camera_tag_poses.side_effect = CameraPoseUnavailable("expired")
        with self.assertRaises(CameraPoseUnavailable):
            env.step(torch.zeros(1, 12))
        viewer.update.assert_not_called()
        env.low_level_env.step.assert_not_called()

    def test_display_failure_disables_visualization_and_preserves_execution(self):
        viewer = Mock()
        viewer.update.side_effect = RuntimeError("display disconnected")
        env = self.environment(viewer)
        with redirect_stdout(io.StringIO()) as output:
            env.step(torch.zeros(1, 12))
            env.step(torch.zeros(1, 12))
        self.assertIn("visualization disabled", output.getvalue())
        viewer.update.assert_called_once()
        self.assertIsNone(env.base_command_visualizer)
        self.assertEqual(env.low_level_env.step.call_count, 4)

    def test_optional_display_preserves_normal_execution(self):
        env = self.environment(None)
        env.step(torch.zeros(1, 12))
        self.assertEqual(env.low_level_env.step.call_count, 2)


class DisplayTests(unittest.TestCase):
    def viewer(self):
        viewer = display.BaseCommandVisualizer.__new__(display.BaseCommandVisualizer)
        viewer._closed = False
        viewer._samples = Mock()
        viewer._stop = Mock()
        viewer._process = Mock()
        viewer._process.is_alive.return_value = True
        return viewer

    def test_full_display_queue_drops_sample_without_waiting(self):
        viewer = self.viewer()
        viewer._samples.put_nowait.side_effect = Full
        with patch.object(display.time, "monotonic", return_value=12.):
            viewer.update(vx=.3, vtheta=-.2)
        viewer._samples.put_nowait.assert_called_once_with((12., .3, -.2))
        viewer._samples.put.assert_not_called()

    def test_closed_window_stops_publication_without_interrupting_control(self):
        viewer = self.viewer()
        viewer._process.is_alive.return_value = False
        viewer.update(vx=0., vtheta=0.)
        self.assertTrue(viewer._closed)
        viewer._samples.put_nowait.assert_not_called()
        viewer._stop.set.assert_called_once()
        viewer.close()  # Idempotent.
        viewer._samples.close.assert_called_once()

    def test_hung_display_process_has_bounded_cleanup(self):
        viewer = self.viewer()
        viewer.close()
        viewer._process.terminate.assert_called_once()
        self.assertEqual(viewer._process.join.call_count, 2)
        for call in viewer._process.join.call_args_list:
            self.assertEqual(call.kwargs, {"timeout": 1.})
        viewer.update(vx=.2, vtheta=.1)
        viewer._samples.put_nowait.assert_not_called()

    def test_step_plot_holds_values_then_jumps_without_interpolation(self):
        points = display._step_points([(8., -.6, .6), (9., .6, -.6)],
                                      1, 10., 0., 0., 100., 140., 10.)
        self.assertEqual(len(points), 6)
        for actual, expected in zip(points, [80., 130., 90., 130., 90., 10.]):
            self.assertAlmostEqual(actual, expected)

    def test_window_rendering_waiting_live_stale_and_history_expiry(self):
        # A fake canvas exercises every rendering state without opening a GUI.
        window = display._CommandWindow.__new__(display._CommandWindow)
        window.canvas = Mock()
        window.canvas.winfo_width.return_value = 960
        window.canvas.winfo_height.return_value = 640
        window.history = deque()
        window._draw(20.)
        self.assertTrue(any("Waiting for" in call.kwargs.get("text", "")
                            for call in window.canvas.create_text.call_args_list))
        window.history.extend([(19., .6, -.6), (20., -.2, .3)])
        window.canvas.reset_mock()
        window._draw(20.1)
        labels = [call.kwargs.get("text", "") for call in window.canvas.create_text.call_args_list]
        self.assertIn("vx   -0.200 m/s", labels)
        self.assertIn("vtheta   +0.300 rad/s", labels)
        self.assertIn("BACKWARD", labels)
        self.assertIn("LEFT / CCW", labels)
        window.canvas.reset_mock()
        window._draw(31.)
        self.assertTrue(any("No new command" in call.kwargs.get("text", "")
                            for call in window.canvas.create_text.call_args_list))
        window.canvas.create_oval.assert_not_called()  # No stale trace at the left edge.

    def test_refresh_limits_history_and_honors_shutdown(self):
        window = display._CommandWindow.__new__(display._CommandWindow)
        window.root, window.samples, window.stop = Mock(), Mock(), Mock()
        window._draw = Mock()
        window.stop.is_set.return_value = False
        window.history = deque([(1., 0., 0.), (2., .1, -.1), (11., .2, .3)])
        window.samples.get_nowait.side_effect = [(20., -.2, -.3), Empty]
        with patch.object(display.time, "monotonic", return_value=20.):
            window._refresh()
        self.assertEqual([row[0] for row in window.history], [2., 11., 20.])
        window.root.after.assert_called_once_with(100, window._refresh)
        window.stop.is_set.return_value = True
        window._refresh()
        window.root.destroy.assert_called_once()


class RunnerDisplayTests(unittest.TestCase):
    def args(self, *extra):
        return runner.build_parser().parse_args([
            "--high-level-policy", "unused.pt", "--camera-object-tag-id", "7",
            "--camera-robot-tag-id", "9", *extra])

    def test_cli_is_opt_in(self):
        self.assertFalse(self.args().visualize_base_command)
        self.assertTrue(self.args("--visualize-base-command").visualize_base_command)

    def test_display_startup_failure_precedes_camera_or_robot_setup(self):
        with patch.object(display, "BaseCommandVisualizer", side_effect=RuntimeError("no display")), \
                patch("camera_tag_pose.CameraTagPoseSubscriber") as camera, patch("robot.SPOT") as robot:
            with self.assertRaisesRegex(RuntimeError, "no display"):
                runner.main(self.args("--visualize-base-command"))
            camera.assert_not_called()
            robot.assert_not_called()

    def test_setup_failure_closes_display(self):
        with patch.object(display, "BaseCommandVisualizer") as viewer, \
                patch("camera_tag_pose.CameraTagPoseSubscriber", side_effect=RuntimeError("camera error")):
            with self.assertRaisesRegex(RuntimeError, "camera error"):
                runner.main(self.args("--visualize-base-command"))
            viewer.return_value.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
