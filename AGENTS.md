# Maintained camera system

- Make camera capture, preview, ROS bridge and calibration fixes in `seven-cameras/`.
  Do not recreate the retired FLIR/three-camera packages or standalone L515 demo.
- Keep `flir-5mp` as the spatial reference. The active calibration is
  `seven-cameras/calibration/fleet-seven.json`; install identical bytes on the
  laptop and both nodes with capture stopped when changing calibration.
  The main camera need not see either tag. Accept each tag from any calibrated
  fleet camera from startup, retaining freshness/skew checks and the fixed frame.
- The experiment planner stays in `high_level_policy_spot.py`; the separate
  `grasp_tags_spot.py` copy adds automatic ranking when `--pose-id` is omitted,
  reusing `grasp_poses_ranking.py`. Both use `camera_fleet_pose.py`
  and its atomic `/camera_fleet/status` subscription. Set the default relative
  target with `GOAL_POSE_INITIAL_OBJECT` at the top of the planner. Optional
  overrides are `--goal-pose` in the initial object frame or `--goal-pose-file`
  for an absolute target recorded using `record_object_pose.py`. Define the
  world/goal once after grasping. `--visualize-poses` displays and records the
  rollout; do not reintroduce GUI picker modes.
  Root pose and robot helper modules are still shared dependencies.
- Power helpers live in `seven-cameras/power/`. Keep private credentials outside
  the repository. Preserve experiment runs, logs, snapshots and policy weights.
- See `seven-cameras/README.md` for commands and offline checks. Regenerate the
  explicit deployment manifest with `python3 seven-cameras/update_manifest.py`
  after source changes. Use the existing `real-world-deployment` Conda Python
  for planner/ranking tools; camera-node environments are separate.
- Standalone regression suites added during development were removed at the
  user's request. Prefer existing diagnostics and temporary verification so the
  repository stays focused on the runtime programs.
