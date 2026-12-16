# Spot deployment with seven cameras

[`seven-cameras/`](seven-cameras/README.md) is the maintained camera system.
Make future camera capture, preview, ROS bridge and calibration fixes there.
The planner entry point remains [`high_level_policy_spot.py`](high_level_policy_spot.py),
with [`camera_fleet_pose.py`](camera_fleet_pose.py) adapting its ROS input.

All seven cameras contribute tag observations. The **5 MP FLIR (19476401)**
is the fixed reference, `flir_camera_optical_frame`. The active calibration is
`fleet-seven-5mp-main-20261107-r2`. Object tag **7 = 200 mm** and robot tag
**1 = 120 mm** use `tag36h11`; measure the black square without the white border.

## Cameras, previews and ROS

The camera nodes are already installed at `~/repos/seven-cameras` on
`adam@10.0.0.210` (CS0) and `cs1@10.0.0.211` (CS1). Run the following from
this repository root. The desktop must reach both nodes over the wired network.

Power the two FLIRs with the installed desktop helpers:

```bash
sudo -v
camera_on
camera_status
```

The Kinects need power and USB on CS0; the D415s and L515 need powered USB on
CS1. The current helper source is [`seven-cameras/power/`](seven-cameras/power/README.md).

In Terminal 1, start all seven cameras and keep the terminal open:

```bash
python3 seven-cameras/launch.py --check
python3 seven-cameras/launch.py --ready --profile original-200-120 --seconds 3600
```

Open **http://127.0.0.1:8788/** for annotated views and pose diagnostics.
`--ready` confirms power, unchanged camera mounting/optics, correct tags and
exclusive camera ownership. In Terminal 2, publish ROS poses:

```bash
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --main-camera flir-5mp --profile original-200-120
```

In Terminal 3, inspect the messages:

```bash
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --cli topic list
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --cli topic echo /camera_fleet/object/pose --once
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --cli topic echo /camera_fleet/robot/pose --once
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --cli topic echo /camera_fleet/status --once
```

Pose headers use `flir_camera_optical_frame`. The planner reads the atomic
`/camera_fleet/status` message containing both selected poses, their original
measurement times and calibration identity. No custom ROS messages are needed.
Ctrl-C stops each process; stop the bridge, then the launcher to close the
camera owners. Logs remain in `seven-cameras/runs/` and on the nodes.

## Run the robot planner

Use the existing `real-world-deployment` Conda environment, ROS 2 Jazzy and
your configured Spot credentials. [`setup.bash`](setup.bash) contains the
local lab environment configuration; keep credentials private. The planner
needs the Spot SDK, Torch, NumPy, SciPy, OpenCV, Pillow, AprilTag and PyYAML.
Camera SDKs live in the separate camera-node environments.

By default, edit the variable at the top of `high_level_policy_spot.py`:

```python
GOAL_POSE_INITIAL_OBJECT = [-0.66, 0.71, -1.19]
```

It is `[x metres, y metres, yaw radians]` in the initial object-tag frame captured
after grasping. Run your usual planner command without either goal argument to
use this list. `--visualize-poses` still enables the viewer and recording.

For an absolute goal instead, with capture and the ROS bridge running, put the
object at its desired final pose and record it from the repository root:

```bash
conda activate real-world-deployment
source setup.bash
python record_object_pose.py --output object_goal.json --object-id chair-articulated
```

The recorder uses any calibrated camera's fresh object detection and does not
connect to Spot or require the robot tag. It saves a full 4×4 object pose in
metres, with its frame, calibration and tag metadata. It refuses to overwrite
an existing file unless you add `--overwrite`.

The absolute world reference is the fixed **5 MP camera optical frame**:
`flir_camera_optical_frame`, X right / Y down / Z forward. It stays fixed when
the object moves. The fleet has no separate room/floor world alignment.
The file explicitly records `world_frame`, `T_world_object` and `T_world_camera`;
the latter is identity for these recordings. A goal supplied in a separately
calibrated world must include its actual `T_world_camera` transform.

Move the object to its starting pose, then run the planner with
`--goal-pose-file object_goal.json`. After grasping, it captures the initial
object frame and computes
`initial_object_T_goal = inverse(camera_T_initial_object) @ camera_T_goal`.
It prints the resulting `[x metres, y metres, yaw radians]` for the policy and
keeps the full absolute goal fixed for observations and final error reporting.
`camera_T_goal = inverse(T_world_camera) @ T_world_object`.
`--goal-pose-file` explicitly overrides the variable. A missing/invalid file
fails before robot preparation.

To override the variable from the command line, provide a relative goal list:

```bash
python high_level_policy_spot.py \
  --hostname 10.0.0.3 --steps 500 --enable-joint-commands \
  --object-id chair-articulated --pose-id handle_left \
  --goal-pose '[-0.66, 0.71, -1.19]' --visualize-poses
```

`--goal-pose` is `[x metres, y metres, yaw radians]` in the **initial object-tag
frame after grasping**. Three separate numbers also work:
`--goal-pose -0.66 0.71 -1.19`. It reads no goal file and composes
`camera_T_goal = camera_T_initial_object @ SE2(goal)` once. Choose either
`--goal-pose` or `--goal-pose-file`; supplying both is an error.

The preparation base pose and arm configuration come from [`pre_grasping.yaml`](pre_grasping.yaml).
Supply its object and pose keys with the required `--object-id` and `--pose-id`
arguments. YAML `robot_position` is in metres in the
object/tag frame; `robot_orientation` is a `[w, x, y, z]` quaternion. These settings
only select preparation poses; the goal comes from the chosen goal input.
Keep both camera processes above running. From the repository root:

```bash
conda activate real-world-deployment
source setup.bash
python high_level_policy_spot.py \
  --hostname 10.0.0.3 --steps 500 --enable-joint-commands \
  --object-id chair-articulated --pose-id handle_left \
  --goal-pose-file object_goal.json
```

The object selects its high-level policy automatically. In `pre_grasping.yaml`,
`objects.chair-articulated.policy_folder: chair-lab-articulated` selects
`weights/chair-lab-articulated/exported/policy.pt`. An object without
`policy_folder` uses `weights/<object-id>/exported/policy.pt`. These paths are
relative to the repository, independent of your terminal's working directory.
`--high-level-policy /path/to/exported/policy.pt` remains an optional override.

`model_*.pt` training checkpoints cannot be passed to the TorchScript loader.
An error mentioning missing `constants.pkl` means a training checkpoint was
used where a TorchScript archive was expected; the checkpoint file itself may
exist. Export the actor with its matching observation normalizer using the
training pipeline's `export_policy_as_jit`. Missing or non-TorchScript files
produce an error before any camera/robot connection; the runner does not choose
another object's policy.

For the baseline checkpoint `weights/chair-lab-articulated-baseline/model_7999.pt`,
the verified CPU export is available at
`weights/chair-lab-articulated-baseline/exported/policy.pt`. Select it with
`--high-level-policy weights/chair-lab-articulated-baseline/exported/policy.pt`.
Its `export-info.json` records the source hash and numerical comparison.

For file input, the planner validates the saved goal's frame, calibration,
profile and tag identity against the live reader before connecting to Spot.
Direct goals must contain three finite numbers. It uses one fixed
goal per run. The object tag is treated as the object frame, and the cameras and tags
must remain fixed on their mounts.

The command stands Spot, calibrates the body tag with its hand camera,
approaches and grasps the object, then runs ReLIC joint control. **Omitting
`--enable-joint-commands` still allows the preparation sequence to move Spot.**
A fresh object/robot pair is required before the robot connection and during
control; missing/stale inputs enter the existing cleanup path.
Each tag may come from a different calibrated camera from the first reading.
Neither tag needs to be visible in the 5 MP main camera: it defines the output
coordinate frame using the saved fleet calibration. Startup prints the actual
source camera serial for each tag. Keep the ROS bridge unpinned to allow all views.

`robot: measurement expired` reports the age of the robot detection, separately
from the ROS heartbeat. The 250 ms limit remains enforced. The dashboard polls
camera nodes at 30 Hz and the selector prefers younger views near expiry;
exceptions include the selected camera and actual measurement age. After
updating, restart the launcher and ROS bridge before the next planner trial.
The 2 Hz FLIR views need overlapping coverage from faster cameras to avoid
tracking gaps between their 500 ms frames.

`Object/robot measurement timestamp skew exceeds the configured limit` means
the two measurements are more than 100 ms apart by default, even if each is
younger than 250 ms. The bridge searches for an alternative compatible pair
before publishing its selections. If none exists, control still rejects the
pair. Exceptions report both cameras, ages and actual skew. The bridge's
`--max-skew-ms 100` matches the planner's `--camera-max-skew 0.1`; match these
settings when using a different limit. Restart the bridge and planner after
updating to load this change.

Both planners require the object to stay below the position threshold
(default **0.1 m**) and yaw threshold (default **10 degrees**) for
**30 consecutive high-level steps** by default. Set `--goal-stop-steps N` to
change the count. Leaving either tolerance resets it.
Both planners then latch standing hold for the remaining steps. Reaching the
goal does not end the rollout early. Their final/best error reporting uses the
position and yaw thresholds; the normal final verdict uses the final pose,
including a goal reached on the last step or drift after an earlier goal hit.

Add `--visualize-poses` with either goal input to display the live object,
calibrated robot body and fixed goal. It projects the poses onto the fixed
initial object-tag XY plane, with equal distance scales and local +X heading
arrows. The view covers a fixed **4 m × 4 m** arena centered on the projected
main-camera position, with a 0.25 m grid. Poses outside it are marked in the
readouts. The calibrated 5 MP → 12 MP direction still points down.
This uses the existing flat-tag assumption; numeric readouts use the
initial object frame. Stale measurements are marked.

The same flag automatically records the diagram at 1000×760 pixels, 10 fps,
under `runs/pose-visualizations/poses-<timestamp>.mp4`. The terminal prints the
full path. Recording starts with the first plotted pose after grasping and is
finalized when the window closes or the program cleans up, including Ctrl-C.
No video is saved if preparation ends before poses are plotted. Rendering and
encoding run in a separate process, and closing the window leaves control
running. The viewer needs a desktop display, Tk, Pillow and OpenCV.

After the final action, the planner prints the final XY position error in metres,
absolute wrapped yaw error in degrees, and SUCCESS/FAILURE using both thresholds.
The verdict on normal completion uses the final pose, including arrival on the
last step or drift after an earlier goal hit. In `high_level_policy_spot.py`,
an interrupted run also prints **Best positional error**, **Best angular
error** and **Best result** from one previously observed pose. It minimizes
`max(position_error / position_tolerance, angular_error / angular_tolerance)`;
the sum of these ratios breaks ties. Both errors always come from the same
observation. A disabled tolerance uses 1 metre or 1 radian for ranking only;
the existing success thresholds still apply. The best result is printed before
the final camera read, so subsequent chair motion cannot replace it. The
**Final** result is printed separately using the latest usable camera pose,
or the last valid rollout observation if that read fails. If no valid pose is
available, errors are unavailable. The exception
still propagates through the existing cleanup path. `grasp_tags_spot.py` also
prints Best and Final results on interruption using exactly the same
`run_policy()` evaluation as `high_level_policy_spot.py`.
At the end of `grasp_tags_spot.py`, after cleanup, `Final exit reason` reports
the step limit or the exception type and message. The final pose result is
reported separately from the reason the program ended.

## Run with automatic grasp selection

`grasp_tags_spot.py` is a separate copy of the planner with optional grasp
ranking. `high_level_policy_spot.py` remains the experiment runner.
In the new file, omitting `--pose-id` scores the object's YAML grasp candidates
for the chosen goal and executes the candidate with the highest estimated return:

```bash
python grasp_tags_spot.py \
  --hostname 10.0.0.3 --object-id chair-articulated \
  --steps 750 --enable-joint-commands --visualize-poses
```

The default goal is `GOAL_POSE_INITIAL_OBJECT` at the top of **the new file**.
The existing `--goal-pose` and `--goal-pose-file` overrides also work. Supply
`--pose-id handle_left` to use an explicit grasp and skip ranking entirely.
The preparation sequence, control, final error reporting and visualization
follow the copied planner.

Automatic selection calls `grasp_poses_ranking.py`'s candidate loader, CPU
`load_return_agent` and `_select_ranked_pose_idx` directly. Its default ranking
checkpoint is `weights/<object's policy_folder or object ID>/model_7999.pt`;
for `chair-articulated`, this is `weights/chair-lab-articulated/model_7999.pt`.
`--ranking-checkpoint PATH` overrides this checkpoint. It must contain the
distilled `return_agent_state_dict`. `--high-level-policy PATH` still selects
the exported control actor independently and does not change ranking weights.
The terminal prints the ranking goal, each candidate's estimated return and
the selected `pose_id` before robot preparation.

For an absolute goal file, ranking first converts the target into the object
frame from the initial fresh camera pair, before the approach/grasp. Control
still initializes its own object frame after grasping and keeps the absolute
target fixed.

## Rank the provided grasp poses

Use the deployment Conda environment to score the goals in `grasp_poses_ranking.py`:

```bash
conda activate real-world-deployment
python grasp_poses_ranking.py --show-scores
```

The script loads the distilled return network from
`weights/<object's policy_folder or object ID>/model_7999.pt` and evaluates the grasp
entries in `pre_grasping.yaml`, in YAML order. It prints each provided goal,
the selected grasp name/index and its estimated return. `--show-scores` includes
all candidate scores. These scores are predicted returns, not success probabilities.
The selected name can be passed to the planner as `--pose-id`.

Ranking runs on CPU with PyTorch and PyYAML. It preserves the goal list and
uses the evaluator's object-in-robot SE2, six arm joints and object-local goal
features. `--object-id`, `--catalog` and `--checkpoint` can select other inputs.
The ranking checkpoint is read directly, so this step needs no actor export.

## Reference and checks

The [camera guide](seven-cameras/README.md) covers first installation,
calibration updates, node environments, diagnostics and offline previews.
[`note.txt`](note.txt) is the normal-use command checklist.
Experiment logs, goal snapshots, policy weights and simulator assets are retained.
Historical FLIR recordings are preserved under `runs/flir-camera-history/`.
Root camera helper modules remain shared dependencies of the planner.

```bash
python -B seven-cameras/selftest.py
python -B seven-cameras/test_ros2_bridge.py
```

These existing diagnostics use generated inputs without opening cameras or
connecting to Spot. Use Python's `ast.parse` for syntax-only inspection. The
deployment file list and SHA256 digests are recorded in
`seven-cameras/manifest.json`; after source changes, regenerate it with
`python3 seven-cameras/update_manifest.py`.

All seven live streams/previews and both real ROS pose topics passed a bounded
35-second test with clean camera restoration. The FLIR pair passed held-out
checks; inherited fleet calibration, exposure timing, sustained operation and
robot motion accuracy remain provisional. Full-resolution FLIR capture is
2 Hz, so faster views are needed for continuous 250 ms pose freshness.
