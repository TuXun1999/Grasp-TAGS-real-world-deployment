> Follow [README.md](README.md) for camera power, installation and updating
> both camera nodes with capture stopped. The active calibration revision is
> `fleet-seven-5mp-main-20261107-r2`, with a 5 MP spatial reference. The planner
> consumes the atomic `/camera_fleet/status` topic, including both selected
> transforms, original stamps, calibration SHA256 and tag-axis identity.

# ROS 2 poses on your computer

The maintained bridge reads the seven-camera dashboard and publishes
standard ROS 2 messages. It contains no camera SDK or robot-control code.
Your computer needs an existing ROS 2 installation with `rclpy`,
`geometry_msgs`, and `std_msgs`; no custom interface build or colcon build is
required. Camera-node dependencies are already isolated on CS0/CS1. RPM is
not required. Do not run this from a camera-node virtual environment.

## Commands

Open terminals in the local `seven-cameras` directory. The commands below
use the installed `repos/seven-cameras` on CS0/CS1. Both nodes already have
the same r2 calibration as this checkout. See README for first installation
or a coordinated calibration replacement with capture stopped.

**Terminal 1 — check, then start the camera nodes and browser UI:**

```bash
python3 launch.py --check

python3 launch.py --ready --profile original-200-120
```

`--ready` confirms that the cameras are powered, mounts/optics unchanged,
the correct prints installed, and the scene ready. Each device must have one
capture owner. FLIR PoE must already be on. You need your own authorized SSH
access to both camera servers.
The package does not grant accounts or turn PoE on. See README for setup if
the camera-node installations are unavailable.

Open **http://127.0.0.1:8788/**.

**Terminal 2 — start the ROS 2 bridge:**

```bash
ROS_DISTRO=jazzy bash run-ros2 --check
ROS_DISTRO=jazzy bash run-ros2 --main-camera flir-5mp --profile original-200-120
```

The wrapper uses an active ROS Python environment, or sources the single
installation under `/opt/ros/`. With multiple installations, choose one:

```bash
ROS_DISTRO=jazzy bash run-ros2 --main-camera flir-5mp
```

Use your installed distribution name. For a custom installation, source its
environment first or set `ROS_SETUP=/absolute/path/to/setup.bash`. If Python
must be selected explicitly, set `ROS_PYTHON=/absolute/path/to/python3`.
The wrapper installs no software. On Windows use an existing ROS 2 command
prompt and `python ros2_bridge.py --main-camera flir-5mp` instead of Bash.

**Terminal 3 — inspect the published poses/status:**

```bash
ROS_DISTRO=jazzy bash run-ros2 --cli topic list
ROS_DISTRO=jazzy bash run-ros2 --cli topic echo /camera_fleet/object/pose --once
ROS_DISTRO=jazzy bash run-ros2 --cli topic echo /camera_fleet/robot/pose --once
ROS_DISTRO=jazzy bash run-ros2 --cli topic echo /camera_fleet/status --once
ROS_DISTRO=jazzy bash run-ros2 --cli topic hz /camera_fleet/object/pose
```

Without `--once`, `topic echo` follows updates. `hz` counts fresh selected
measurements, not a repeated publication timer; it produces no rate if the
tag is missing/ambiguous. `Ctrl-C` stops each command. Stop Terminal 2 to stop
ROS publication; it leaves the camera owners alone. Stop Terminal 1 to stop
both owned camera nodes and the UI. Each run is bounded to one hour.

For the smaller prints, use `--profile print-175-110` in **both** the launcher
and bridge commands. Defaults here are tag 7 = **200 mm**, tag 1 = **120 mm**,
tag 2 = 146 mm, measured across the black square excluding white border.

## Topics and frame conventions

| Topic | ROS type | Meaning |
|---|---|---|
| `/camera_fleet/object/pose` | `geometry_msgs/msg/PoseStamped` | Selected fresh pose of tag 7 |
| `/camera_fleet/robot/pose` | `geometry_msgs/msg/PoseStamped` | Selected fresh pose of tag 1, the robot **marker** |
| `/camera_fleet/cameras/CAMERA/tag_ID/pose` | `geometry_msgs/msg/PoseStamped` | Each camera's valid independent estimate, also in the main frame |
| `/camera_fleet/status` | `std_msgs/msg/String` | JSON validity, source/frame identity, metric size, age, rejection reasons, transform and timing limitations |

Camera names in ROS topic paths replace hyphens with underscores, e.g.
`/camera_fleet/cameras/flir_12mp/tag_7/pose`. By default all pose headers use
`flir_camera_optical_frame`: X right, Y down, Z forward of the **5 MP FLIR**
(serial 19476401), matching your current main camera. Translation is meters;
quaternions are xyzw. The marker origin is its center; the rotation follows
the detector's decoded corner ordering in the bundled geometry adapter:
tag X right, Y up, Z out of the printed face. The planner's measured
`body_T_AprilTag` converts the robot marker pose to the body pose. Camera poses
remain in the fixed optical frame; the planner defines its world from the
observed object tag.

The immutable bundle `calibration/fleet-seven.json` contains all seven
intrinsics and extrinsics. The bridge recomputes:

```text
T_main_tag = inverse(T_reference_main) @ T_reference_camera @ T_camera_tag
```

Reference is now the fixed 5 MP optical frame; its reference transform is
identity, so the default 5 MP output needs no additional frame change. The
general inverse formula also supports other configured main cameras, but keep
`--main-camera flir-5mp` for the current installation and planner defaults.
Moving a camera or changing its optics invalidates its calibration.

## Selection, timing, and consuming these messages

The bridge selects **one** fresh valid view per tag, ranking reported age
plus a small reprojection penalty and retaining the current camera within
a 30 ms score margin to reduce switching. In the last 50 ms before expiry,
it prioritizes younger measurements rather than keeping an older view through
hysteresis or a lower reprojection penalty. The 250 ms rejection limit and
original frame timestamps are unchanged. It does not average unsynchronized
poses or fabricate a covariance. Pose ambiguity, duplicate IDs within a view,
unknown/wrong tag sizes, invalid geometry, wrong calibration/profile, stale
sources, and excessive reprojection error are rejected. A tag flagged as
physically duplicated is withheld even if another view provides a pose.
Distinct physical tags with the same ID that never appear together cannot
be reliably disambiguated; install one physical instance per registered ID.

The two selected measurements must also form a usable pair. If the individual
choices differ by more than `--max-skew-ms` (default **100 ms**), the bridge
searches the eligible fresh views for a compatible object/robot pair. It
prefers the pair with the youngest oldest measurement, then lower combined
age/reprojection scores. Pins and duplicate/ambiguity checks remain enforced;
timestamps are never rewritten to manufacture agreement.

Status fields `pair_valid`, `pair_skew_s` and `max_pair_skew_s` describe this
check. If no compatible pair exists, individual fresh poses remain available
for object-only tools, but `pair_valid=false` and the planner still rejects
the mismatched pair. These are receipt-time estimates, not synchronized
exposures. If you tighten the planner's `--camera-max-skew` in seconds, match
the bridge's `--max-skew-ms` in milliseconds (for example, `0.05` and `50`).

The default uses all seven eligible cameras. Optional deterministic pins:

```bash
bash run-ros2 --object-camera l515 --robot-camera flir-12mp
```

A pin does not silently fall back to another camera. The status reports the
target unavailable when that pinned view is unusable. Without pins, other
healthy cameras can supply each tag independently. `--namespace /my_fleet`
changes all output topic prefixes.

The bridge polls without blocking ROS callbacks. It counts each camera/epoch/
frame only once and freezes the first derived timestamp; polling the same
snapshot never creates a new measurement. Poses stop publishing when no
unambiguous accepted reading is available within **250 ms** of reported host
receipt (tighten with `--max-age-ms`). Missing poses are not replaced by zeros.
The status continues to report `valid=false`. Pose QoS is reliable, volatile,
depth 1, with a 250 ms DDS lifespan; nothing is latched for a new subscriber.

The laptop dashboard polls each camera node at 30 Hz, with one request in
flight per node. Control heartbeats run separately at 1 Hz. Measurement age
includes the full status GET round trip and cached residence, excluding time
spent on the preceding heartbeat request.

`header.stamp` is a **local ROS-time estimate of reported source receipt**,
accounting for reported age, source decode duration when available, HTTP
round-trip duration and local queue residence. Native exposure/device clocks
are retained in `status.targets.ROLE.frame`. This is **not** a validated
exposure timestamp or synchronization between hosts; unknown capture/USB
delay remains unresolved. Use `use_sim_time=false`; a local clock jump over
100 ms stops the bridge so an operator can establish a new epoch.

A consumer must check the status heartbeat and each target's `valid` flag,
match the selected pose stamp to `status.targets.ROLE.stamp_ns`, and enforce
its own timeout even if the publisher disappears. Do not execute robot motion
from these messages without the normal robot-side authorization/interlocks.
The object and robot messages are asynchronous; they must not be treated as
simultaneous measurements for a moving-target relative pose calculation.

The repository planner uses `CameraFleetPoseSubscriber` from
`../camera_fleet_pose.py` to subscribe directly to **one atomic status topic**.
It consumes `targets.object.T_main_tag` and `targets.robot.T_main_tag` from
the same JSON update, checks the calibration/profile/frame/tag convention,
and independently expires both original measurement timestamps. Its default
maximum pair skew is 100 ms and maximum age is 250 ms; demo data is rejected.
An expired measurement exception includes its source camera, measurement age,
age limit and status-message age. A fresh status heartbeat alone does not make
an old tag measurement usable. The configured 2 Hz FLIR cameras need faster
camera views to maintain continuous tracking between their 500 ms frames.
Skew exceptions include the actual skew, configured limit, both source cameras
and both measurement ages. Two individually fresh detections can still be too
far apart in time for the moving object/robot relative-pose calculation.
Both tags remain expressed in the fixed main frame as their source cameras
change. Save a full absolute object pose with `../record_object_pose.py` and
load it with the planner's `--goal-pose-file` option. After grasping, the planner
converts it into `[x metres, y metres, yaw radians]` in the initial object frame.
The saved goal identifies its fixed main-camera reference and calibration.
For the original relative-goal method, use `--goal-pose '[x, y, yaw]'` instead;
its values are in metres/radians in the initial object frame after grasping.
With neither override, the planner uses `GOAL_POSE_INITIAL_OBJECT` at its top.
Both goal inputs support the `--visualize-poses` viewer and automatic recording.
The standard PoseStamped topics remain available for other consumers.

The ROS bridge itself commands no robot. Running the separate planner invokes
Spot's preparation and grasp sequence; omitting `--enable-joint-commands`
still allows that preparation to move the robot. Follow the
[root planner guide](../README.md#run-the-robot-planner) for the existing robot
setup and command sequence.

## Camera-free verification

```bash
python3 test_ros2_bridge.py
bash run-ros2 --demo --seconds 10
```

The demo generates synthetic poses without reading HTTP, camera SDKs, or
devices. It uses `/camera_fleet_demo/...` so it is separate from live topics.
In another terminal, `bash run-ros2 --cli topic echo
/camera_fleet_demo/object/pose --once` shows a synthetic object at (0.2, 0.1,
2.0) meters in the main frame. This is a transport check, not physical data.
`python3 ros2_smoke.py` in an existing ROS environment runs bounded real ROS
publisher/subscriber plus synthetic HTTP/staleness checks. It opens no cameras.

## Physical validation and limits

A bounded **35-second physical test passed all seven streams and annotated
preview routes**, together with both real object/robot ROS pose topics in the
5 MP frame. Both nodes completed cleanly, including camera setting restoration,
RealSense USB ACL cleanup and Kinect shutdown. The session was
`runs/xun-20261108T000603Z-f6a76449` (UTC name; November 7 local time).
This verified capture and ROS transport without commanding Spot.

The repaired FLIR pair passed held-out checks with cross-view agreement p95
18.937 mm / 0.518 degrees; this is not absolute metric accuracy. The whole
fleet remains `accepted=false` with `pair_accepted=true`. Inherited camera
relationships and clock corrections remain provisional. Sustained operation,
exposure synchronization, Spot trials and motion accuracy remain unverified.

FLIR defaults remain full resolution at **2 Hz** over CS1's 1 GbE. Faster
camera views are needed between those frames to meet continuous 250 ms pose
freshness; the ROS bridge does not increase sensor acquisition rates.

ROS API references: [PoseStamped definition](https://github.com/ros2/common_interfaces/blob/jazzy/geometry_msgs/msg/PoseStamped.msg),
[rclpy QoS definitions](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/qos.py).
