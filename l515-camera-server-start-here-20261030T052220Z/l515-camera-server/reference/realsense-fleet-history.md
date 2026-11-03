# RealSense fleet adapter on CS1

Canonical source: `/home/adam/repos/flir-apriltag/standalone/realsense-fleet` on
RPM. Deployed runtime: `/home/cs1/repos/flir-apriltag/standalone/realsense-fleet`
on CS1 (`ssh cs1`,10.0.0.211). The L515 is SDKserial `f1371463`, USBserial
`00000000F1371463`, firmware1.5.8.1, USB8086:0b64 at2-1/5000Mb/s.

The private UV project pins Python3.10,pyrealsense2 2.54.2.5684, NumPy1.26.4 and
OpenCVheadless4.11.0.86. Mamba/UV were absent; the existing trusted RPM UV binary
was copied into this project's `.tools/uv`, and uv.lock records dependencies.
No system SDK package, kernel patch, firmware flash or udev rule was installed.
Vendor release2.54.2 retains L515 recognition but no longer validates this
retired model; see [SDK release notes](https://github.com/realsenseai/librealsense/releases/tag/v2.54.2).
The bounded native stream test below passed on the actual Ubuntu22.04/kernel6.8 host.

## What runs

`run` starts viewer.py as usercs1. Default profile is native1920×1080 YUYV color
and1024×768 Z16 depth, each requested30FPS. There is no JPEG input decode.
YUYV is exposed by this SDK as packed uint16 elements; the preview views those
bytes as uint8 with row-stride-aware conversion. Saved color-native.bin retains the
original bytes and snapshot-layout.json records dtype/shape/stride.

Acquisition logs raw per-stream IDs/timestamps/domains/strides/bytes. A separate
latest-frame worker creates reduced-resolution JPEG previews (default10Hz);
browser refresh is10Hz. Warmup2s is excluded from fresh-frame summaries. Repeated color
images in synchronized framesets are counted as duplicates, not new samples.
Factory intrinsics/internal depth-to-color extrinsics are exported. Fleet/world
extrinsics remain null; this does not apply FLIR/Spot calibration to the L515.

Capture is bounded30s by default (max3600s for explicitly requested livestreams), camera-temperature80C,5s missing
frames, and geometry/monotonic-ID/timestamp guards. Exact existing ACLs are
temporarily expanded only for usercs1 on USB/HID/video nodes that match the
L515 vendor/product/serial ancestry, then restored when capture ends, including
error cleanup. This uses existing `sudo -n setfacl`; the SDK/viewer stays nonroot.
Device replug changes USB paths but serial matching resolves them anew. The
existing noninteractive sudo authorization is required for that permission step.
There is no automatic retry, persistent permissions rule or camera-option write.

## Read-only browser/API

- `/`: RGB/depth preview and current capture state/image age.
- `/status`: counts, fresh rates, ID gaps/duplicates, SDK payload, CPU and temperatures.
- `/calibration`: factory RGB/depth intrinsics, depth units and internal extrinsics.
- `/color.jpg`, `/depth.jpg`: latest or cached compressed previews.

Bind10.0.0.211:8774; allowed peers are RPM10.0.0.20,CS1 andlocalhost. Normal
viewer stops acquisition at its capture bound and can keep cached images/stats
until its serve bound (default300s,max3660s). The page clearly reports stopped state and
increasing frame age. `serve_saved.py` serves files without importing the SDK,
opening a USB device or changing permissions; it is separately bounded.

## Start a new capture

Establish physical readiness and fixed scene/optics first, as repository
AGENTS.md requires. Inspect the current serial owner/port before a new run.
The existing `l515-cs1-saved-20261029` unit serves saved images only; it can be
stopped to free8774 before a requested new capture. Use a unique output path:

```bash
cd /home/cs1/repos/flir-apriltag/standalone/realsense-fleet
./run --serial f1371463 --seconds 30 --serve-seconds 300 \
  --color-format yuyv --color-width 1920 --color-height 1080 \
  --depth-width 1024 --depth-height 768 --fps 30 \
  --out "../../data/l515-$(date -u +%Y%m%dT%H%M%SZ)"
```

For agent-driven runs, use a bounded persistent user systemd unit and durable
logs, as in experiments/l515-cs1-20261028/PROTOCOL.md. API clients never start
capture. `probe.py` inventories profiles/options/factory calibration without
starting streams; it requires device permissions, which the setup executor
granted/restored temporarily. Existing full inventory is preserved in
data/l515-cs1-setup-20261029/cs1-probe/inventory.json on RPM.

## Measured state and limits

The corrected30s test measured depth30.01freshHz, color24.87freshHz at the
requested30Hz profiles, 0observed frame-ID gaps after warmup,144color repeats.
Last depth valid fraction24.93%, valid-pixel p5/median/p952.55/3.42/5.32m.
These are scene measurements, not accuracy or maximum-range validation.
Color auto exposure/priority were already enabled; auto exposure priority
permits lower FPS. Its role in the measured25Hz color rate is an inference,
not a controlled causal result; no exposure settings were changed.

SDK buffers measured825.04Mb/s color plus377.64Mb/s depth (~1.203Gb/s), exceeding
CS1's measured~873Mb/s Ethernet transmit rate. This is SDK image payload, not
measured USB wire traffic. Preview JPEGs fit the network; native buffers remain
on CS1. No optical exposure-to-display latency or cross-camera synchronization
was measured. Full results: experiments/l515-cs1-20261028/RESULTS.md.

## One-hour livestream

On29October2026 Adam requested liveRGB/depth. The runtime now accepts explicit
--seconds3600 --serve-seconds3660 --preview-fps10, retaining80C/5s guards and
no auto-retry. The recorded initial30s CPU measurement used5Hz preview; do not
apply it as measured CPU cost for10Hz preview. Live status includes rolling
color_fresh_hz/depth_fresh_hz counts excluding duplicate frameIDs. Startup/run
identity: data/l515-cs1-stream-20261029T050500Z/, unit
l515-cs1-stream-20261029T050500Z. Recheck currentunit and stateddeadline.


## Local or RPM processing

A26case saved-native/realEthernet benchmark is recorded in
`experiments/l515-offload-20261029/RESULTS.md`. CS1→RPM usefulTCP921Mb/s;
full local luma search33.1ms vsgray/JPEGoffload29.4/27.9ms. Local512crop4.0ms
beatscorrespondingoffload5.0ms. PreferlocalROI tracking; rawfullRGB+depth
exceedsGigabit. JPEGisHOSTencodedgrayscale, depthzliblossless. Negative scene
withnoIDs; notvalidatedpose. Full65rowfleetgraph andCSV are under
`data/fleet-complete-with-l515-final-20261029/`. Livestream untouched.


## D415 devices and freshness correction

Two D415s on CS1 use SDK serials217222061083/217222068342, distinct from USB/ASIC serials220323027734/220323027746. See `config/cs1-d415.json` and `experiments/d415-cs1-20261029/README.md`. Native1080pYUYV plus720pZ16 delivered29.765freshHz each, alone and together. Bounded captures are stopped.

The L515 live session was stopped after detecting frozen depth under continuing RGB framesets. Its old rolling rate could retain a stale value. Future `viewer.py` imports `freshness.py`, checks each stream counter/timestamp independently against5s, and resets a no-fresh window to0Hz. Deploy both files together. No L515 restart/retest occurred; do not automatically restart. Completed source snapshots and the failure evidence are preserved.

The D415 processing report includes detector differences: CS1OpenCV4.11 missed smalltag1 that RPMOpenCV4.14 decoded from the same full luminance image. Camera2 center crops are not validated tracking. Paired RPMoffload hit80°C CPU guards; do not describe the whole matrix as passed.


## OpenCV update resolves the local tag1 miss

CS1 now defaults to opencv-contrib-python4.14.0.94/cv2 4.14.0, matching RPM, with compatible NumPy2.2.6 and unchanged Python3.10/SDK2.54.2.5684. Saved-image tag1/tag7 gates pass full/512/256, and both concurrent3thread workloads retain their IDs on every measured iteration. See `experiments/d415-opencv414-20261029/RESULTS.md` for results, preserved old environment, exact rollback and current plots. The earlier missing-ID observations describe the old4.11 deployment; acquisition remains stopped and no new physical SDK validation is claimed.

## Maximum-resolution RealSense fleet live AprilTags

After confirming physical readiness and no existing SDK owner, use CS1's
project interpreter through `run-fleet-tags` (`run-dual-tags` remains a legacy
entry point to the same three-device viewer). This opens both D415s and the
L515; L515 is explicitly RGB only:

```bash
cd /home/cs1/repos/flir-apriltag
standalone/realsense-fleet/run-fleet-tags \
  --out "data/realsense-fleet-live-$(date -u +%Y%m%dT%H%M%SZ)" \
  --seconds 3600 --serve-seconds 3660 --preview-fps 15
```

The output directory must not exist. Agent launches use a bounded user systemd
unit and held SSH login, as registered in `experiments/d415-live-20261029/PROTOCOL.md`;
closing the browser does not stop capture. Read current run/unit identity in
config before stopping a service. Do not run another SDK owner for any of the three serials.

Private browser URL: http://10.0.0.211:8775/ on RPM/CS1. All three use maximum
native YUYV1920×1080 RGB; D415s also use maximum Z161280×720 depth,30requested.
L515 depth is disabled. Detection operates on full native luminance with three
local3thread processes and latest-only slots. JPEGs retain full native pixel
dimensions (CSS scales cards), capped15Hz; the browser labels capture RGB,
depth, detection and JPEG preview rates independently. Tag IDs/corners are
shown, without assuming a tag size or estimating pose/fleet transforms.

Read-only API: `/status`, `/camera/SDK_SERIAL/color.jpg`, `/camera/SDK_SERIAL/depth.jpg`
and `/camera/SDK_SERIAL/calibration` (no L515 depth endpoint/image). Data ages and cached/stopped state remain
explicit. Depth preview clips display to0–5m, black=invalid; raw RGB/depth FOVs
are separate. Exposed calibration is factory internal, not fleet extrinsics.
Native frame metadata and detection IDs/corners/timings are logged, with final
native snapshots on clean stop; no continuous full-frame image archive.

All enabled streams have independent5s fresh-frame guards. CPU/camera80°C, geometry,
post-settling counter/timestamp failures and the1h bound stop the fleet. The first
2s are logged startup settling, excluded from detection/rates; steady-state
checks remain strict. No camera options, emitter, sync, focus or zoom are set.
No automatic restart. Pipelines close only after all readers/detectors quiesce,
and exact prior serial-matched ACLs are restored.
