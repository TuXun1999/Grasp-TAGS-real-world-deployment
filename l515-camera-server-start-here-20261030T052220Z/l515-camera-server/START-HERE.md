# Start the L515 camera server

1. Confirm the camera/scene is ready and that another process is not using the L515. The server's serial lock refuses a competing reader; do not bypass it.
2. Extract this ZIP on **your own computer** and open a Bash terminal in `l515-camera-server` (Linux, macOS, or WSL). The SDK is already installed on CS1; you do not need to install it locally.
3. Run:

```bash
bash start-l515.sh
```

4. Leave that terminal open. Open **http://127.0.0.1:8774/** on **the same computer**. Wait for status `capturing` and fresh RGB/depth counters. You can inspect:

```bash
curl -fsS http://127.0.0.1:8774/status
```

This script **starts the camera server on CS1**, then forwards its UI to your local browser. Live capture lasts up to **one hour**. It then closes the camera, serves cached images for another minute, and exits. Closing the browser alone does not stop it. Ctrl-C in the terminal stops it. A temperature/freshness/integrity error can end capture earlier; check `/status` and the output directory's `error.txt` / `capture-complete.json`.

## Copy/paste alternative (no ZIP needed)

Run this in a Bash terminal on your computer:

```bash
ssh -t -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
  -L 127.0.0.1:8774:127.0.0.1:18774 cs1@10.0.0.211 \
  'cd /home/cs1/repos/flir-apriltag/standalone/realsense-fleet && exec ./run --serial f1371463 --bind 127.0.0.1 --port 18774 --seconds 3600 --serve-seconds 3660 --color-format yuyv --color-width 1920 --color-height 1080 --depth-width 1024 --depth-height 768 --fps 30 --out "../../data/l515-xun-$(date -u +%Y%m%dT%H%M%SZ)"'
```

## If the connection fails

- **`ssh ... connection timed out`, `No route to host`, or `Connection reset by peer` before a CS1 session starts:** the SSH connection or network path failed. First try `ssh cs1@10.0.0.211 'hostname'`. The wired address is private to the room network; an SSH key alone does not provide a route. CS1 also has verified Wi-Fi address `10.131.107.11` at the time of this handoff. If your computer can route to that address, use `L515_HOST=cs1@10.131.107.11 bash start-l515.sh` (or replace the hostname in the full command). Do not treat a reset message alone as proof of a camera error.
- **`bind ... Address already in use`:** your local port 8774 is occupied. Close only your own earlier forwarding session, or change the local port to 18775 in `-L 127.0.0.1:18775:127.0.0.1:18774` and open `http://127.0.0.1:18775/`.
- **`channel ... connect failed: Connection refused`:** SSH connected, but the forwarded camera server is not listening at CS1 `127.0.0.1:18774`. Read the terminal's first Python/SDK error; check ownership, USB visibility, or temporary-ACL permission failures. Merely opening a forwarding tunnel does not start a server. Use the startup command above.
- **Browser works initially, then becomes unavailable:** the server may have reached its bound, exited on error, or lost SSH. Check terminal output. Once the previous process has ended and camera readiness is confirmed, run the startup command again. It creates a new output directory and does not retry automatically.
- **Browser at `127.0.0.1:8788` reports RPM `10.0.0.20:8790` unavailable:** that is the earlier three-camera *client*, which depends on RPM's fleet capture service. It does not start that service. The standalone L515 at **8774** above works independently of RPM's capture API, but does not run AprilTag tracking.

The source, calibration, APIs, dependency pins, and freshness/temperature limits are documented in `README.md`. No camera was started during this handoff. Listening ports were checked without opening the camera.
