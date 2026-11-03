#!/usr/bin/env bash
# Start ONLY the L515 on CS1, using the installed SDK environment.
set -euo pipefail

l515_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
l515_host="${L515_HOST:-cs1@10.0.0.211}"
l515_local_port="${L515_LOCAL_PORT:-8774}"
l515_remote_port="${L515_REMOTE_PORT:-18774}"
for l515_port in "$l515_local_port" "$l515_remote_port"; do
  if [[ ! "$l515_port" =~ ^[0-9]{1,5}$ ]] || (( 10#$l515_port < 1 || 10#$l515_port > 65535 )); then
    printf '%s\n' 'L515_LOCAL_PORT and L515_REMOTE_PORT must be between 1 and 65535.' >&2
    exit 2
  fi
done

# Use a new private directory; never overwrite the installed server or a run.
l515_remote_dir="$(ssh -o ConnectTimeout=5 "$l515_host" 'mktemp -d /tmp/grasp-tags-l515.XXXXXXXX')"
if [[ ! "$l515_remote_dir" =~ ^/tmp/grasp-tags-l515\.[A-Za-z0-9]+$ ]]; then
  printf '%s\n' 'Could not create a unique server directory on CS1.' >&2
  exit 1
fi
scp -q "$l515_root/l515_goal_server.py" "$l515_host:$l515_remote_dir/l515_goal_server.py"
printf '%s\n' \
  "Starting the L515 on $l515_host; keep this terminal open. Ctrl-C stops capture." \
  "RGB/depth browser: http://127.0.0.1:$l515_local_port/" \
  "Run locally: python third_camera.py --upstream http://127.0.0.1:$l515_local_port" \
  "Capture is bounded to one hour. Remote logs: $l515_remote_dir/capture" \
  'An existing camera owner or occupied port causes failure; no ownership is forced.'

# The serial lock, temporary ACL restoration, 80 C limit, stream freshness and
# acquisition bounds are enforced by the server derived from Adam's bundle.
exec ssh -t -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
  -L "127.0.0.1:$l515_local_port:127.0.0.1:$l515_remote_port" "$l515_host" \
  "cd /home/cs1/repos/flir-apriltag/standalone/realsense-fleet && exec .venv/bin/python '$l515_remote_dir/l515_goal_server.py' --serial f1371463 --bind 127.0.0.1 --port $l515_remote_port --seconds 3600 --serve-seconds 3660 --color-format yuyv --color-width 1920 --color-height 1080 --depth-width 1024 --depth-height 768 --fps 30 --out '$l515_remote_dir/capture'"
