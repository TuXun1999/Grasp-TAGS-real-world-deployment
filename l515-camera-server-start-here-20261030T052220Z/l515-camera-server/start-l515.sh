#!/usr/bin/env bash
# Run on YOUR computer in a Bash terminal. No local camera SDK is needed.
set -euo pipefail
l515_host="${L515_HOST:-cs1@10.0.0.211}"
printf '%s\n' 'Starting L515 on CS1. Keep this terminal open.' 'Open http://127.0.0.1:8774/ in a browser on THIS computer.' 'Live capture: up to 60 minutes; cached preview: another 60 seconds.' 'Ctrl-C stops this server. Camera ownership/temperature/freshness errors are fatal; no automatic retry.'
exec ssh -t -o ExitOnForwardFailure=yes \
  -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \
  -L 127.0.0.1:8774:127.0.0.1:18774 "$l515_host" \
  'cd /home/cs1/repos/flir-apriltag/standalone/realsense-fleet && exec ./run --serial f1371463 --bind 127.0.0.1 --port 18774 --seconds 3600 --serve-seconds 3660 --color-format yuyv --color-width 1920 --color-height 1080 --depth-width 1024 --depth-height 768 --fps 30 --out "../../data/l515-xun-$(date -u +%Y%m%dT%H%M%SZ)"'
