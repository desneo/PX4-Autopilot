#!/usr/bin/env bash
set -euo pipefail

: "${MIDCOURSE_CONTROL_BIND:=127.0.0.1}"
: "${MIDCOURSE_CONTROL_PORT:=8082}"
: "${MIDCOURSE_RADAR_UDP_HOST:=127.0.0.1}"
: "${MIDCOURSE_RADAR_UDP_PORT:=7790}"
: "${MIDCOURSE_RADAR_SCAN_HZ:=2}"

exec python3 /opt/midcourse/simulator_api.py \
  --bind "${MIDCOURSE_CONTROL_BIND}" \
  --port "${MIDCOURSE_CONTROL_PORT}" \
  --px4-dir /opt/PX4-Autopilot \
  --assets-root /opt/px4-gazebo-assets \
  --radar-host "${MIDCOURSE_RADAR_UDP_HOST}" \
  --radar-port "${MIDCOURSE_RADAR_UDP_PORT}" \
  --radar-scan-hz "${MIDCOURSE_RADAR_SCAN_HZ}"
