#!/usr/bin/env bash
set -euo pipefail

: "${MIDCOURSE_ZENOH_ENDPOINT:?MIDCOURSE_ZENOH_ENDPOINT 未设置}"
: "${MIDCOURSE_RADAR_BIND:=127.0.0.1}"
: "${MIDCOURSE_RADAR_PORT:=7790}"
: "${MIDCOURSE_RADAR_INTERNAL_PORT:=7791}"
: "${MIDCOURSE_PLANE_ID:=uav1}"
: "${MIDCOURSE_STATION_ID:=LAB}"

exec python3 /opt/radar-bridge/bridge.py \
  --gcs-sim /opt/radar-bridge/gcs_sim \
  --runtime-dir /run/midcourse-lab \
  --zenoh-endpoint "${MIDCOURSE_ZENOH_ENDPOINT}" \
  --listen-bind "${MIDCOURSE_RADAR_BIND}" \
  --listen-port "${MIDCOURSE_RADAR_PORT}" \
  --forward-port "${MIDCOURSE_RADAR_INTERNAL_PORT}" \
  --plane-id "${MIDCOURSE_PLANE_ID}" \
  --station-id "${MIDCOURSE_STATION_ID}"
