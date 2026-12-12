#!/usr/bin/env bash
set -euo pipefail

# Ensure standard binary paths are available under systemd
export PATH="/usr/local/bin:/usr/bin:/bin:${PATH:-}"

# Repo root = parent of this script's directory
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "${SCRIPT_DIR}")"
USER_HOME="${HOME:-/home/jech}"

SESSION_PL="precision_land"
SESSION_VIDEO="video_feed"
SESSION_MAV="mavlink"
SESSION_WEB="fpv_web"

PYTHON_CMD="python3"
MAIN_PY="${PROJECT_DIR}/src/main.py"
MEDIAMTX_CFG="${USER_HOME}/mediamtx.yml"
MAVPROXY_SH="${USER_HOME}/start_mavproxy.sh"
# Only this folder is published on :8080. Never point it at $HOME: that would expose
# ~/.ssh, serviceAccountKey.json and other credentials to anyone on the network.
WEB_DIR="${FPV_WEB_DIR:-${USER_HOME}/fpv_web}"
mkdir -p "${WEB_DIR}"

# Fallback config locations inside project if missing in home
if [[ ! -f "${MEDIAMTX_CFG}" && -f "${PROJECT_DIR}/mediamtx.yml" ]]; then
  MEDIAMTX_CFG="${PROJECT_DIR}/mediamtx.yml"
fi
if [[ ! -f "${MAVPROXY_SH}" && -f "${PROJECT_DIR}/start_mavproxy.sh" ]]; then
  MAVPROXY_SH="${PROJECT_DIR}/start_mavproxy.sh"
fi

# DISPLAY for OpenCV window if desktop is active
export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-${USER_HOME}/.Xauthority}"

# Clean shutdown handler for all managed tmux sessions
cleanup() {
  echo "[PRECISION-LAND SERVICE] Stopping all managed tmux sessions..."
  tmux kill-session -t "${SESSION_PL}" 2>/dev/null || true
  tmux kill-session -t "${SESSION_MAV}" 2>/dev/null || true
  tmux kill-session -t "${SESSION_VIDEO}" 2>/dev/null || true
  tmux kill-session -t "${SESSION_WEB}" 2>/dev/null || true
  exit 0
}
trap cleanup SIGINT SIGTERM SIGHUP

echo "[PRECISION-LAND SERVICE] Starting unified autonomous drone stack..."

# 1. Video Relay (MediaMTX)
start_video() {
  if ! tmux has-session -t "${SESSION_VIDEO}" 2>/dev/null; then
    echo "[SERVICE] Launching MediaMTX video relay..."
    tmux new-session -d -s "${SESSION_VIDEO}" "mediamtx ${MEDIAMTX_CFG}"
    sleep 1
  fi
}

# 2. Telemetry Multiplexer: mavlink-router (C, light on CPU) when installed, else MAVProxy.
# MAVProxy maxed out a CPU core during log downloads and capped them at ~185 KB/s.
ROUTER_CONF="${SCRIPT_DIR}/mavlink-router.conf"
start_mavlink() {
  if ! tmux has-session -t "${SESSION_MAV}" 2>/dev/null; then
    if command -v mavlink-routerd >/dev/null && [[ -f "${ROUTER_CONF}" ]]; then
      echo "[SERVICE] Launching MAVLink router (mavlink-routerd)..."
      tmux new-session -d -s "${SESSION_MAV}" "mavlink-routerd -c ${ROUTER_CONF}"
    else
      echo "[SERVICE] Launching MAVLink telemetry multiplexer (MAVProxy)..."
      tmux new-session -d -s "${SESSION_MAV}" "${MAVPROXY_SH}"
    fi
    sleep 2
  fi
}

# 3. FPV Web Viewer Server (Port 8080)
start_web() {
  if ! tmux has-session -t "${SESSION_WEB}" 2>/dev/null; then
    echo "[SERVICE] Launching FPV Web Viewer server on port 8080..."
    tmux new-session -d -s "${SESSION_WEB}" -c "${WEB_DIR}" "python3 -m http.server 8080"
    sleep 1
  fi
}

# 4. Precision Landing Engine (Vision + ArUco + Camera + HUD + Firebase + Servos)
start_precision_land() {
  if ! tmux has-session -t "${SESSION_PL}" 2>/dev/null; then
    echo "[SERVICE] Launching Precision-Land autonomy engine (Raspberry Pi AI Camera IMX500)..."
    tmux new-session -d -s "${SESSION_PL}" -c "${PROJECT_DIR}"
    # Runs headless with vertical flip enabled. With mavlink-router the program connects out
    # to the router (udpout) so its heartbeats wake the FC link; MAVProxy pushes to udpin.
    # (--connect, not JECH_MAVLINK_CONNECT: config/codebase_params.json overwrites that variable.)
    local connect=""
    if command -v mavlink-routerd >/dev/null && [[ -f "${ROUTER_CONF}" ]]; then
      connect=" --connect udpout:127.0.0.1:14555"
    fi
    tmux send-keys -t "${SESSION_PL}" "${PYTHON_CMD} ${MAIN_PY} --no-video --vflip${connect}" C-m
  fi
}

# Start all subsystems
start_video
start_mavlink
start_web
start_precision_land

echo "[PRECISION-LAND SERVICE] All subsystems launched. Entering supervisor loop..."

# Continuous supervisor watchdog loop
while true; do
  start_video
  start_mavlink
  start_web
  start_precision_land
  sleep 5
done
