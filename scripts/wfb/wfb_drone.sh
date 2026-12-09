#!/usr/bin/env bash
# Drone (Raspberry Pi) end of the WFB-ng direct link. Run as root (wfb-drone.service).
#  - puts the RTL8812EU into monitor mode on the configured channel
#  - transmits the HUD video stream (radio port 0)
#  - runs a bidirectional IP tunnel: Pi 10.5.0.2 <-> ground station 10.5.0.1
# On stop the adapter is handed back to NetworkManager, so the old hotspot can return.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONF="${WFB_CONF:-${HERE}/wfb_link.conf}"
# shellcheck source=wfb_link.conf
source "${CONF}"
export PATH="/usr/local/bin:/usr/sbin:/sbin:${PATH}"

KEY="${WFB_KEY:-/home/jech/drone.key}"
LOG_TAG="[WFB DRONE]"

find_iface() {
  local mac="$1" dev
  for dev in /sys/class/net/*; do
    [[ "$(cat "${dev}/address" 2>/dev/null)" == "${mac}" ]] && { basename "${dev}"; return 0; }
  done
  return 1
}

IFACE="$(find_iface "${DRONE_MAC}")" || { echo "${LOG_TAG} adapter ${DRONE_MAC} not found"; exit 1; }
[[ -r "${KEY}" ]] || { echo "${LOG_TAG} key ${KEY} missing"; exit 1; }
echo "${LOG_TAG} using ${IFACE} (${DRONE_MAC}), ${FREQ_MHZ} MHz, MCS ${MCS}, ${TXPOWER_MBM} mBm"

PIDS=()
cleanup() {
  echo "${LOG_TAG} stopping"
  for pid in "${PIDS[@]}"; do kill "${pid}" 2>/dev/null; done
  wait 2>/dev/null
  ip link set "${IFACE}" down 2>/dev/null
  iw dev "${IFACE}" set type managed 2>/dev/null
  ip link set "${IFACE}" up 2>/dev/null
  command -v nmcli >/dev/null && nmcli dev set "${IFACE}" managed yes 2>/dev/null
}
trap cleanup EXIT
trap 'exit 0' INT TERM

# Monitor mode on the link channel. NetworkManager must not touch the adapter.
command -v nmcli >/dev/null && nmcli dev set "${IFACE}" managed no
# Right after boot NetworkManager may still hold the adapter ("Device or resource busy"),
# so retry until it is really in monitor mode instead of starting the radio programs half-set.
for _ in $(seq 1 30); do
  ip link set "${IFACE}" down
  iw dev "${IFACE}" set type monitor 2>/dev/null
  ip link set "${IFACE}" up
  iw dev "${IFACE}" info | grep -q 'type monitor' && break
  sleep 1
done
iw dev "${IFACE}" info | grep -q 'type monitor' || { echo "${LOG_TAG} ${IFACE} would not enter monitor mode"; exit 1; }
iw dev "${IFACE}" set freq "${FREQ_MHZ}" HT20
iw dev "${IFACE}" set txpower fixed "${TXPOWER_MBM}"

COMMON_TX=(-K "${KEY}" -B "${BANDWIDTH}" -M "${MCS}" -S "${STBC}" -L "${LDPC}" -i "${LINK_ID}")

# Video: RTP H.264 on udp:VIDEO_IN_PORT -> radio.
wfb_tx "${COMMON_TX[@]}" -k "${VIDEO_FEC_K}" -n "${VIDEO_FEC_N}" -p "${VIDEO_RADIO_PORT}" \
  -u "${VIDEO_IN_PORT}" -l 10000 "${IFACE}" &
PIDS+=($!)

# IP tunnel.
wfb_tx "${COMMON_TX[@]}" -k "${TUN_FEC_K}" -n "${TUN_FEC_N}" -p "${TUN_UP_RADIO_PORT}" \
  -u "${TUN_TX_PORT}" -l 10000 "${IFACE}" &
PIDS+=($!)
# Uplink receive stats go to main.py's HUD (src/link_stats.py) once a second.
wfb_rx -K "${KEY}" -i "${LINK_ID}" -p "${TUN_DOWN_RADIO_PORT}" -c 127.0.0.1 -u "${TUN_RX_PORT}" \
  -l 1000 "${IFACE}" \
  | python3 "${HERE}/wfb_stats.py" --role up --dest "127.0.0.1:${LINK_STATS_PORT}" --interval 1 &
PIDS+=($!)
wfb_tun -t wfb-tun -a "${DRONE_TUN_ADDR}" -c 127.0.0.1 -u "${TUN_TX_PORT}" -l "${TUN_RX_PORT}" &
PIDS+=($!)

# Video relay: copy the HUD stream (no re-encode) into RTP for the radio. Retries while the
# Precision-Land program is restarting.
(
  while true; do
    ffmpeg -hide_banner -loglevel error -rtsp_transport tcp -i "${VIDEO_SOURCE}" \
      -an -c:v copy -bsf:v dump_extra -f rtp "rtp://127.0.0.1:${VIDEO_IN_PORT}?pkt_size=1400" \
      </dev/null
    echo "${LOG_TAG} video source ended, retrying in 2 s"
    sleep 2
  done
) &
PIDS+=($!)

echo "${LOG_TAG} link up: video radio port ${VIDEO_RADIO_PORT}, tunnel ${DRONE_TUN_ADDR}"
# If any radio process dies, exit so systemd restarts the whole link cleanly.
wait -n "${PIDS[@]:0:4}"
echo "${LOG_TAG} a link process exited; restarting"
exit 1
