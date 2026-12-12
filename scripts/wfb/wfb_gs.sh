#!/usr/bin/env bash
# Ground-station end of the WFB-ng direct link, for a native Linux PC (recommended) or WSL2.
# Run as root (native: wfb-gs.service from install_wfb_gs_linux.sh; WSL: start_gs_windows.ps1).
#  - RTL8812EU in monitor mode on the link channel
#  - receives HUD video (radio port 0) -> RTP on udp:VIDEO_DEST:5600 (QGroundControl / players)
#  - IP tunnel: this PC 10.5.0.1 <-> Pi 10.5.0.2 (ssh jech@10.5.0.2, web tool 10.5.0.2:8765)
#  - MAVLink relay: Pi MAVProxy (10.5.0.2:14550) <-> udp:VIDEO_DEST:14550 for QGroundControl
# VIDEO_DEST defaults to this machine (127.0.0.1); set it to another PC's IP to feed QGC there.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONF="${WFB_CONF:-${HERE}/wfb_link.conf}"
# shellcheck source=wfb_link.conf
source "${CONF}"
export PATH="/usr/local/bin:/usr/sbin:/sbin:${PATH}"

KEY="${WFB_KEY:-/etc/wfb/gs.key}"
# Where Windows players/QGC listen. WSL2 mirrored networking shares Windows' loopback, so
# 127.0.0.1 works; under NAT networking Windows is the default gateway instead. Prefer mirrored:
# the NAT virtual switch drops ~9% of the bursty video UDP (measured 2026-12-09).
if [[ -z "${VIDEO_DEST:-}" ]]; then
  if grep -qi microsoft /proc/version 2>/dev/null \
     && [[ "$(wslinfo --networking-mode 2>/dev/null)" == "nat" ]]; then
    VIDEO_DEST="$(ip route show default | awk '{print $3; exit}')"
    echo "[WFB GS] warning: WSL NAT networking drops video packets; set networkingMode=mirrored in .wslconfig"
  fi
  VIDEO_DEST="${VIDEO_DEST:-127.0.0.1}"
fi
LOG_TAG="[WFB GS]"

# Driver. Native Linux: installed with DKMS (install_wfb_gs_linux.sh), loaded with modprobe.
# WSL rebuilds /lib/modules on every start, so there the module built for that exact kernel lives
# next to this script and is loaded with insmod.
DRIVER="${WFB_DRIVER:-${HERE}/8812eu.ko}"
modprobe usbcore 2>/dev/null   # WSL: only loaded once a USB device is attached
modprobe cfg80211
modprobe tun
# Always start from a freshly loaded driver: after a restart on an already-loaded driver the
# RTL8812EU can come up with TX power unset (-100 dBm) and silently drop every injected packet.
if grep -q '^8812eu ' /proc/modules; then
  timeout 20 rmmod 8812eu || { echo "${LOG_TAG} cannot unload 8812eu (card stuck?): replug it"; exit 1; }
  sleep 1
fi
# Power saving off (as on the drone) and no USB2/3 mode switching. GS_DRIVER_OPTS in
# wfb_link.conf adds or overrides options.
DRIVER_OPTS="rtw_tx_pwr_by_rate=0 rtw_tx_pwr_lmt_enable=0 rtw_power_mgnt=0 rtw_ips_mode=0 rtw_switch_usb_mode=0 ${GS_DRIVER_OPTS:-}"
if [[ -f "${DRIVER}" ]]; then
  # shellcheck disable=SC2086
  insmod "${DRIVER}" ${DRIVER_OPTS} || { echo "${LOG_TAG} cannot load ${DRIVER}"; exit 1; }
else
  # shellcheck disable=SC2086
  modprobe 8812eu ${DRIVER_OPTS} || { echo "${LOG_TAG} 8812eu driver not installed (run install_wfb_gs_linux.sh)"; exit 1; }
fi

find_iface() {
  local mac="$1" dev
  for dev in /sys/class/net/*; do
    [[ "$(cat "${dev}/address" 2>/dev/null)" == "${mac}" ]] && { basename "${dev}"; return 0; }
  done
  return 1
}

for _ in $(seq 1 15); do IFACE="$(find_iface "${GS_MAC}")" && break; sleep 1; done
[[ -n "${IFACE:-}" ]] || { echo "${LOG_TAG} adapter ${GS_MAC} not found (plugged in? WSL: attached with usbipd?)"; exit 1; }
[[ -r "${KEY}" ]] || { echo "${LOG_TAG} key ${KEY} missing"; exit 1; }
echo "${LOG_TAG} using ${IFACE} (${GS_MAC}), ${FREQ_MHZ} MHz, MCS ${MCS}, ${TXPOWER_MBM} mBm"

PIDS=()
cleanup() {
  echo "${LOG_TAG} stopping"
  for pid in "${PIDS[@]}"; do kill "${pid}" 2>/dev/null; done
  wait 2>/dev/null
}
trap cleanup EXIT
trap 'exit 0' INT TERM

# NetworkManager (desktop Ubuntu) must not manage the link card. install_wfb_gs_linux.sh also
# makes this permanent; retry because NetworkManager may still hold it right after the driver loads.
command -v nmcli >/dev/null && nmcli dev set "${IFACE}" managed no 2>/dev/null
for _ in $(seq 1 15); do
  ip link set "${IFACE}" down
  iw dev "${IFACE}" set type monitor 2>/dev/null
  ip link set "${IFACE}" up
  iw dev "${IFACE}" info | grep -q 'type monitor' && break
  sleep 1
done
iw dev "${IFACE}" info | grep -q 'type monitor' || { echo "${LOG_TAG} ${IFACE} would not enter monitor mode"; exit 1; }
iw dev "${IFACE}" set freq "${FREQ_MHZ}" HT20
iw dev "${IFACE}" set txpower fixed "${TXPOWER_MBM}"
if iw dev "${IFACE}" info | grep -q 'txpower -100'; then
  echo "${LOG_TAG} TX power did not apply (reads -100 dBm); the card cannot transmit. Replug it or restart WSL."
  exit 1
fi

# Video. Its receive stats (signal, loss, FEC) go back to the drone once a second through the
# tunnel, where main.py draws them into the HUD (src/link_stats.py, UDP LINK_STATS_PORT).
# Its per-second stats are also copied to RX_LOG for the watchdog's receive check.
RX_LOG=/run/wfb-gs-rx.log
: > "${RX_LOG}"
wfb_rx -K "${KEY}" -i "${LINK_ID}" -p "${VIDEO_RADIO_PORT}" -c "${VIDEO_DEST}" -u "${VIDEO_OUT_PORT}" \
  -l 1000 "${IFACE}" \
  | tee -a "${RX_LOG}" \
  | python3 "${HERE}/wfb_stats.py" --role down --dest "${DRONE_TUN_ADDR%/*}:${LINK_STATS_PORT}" --interval 1 &
PIDS+=($!)

# IP tunnel. wfb_tx output is also copied to TX_LOG: the watchdog counts its "packets dropped" lines.
TX_LOG=/run/wfb-gs-tx.log
: > "${TX_LOG}"
wfb_tx -K "${KEY}" -B "${BANDWIDTH}" -M "${MCS}" -S "${STBC}" -L "${LDPC}" -i "${LINK_ID}" \
  -k "${TUN_FEC_K}" -n "${TUN_FEC_N}" -p "${TUN_DOWN_RADIO_PORT}" -u "${TUN_TX_PORT}" -l 10000 "${IFACE}" \
  > >(tee -a "${TX_LOG}") 2>&1 &
PIDS+=($!)
wfb_rx -K "${KEY}" -i "${LINK_ID}" -p "${TUN_UP_RADIO_PORT}" -c 127.0.0.1 -u "${TUN_RX_PORT}" \
  -l 10000 "${IFACE}" &
PIDS+=($!)
wfb_tun -t wfb-tun -a "${GS_TUN_ADDR}" -c 127.0.0.1 -u "${TUN_TX_PORT}" -l "${TUN_RX_PORT}" &
PIDS+=($!)

# MAVLink relay: drone MAVProxy (over the tunnel) <-> QGroundControl on Windows (UDP 14550).
python3 "${HERE}/mavlink_relay.py" "${DRONE_TUN_ADDR%/*}:14550" "${VIDEO_DEST}:14550" &
PIDS+=($!)

# Drone WebTools over the tunnel: http://localhost:8765 on this PC (WSL mirrored networking).
python3 "${HERE}/tcp_forward.py" 8765 "${DRONE_TUN_ADDR%/*}:8765" &
PIDS+=($!)

echo "${LOG_TAG} link up: video -> ${VIDEO_DEST}:${VIDEO_OUT_PORT}, tunnel ${GS_TUN_ADDR}"

# Watchdog. Over usbipd the card can stall silently: it stays "attached" but nothing is sent or
# received, and wfb_tx reports injected packets as dropped. wfb_tx prints one "packets dropped"
# line per 10 s stats interval (-l 10000), and a healthy card drops nothing, so two such lines in
# a row (no clean interval in between) means stalled, even with the drone switched off. The
# driver's own tx/rx counters stay at 0 in monitor mode, so they cannot be used.
# Exit code 3 asks the caller to reset the card.
STAT="/sys/class/net/${IFACE}/statistics"
hits=0
had_rx=0
last_drop=0
dr_prev=0
while true; do
  for pid in "${PIDS[@]:0:4}"; do
    kill -0 "${pid}" 2>/dev/null || { echo "${LOG_TAG} a link process exited"; exit 1; }
  done
  sleep 2
  [[ -d "${STAT}" ]] || { echo "${LOG_TAG} ${IFACE} disappeared"; exit 3; }
  dr=$(grep -c 'packets dropped' "${TX_LOG}" 2>/dev/null || true)
  now=${SECONDS}
  if (( ${dr:-0} > dr_prev )); then
    # A gap longer than one stats interval means a clean interval came in between: start over.
    if (( now - last_drop > 15 )); then hits=0; fi
    hits=$((hits + 1)); last_drop=${now}
    if (( hits >= 2 )); then
      echo "${LOG_TAG} card stalled (TX dropping in ${hits} stats intervals in a row); exiting for a card reset"
      exit 3
    fi
  fi
  dr_prev=${dr:-0}

  # Receive-only stall: the card keeps "sending" without errors but hears nothing (seen
  # 2026-12-10 over usbipd while the drone was transmitting normally). Once video has been
  # received in this run, 15 s in a row with zero packets means a reset. If the drone was never
  # heard (switched off), never restart for this, so there is no restart loop.
  if (( had_rx == 0 )) && grep 'PKT' "${RX_LOG}" | awk '{split($3, f, ":"); if (f[1] > 0) found = 1} END {exit !found}'; then
    had_rx=1
  fi
  if (( had_rx == 1 )) \
     && (( $(grep -c 'PKT' "${RX_LOG}") >= 15 )) \
     && grep 'PKT' "${RX_LOG}" | tail -n 15 | awk '{split($3, f, ":"); if (f[1] > 0) seen = 1} END {exit seen}'; then
    echo "${LOG_TAG} card stopped receiving (no packets for 15 s after the link was up); exiting for a card reset"
    exit 3
  fi
  # Keep the stats copy small; tee appends, so truncating in place is safe.
  if (( $(stat -c %s "${RX_LOG}" 2>/dev/null || echo 0) > 2000000 )); then : > "${RX_LOG}"; fi
done
