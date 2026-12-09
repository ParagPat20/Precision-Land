#!/usr/bin/env bash
# One-time setup of the WFB-ng ground station on a native Ubuntu/Debian laptop. Needs internet.
#   sudo bash install_wfb_gs_linux.sh [path/to/gs.key]
# The key defaults to gs.key next to this script. Copy it from the Windows PC's WSL
# (/etc/wfb/gs.key): it must pair with the drone's drone.key.
# Installs: RTL8812EU driver (DKMS, survives kernel updates), wfb_rx/wfb_tx/wfb_tun,
# /opt/wfb/* scripts, /etc/wfb/gs.key and wfb-gs.service (starts at boot).
# Video -> udp 127.0.0.1:5600 and MAVLink -> udp 127.0.0.1:14550: run QGroundControl on this laptop.
# Undo: sudo systemctl disable --now wfb-gs; sudo dkms remove realtek-rtl88x2eu/5.15.0.1~20230815 --all
set -euo pipefail
[[ ${EUID} -eq 0 ]] || { echo "Run with sudo"; exit 1; }

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KEY_SRC="${1:-${HERE}/gs.key}"
DRV_REPO="https://github.com/svpcom/rtl8812eu.git"
DRV_COMMIT="48e6e449e089fa954e4e15079bd864039e2960da"   # same driver as the drone and WSL
DRV_NAME="realtek-rtl88x2eu"; DRV_VER="5.15.0.1~20230815"  # from the driver's dkms.conf
WFB_REPO="https://github.com/svpcom/wfb-ng.git"
WFB_COMMIT="f7ae52ee4417c3796e6a591d5500f6b9ac28cc65"   # must match the drone (protocol)

[[ -r "${KEY_SRC}" ]] || { echo "Key ${KEY_SRC} not found. Copy gs.key next to this script or pass its path."; exit 1; }
for f in wfb_gs.sh wfb_link.conf wfb_stats.py mavlink_relay.py wfb-gs.service; do
  [[ -f "${HERE}/${f}" ]] || { echo "${f} missing next to this script"; exit 1; }
done

echo "== 1/6 packages"
apt-get update
apt-get install -y build-essential dkms git pkg-config bc libpcap-dev libsodium-dev \
  iw python3 "linux-headers-$(uname -r)"

echo "== 2/6 RTL8812EU driver (DKMS)"
if dkms status -m "${DRV_NAME}" -v "${DRV_VER}" 2>/dev/null | grep -q installed; then
  echo "already installed"
else
  rm -rf "/usr/src/${DRV_NAME}-${DRV_VER}"
  git clone "${DRV_REPO}" "/usr/src/${DRV_NAME}-${DRV_VER}"
  git -C "/usr/src/${DRV_NAME}-${DRV_VER}" checkout -q "${DRV_COMMIT}"
  dkms remove -m "${DRV_NAME}" -v "${DRV_VER}" --all 2>/dev/null || true
  dkms add -m "${DRV_NAME}" -v "${DRV_VER}"
  dkms build -m "${DRV_NAME}" -v "${DRV_VER}"
  dkms install -m "${DRV_NAME}" -v "${DRV_VER}"
fi
modinfo 8812eu >/dev/null || { echo "8812eu module not installed"; exit 1; }
if [[ -d /sys/firmware/efi ]] && command -v mokutil >/dev/null && mokutil --sb-state 2>/dev/null | grep -q enabled; then
  echo "NOTE: Secure Boot is on. If the driver will not load, reboot and enroll the DKMS key"
  echo "      (blue MOK screen, 'Enroll MOK', with the password dkms asked for) or turn Secure Boot off."
fi

echo "== 3/6 WFB-ng programs"
SRC=/opt/wfb-src/wfb-ng
if [[ ! -d "${SRC}/.git" ]]; then
  mkdir -p /opt/wfb-src
  git clone "${WFB_REPO}" "${SRC}"
fi
git -C "${SRC}" fetch -q origin || true
git -C "${SRC}" checkout -q "${WFB_COMMIT}"
make -C "${SRC}" -j"$(nproc)" wfb_rx wfb_tx wfb_tun wfb_keygen wfb_tx_cmd
install -m 0755 "${SRC}"/{wfb_rx,wfb_tx,wfb_tun,wfb_keygen,wfb_tx_cmd} /usr/local/bin/

echo "== 4/6 link scripts and key"
mkdir -p /opt/wfb /etc/wfb
for f in wfb_gs.sh wfb_link.conf wfb_stats.py mavlink_relay.py; do
  tr -d '\r' < "${HERE}/${f}" > "/opt/wfb/${f}"   # files may come from Windows with CRLF
done
chmod 0755 /opt/wfb/wfb_gs.sh
rm -f /opt/wfb/8812eu.ko   # native Linux loads the DKMS driver; a .ko here would override it
install -m 0600 "${KEY_SRC}" /etc/wfb/gs.key

echo "== 5/6 keep NetworkManager off the link card"
# shellcheck source=wfb_link.conf
source /opt/wfb/wfb_link.conf
if [[ -d /etc/NetworkManager/conf.d ]]; then
  printf '[keyfile]\nunmanaged-devices=mac:%s\n' "${GS_MAC}" > /etc/NetworkManager/conf.d/99-wfb-unmanaged.conf
  systemctl reload NetworkManager 2>/dev/null || true
fi

echo "== 6/6 service"
tr -d '\r' < "${HERE}/wfb-gs.service" > /etc/systemd/system/wfb-gs.service
systemctl daemon-reload
systemctl enable wfb-gs.service
systemctl restart wfb-gs.service
sleep 8
systemctl --no-pager --lines=15 status wfb-gs.service || true
echo
echo "Done. Live log: journalctl -fu wfb-gs"
echo "Video udp:5600 and MAVLink udp:14550 on this laptop (QGroundControl). Drone: ssh jech@10.5.0.2"
