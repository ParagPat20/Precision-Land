#!/usr/bin/env bash
# One-time setup of the WFB-ng drone link on the Raspberry Pi. Run with sudo:
#   sudo bash ~/Precision-land/scripts/wfb/install_wfb_drone.sh
# This turns the RTL8812EU hotspot (JECH_5G_VIDEO) off: reach the Pi over MIBEE
# (10.39.145.237) or over the tunnel (10.5.0.2) afterwards.
# Undo: sudo systemctl disable --now wfb-drone && sudo nmcli con mod JECH_5G_VIDEO autoconnect yes
set -euo pipefail
[[ ${EUID} -eq 0 ]] || { echo "Run with sudo"; exit 1; }

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WFB_SRC="/home/jech/wfb-ng"

# 1. WFB-ng programs (wfb_tun is built but was never installed).
for bin in wfb_tx wfb_rx wfb_tun wfb_keygen; do
  if [[ -x "${WFB_SRC}/${bin}" ]]; then
    install -m 0755 "${WFB_SRC}/${bin}" /usr/local/bin/
  fi
done
command -v wfb_tun >/dev/null || { echo "wfb_tun missing: build ${WFB_SRC} first"; exit 1; }

# 2. Stop the old hotspot from taking the adapter back at boot.
if nmcli -t -f NAME con show | grep -qx JECH_5G_VIDEO; then
  nmcli con mod JECH_5G_VIDEO connection.autoconnect no
  nmcli con down JECH_5G_VIDEO 2>/dev/null || true
fi

# 3. Service.
chmod +x "${HERE}/wfb_drone.sh"
install -m 0644 "${HERE}/wfb-drone.service" /etc/systemd/system/wfb-drone.service
systemctl daemon-reload
systemctl enable --now wfb-drone.service
sleep 4
systemctl --no-pager --lines=15 status wfb-drone.service || true
echo
echo "Done. Ground station tunnel address: 10.5.0.1, Pi: 10.5.0.2"
