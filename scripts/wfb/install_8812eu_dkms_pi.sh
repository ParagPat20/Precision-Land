#!/usr/bin/env bash
# Install the RTL8812EU driver (svpcom/rtl8812eu) on the Raspberry Pi through DKMS, so it is
# rebuilt automatically whenever apt installs a new kernel. Without DKMS a kernel update leaves
# the card with no driver and the WFB link down ("adapter ... not found").
#
#   sudo bash install_8812eu_dkms_pi.sh [driver source dir]     (default /home/jech/rtl8812eu)
#
# Safe to run again: it replaces any earlier DKMS registration of the same driver.
# At the end the driver is reloaded, so the link drops for a few seconds; wfb-drone's watchdog
# restarts it by itself.
set -euo pipefail

[[ ${EUID} -eq 0 ]] || { echo "Run with sudo."; exit 1; }
SRC="${1:-/home/jech/rtl8812eu}"
[[ -f "${SRC}/dkms.conf" ]] || { echo "No dkms.conf in ${SRC}"; exit 1; }

NAME="$(sed -n 's/^PACKAGE_NAME="\(.*\)"/\1/p' "${SRC}/dkms.conf")"
VER="$(sed -n 's/^PACKAGE_VERSION="\(.*\)"/\1/p' "${SRC}/dkms.conf")"
DEST="/usr/src/${NAME}-${VER}"
KVER="$(uname -r)"
echo "== ${NAME} ${VER} for kernel ${KVER}"

# Build tools and headers. linux-headers-rpi-* is the meta package that brings the headers for
# every future kernel, which DKMS needs to rebuild after an update.
apt-get install -y dkms build-essential bc "linux-headers-${KVER}" >/dev/null
case "${KVER}" in
  *-rpi-2712) apt-get install -y linux-headers-rpi-2712 >/dev/null ;;
  *-rpi-v8)   apt-get install -y linux-headers-rpi-v8 >/dev/null ;;
esac

# Drop any earlier registration of this driver (other versions too).
for v in $(dkms status -m "${NAME}" 2>/dev/null | sed -n "s|^${NAME}/\([^,]*\),.*|\1|p" | sort -u); do
  echo "== removing earlier DKMS version ${v}"
  dkms remove -m "${NAME}" -v "${v}" --all || true
done

# Copy the source without git data or old build output, set for the Pi (arm64).
rm -rf "${DEST}"
mkdir -p "${DEST}"
tar -C "${SRC}" --exclude=.git -cf - . | tar -C "${DEST}" -xf -
make -C "${DEST}" clean >/dev/null 2>&1 || true
sed -i -e 's/^CONFIG_PLATFORM_I386_PC = y/CONFIG_PLATFORM_I386_PC = n/' \
       -e 's/^CONFIG_PLATFORM_ARM64_RPI = n/CONFIG_PLATFORM_ARM64_RPI = y/' "${DEST}/Makefile"
grep -E '^CONFIG_PLATFORM_(I386_PC|ARM64_RPI) =' "${DEST}/Makefile"

echo "== dkms add / build / install (a few minutes)"
dkms add -m "${NAME}" -v "${VER}"
dkms build -m "${NAME}" -v "${VER}" -k "${KVER}"
dkms install -m "${NAME}" -v "${VER}" -k "${KVER}" --force

# Hand-installed copies would shadow nothing (DKMS uses updates/, searched first) but they go
# stale after the next kernel update, so move them out of the way.
BACKUP=/root/8812eu-manual-backup
for ko in /lib/modules/*/kernel/drivers/net/wireless/8812eu.ko*; do
  [[ -e "${ko}" ]] || continue
  kdir="$(echo "${ko}" | cut -d/ -f4)"
  mkdir -p "${BACKUP}/${kdir}"
  mv "${ko}" "${BACKUP}/${kdir}/"
  echo "== moved hand-installed ${ko} to ${BACKUP}/${kdir}/"
done
depmod -a

echo "== driver now loads from: $(modinfo -n 8812eu)"
dkms status -m "${NAME}"

echo "== reloading the driver (link drops for a few seconds)"
modprobe -r 8812eu || true
modprobe 8812eu
sleep 3
lsmod | grep -q '^8812eu' && echo "== 8812eu loaded" || { echo "8812eu did not load"; exit 1; }
