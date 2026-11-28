# Direct 5.8 GHz Long-Range Video & Telemetry Link (BLM8812 / RTL8812EU + WFB-ng)

Complete setup notes for establishing an encrypted, ultra-low-latency point-to-point FPV/video & MAVLink link between a **Raspberry Pi (Drone Air Unit)** and **Laptop/GCS (Ground Control Station)** using **OpenHD / OpenIPC** standards (`svpcom/rtl8812eu` + `wfb-ng`).

---

## 1. Hardware & Antenna Mapping

| Role | Module / USB ID | MAC Address | Antenna | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **GCS** | Realtek RTL8812EU (`0bda:a81a`) | `fc:37:6d:07:d1:ad` | **14 dBi 5.8G Panel** (RP-SMA) | Directional (~30–40° beam); aim toward drone. |
| **Drone (RPi)** | Realtek RTL8812EU (`0bda:a81a`) | `fc:37:6d:07:d1:ac` | **3.5 dBi RHCP Lollipop** (SMA) | Omnidirectional; maintains link during pitch/roll. |

> [!CAUTION]
> **Hardware & Power Rules for BL-M8812EU2:**
> 1. **Never power on without an antenna attached** — reflected RF power will permanently burn the onboard Power Amplifiers (FEMs).
> 2. **Dedicated 5V BEC on Drone:** On Raspberry Pi / drone, do **not** power this module from standard RPi USB ports if running high TX power; it can draw **1.8A–2A** during TX bursts. Power the module's 5V rail via an external **5V 3A–5A BEC** with a low-ESR capacitor ($\ge 470\mu\text{F}$), connecting only `D+`, `D-`, and `GND` to the RPi USB port.
> 3. **Cooling:** Add a small aluminum heatsink and ensure airflow (prop wash or 5V fan) if running $> 20\text{ dBm}$.

### Persistent Interface Naming (Optional)
Create `/etc/systemd/network/10-wlan-gcs.link` (or `10-wlan-drone.link` on RPi):
```ini
[Match]
MACAddress=fc:37:6d:07:d1:ad

[Link]
Name=wlan_gcs
```
*(Or locate dynamically by MAC address in scripts, which works across all Linux distros regardless of interface renaming.)*

---

## 2. Driver Setup (`svpcom/rtl8812eu`)

Use `svpcom/rtl8812eu` (supports modern Linux kernels 6.1–7.x cleanly; `OpenHD/rtl88x2eu` has deprecated timer APIs on newer kernels).

### On Raspberry Pi (RPi OS / Ubuntu ARM64)
```bash
sudo apt update
sudo apt install -y git build-essential bc dkms raspberrypi-kernel-headers
# (On Ubuntu / x86 laptop, use: linux-headers-$(uname -r))

git clone https://github.com/svpcom/rtl8812eu.git
cd rtl8812eu
make -j$(nproc)
sudo make install
sudo depmod -a
```

### Unlock Power & Regulatory Tables (`/etc/modprobe.d/8812eu.conf`)
```bash
echo "options 8812eu rtw_regd_src=1 rtw_tx_pwr_by_rate=0 rtw_tx_pwr_lmt_enable=0" | sudo tee /etc/modprobe.d/8812eu.conf
```
- `rtw_tx_pwr_by_rate=0`: Prevents power drop at higher MCS data rates.
- `rtw_tx_pwr_lmt_enable=0`: Unlocks hardware FEM transmit power limits.
- `rtw_regd_src=1`: Uses driver regulatory domain.

Load module (or reboot):
```bash
sudo modprobe -r 8812eu 2>/dev/null || true
sudo modprobe 8812eu
```

> [!NOTE]
> **x86 Laptop with Secure Boot:** If `modprobe` gives `Key was rejected by service`, sign `/lib/modules/$(uname -r)/kernel/drivers/net/wireless/8812eu.ko` with your enrolled MOK key using `/usr/src/linux-headers-$(uname -r)/scripts/sign-file sha256 MOK.priv MOK.der ...`.

---

## 3. WFB-ng Installation & Security Keys

Install dependencies and build `wfb-ng` on **both** RPi and GCS:
```bash
sudo apt update
sudo apt install -y iw libpcap-dev libsodium-dev libevent-dev python3-pyroute2 gstreamer1.0-tools gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav

git clone --depth 1 https://github.com/svpcom/wfb-ng.git
cd wfb-ng
make -j$(nproc)
sudo cp wfb_tx wfb_rx wfb_keygen wfb_tx_cmd /usr/local/bin/

# Allow running raw socket injection/capture without sudo:
sudo setcap cap_net_raw,cap_net_admin=eip /usr/local/bin/wfb_tx
sudo setcap cap_net_raw,cap_net_admin=eip /usr/local/bin/wfb_rx
```

### Generate Matched Encryption Keys (Run ONCE on one machine)
```bash
mkdir -p ~/wfb_link && cd ~/wfb_link
wfb_keygen
```
This outputs two matched Curve25519 / ChaCha20 keys:
- **`drone.key`** $\rightarrow$ Keep on **Raspberry Pi (Drone)** at `~/wfb_link/drone.key`
- **`gs.key`** $\rightarrow$ Copy via `scp` to **GCS Laptop** at `~/wfb_link/gs.key`

> [!WARNING]
> Both keys **must** come from the exact same `wfb_keygen` run, otherwise decryption fails silently.

---

## 4. OpenIPC / OpenHD Radio Settings

1. **Disable NetworkManager on the WFB adapter** (so it doesn't interfere with monitor mode):
   ```bash
   sudo nmcli dev set <INTERFACE> managed no
   ```
2. **Set Monitor Mode & 5.8 GHz Frequency:**
   ```bash
   sudo ip link set <INTERFACE> down
   sudo iw dev <INTERFACE> set type monitor
   sudo ip link set <INTERFACE> up
   sudo iw dev <INTERFACE> set freq 5805   # Channel 161 (clean 5.8 GHz)
   ```
3. **Recommended Radio Parameters:**
   - **Channel:** `5805 MHz` (Ch 161) or `5765 MHz` (Ch 153). Avoid Ch 36–48 (home Wi-Fi).
   - **Bandwidth:** **`20 MHz`** (`-B 20`). *Note: RTL8812EU TX packet injection is unstable at 40 MHz; 20 MHz is the OpenIPC standard.*
   - **MCS Index:**
     - `-M 1` (QPSK 1/2, ~7 Mbps): Maximum range / obstacle penetration.
     - `-M 3` (16-QAM 1/2, ~14 Mbps): Balanced 720p/1080p HD video.
   - **Diversity & Error Correction:** `-S 1` (STBC), `-L 1` (LDPC), FEC `-k 8 -n 12` (default, recovers up to 33% packet loss).
   - **TX Power:** Safe bench/flight power is `2000`–`2300` mBm (`20–23 dBm`):
     ```bash
     sudo iw dev <INTERFACE> set txpower fixed 2000
     ```

---

## 5. Running the Live Video Link

### On Raspberry Pi (Drone Air Unit)
Find the drone adapter dynamically (`fc:37:6d:07:d1:ac` or `wlan0` if only one USB card on RPi):
```bash
DRONE_IF=$(ls /sys/class/net | xargs -I{} sh -c 'grep -q "fc:37:6d:07:d1:ac" /sys/class/net/{}/address && echo {}')
```

**1. Start WFB Transmitter (`wfb_tx`):**
```bash
wfb_tx -K ~/wfb_link/drone.key -p 0 -u 5600 -M 3 -B 20 -S 1 -L 1 $DRONE_IF
```

**2. Stream Camera to `127.0.0.1:5600`:**
- **Option A: RPi CSI Camera (Pi Camera v2/v3/HQ with `rpicam-vid`):**
  ```bash
  rpicam-vid -t 0 --width 1280 --height 720 --framerate 30 --bitrate 4000000 --intra 15 --inline --codec h264 -o - | \
  gst-launch-1.0 fdsrc ! h264parse ! rtph264pay config-interval=1 pt=96 ! udpsink host=127.0.0.1 port=5600
  ```
- **Option B: USB / V4L2 Camera (`/dev/video0`):**
  ```bash
  gst-launch-1.0 v4l2src device=/dev/video0 ! videoconvert ! \
    video/x-raw,format=I420,width=1280,height=720,framerate=30/1 ! \
    x264enc tune=zerolatency bitrate=4000 speed-preset=ultrafast key-int-max=15 ! \
    rtph264pay config-interval=1 pt=96 ! udpsink host=127.0.0.1 port=5600
  ```

### On Laptop (GCS Ground Unit)
**1. Start WFB Receiver (`wfb_rx`):**
```bash
GCS_IF=$(ls /sys/class/net | xargs -I{} sh -c 'grep -q "fc:37:6d:07:d1:ad" /sys/class/net/{}/address && echo {}')
wfb_rx -K ~/wfb_link/gs.key -p 0 -u 5601 $GCS_IF
```

**2. Display Live Video (Low-Latency GStreamer):**
```bash
gst-launch-1.0 udpsrc port=5601 caps="application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H264, payload=(int)96" ! \
  rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink sync=false
```
*(Alternatively, open **QGroundControl** $\rightarrow$ Application Settings $\rightarrow$ Video $\rightarrow$ Source: `UDP h.264 Video Stream`, Port: `5601`.)*

---

## 6. Optional: Simultaneous Bidirectional MAVLink Telemetry

WFB-ng multiplexes multiple channels over the same RF frequency using `-p <radio_port>`:
- **Video:** `-p 0` (UDP `5600` -> `5601`)
- **Telemetry TX (RPi $\rightarrow$ GCS):** `-p 1` (UDP `14550`)
- **Telemetry RX (GCS $\rightarrow$ RPi):** `-p 2` (UDP `14551`)

*(For full automated bidirectional telemetry + video management on RPi, you can also use the `wfb_ng` Python service daemon via `/etc/wifibroadcast.cfg`.)*

---

## 7. Verified Bench Test Results (2026-11-28)
- **Channel:** `5805 MHz` (Ch 161), `20 MHz`, `MCS 3`, `STBC=1`, `LDPC=1`
- **Source Stream:** `640×480 @ 30 fps` H.264 (`3.12 – 3.41 Mbps`)
- **RF Air Rate (with $k=8, n=12$ FEC):** `5.04 – 5.73 Mbps` (`602 – 657 pkt/s`)
- **Signal:** RSSI `-33` to `-41 dBm`, SNR `36–37 dB` (peak `45 dB`)
- **Latency & Loss:** `6–11 µs` TX injection latency, `0` unrecoverable lost packets, `0` decryption errors
- **Local Test Scripts:** [start_live_test.sh](file:///home/parag/wfb_link/start_live_test.sh) | [stop_live_test.sh](file:///home/parag/wfb_link/stop_live_test.sh)
