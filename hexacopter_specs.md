# Hexacopter Specifications & Technical Reference

![16-Inch Payload Hexacopter CAD Model (16IN_PF_V1)](hexacopter_cover.png)

A structured engineering reference manual detailing the airframe, propulsion, avionics, companion compute, telemetry links, robotic actuation, and firmware configuration for the custom heavy-payload hexacopter platform.

---

## 📋 System Overview & Key Metrics

| Metric | Specification | Engineering Details |
| :--- | :--- | :--- |
| **Platform Type** | Hexacopter (6-Rotor Multirotor) | High-stability symmetrical multirotor layout |
| **Airframe Geometry** | Custom Payload Frame X | 780 mm (lateral) to 950 mm (diagonal motor-to-motor) |
| **Dry Weight (No Battery)** | 5.50 kg | Carbon fiber frame, avionics, companion, and actuators |
| **All-Up Weight (AUW)** | 10.50 kg (Max Takeoff) / 6.50 kg (Base/Test) | Tested across payload and clean configurations |
| **Battery Weight** | 2.80 kg | High-density 6S Solid-State Lithium-Ion pack |
| **Hover Flight Time** | ~27 Minutes (@ 10.5 kg AUW) | Up to ~42 min unloaded / 6.5 kg testing |
| **Payload Capacity** | 5.00 kg Nominal Lift Capacity | Dedicated underslung winch and robotic gripper claw |

---

## 1. Modular Subsystem Architecture & Signal Flow

The platform's electrical and computational architecture is divided into **5 interconnected subsystems** linked by high-reliability industrial buses (CAN, DShot600, UART, MIPI CSI-2, USB 2.0/3.0, and CRSF):

![Hexacopter Modular Subsystem Architecture & Signal Flow](hexacopter_subsystem_architecture.svg)

<details>
<summary><b>📐 Click to Expand Mermaid Architecture Source (Optional)</b></summary>

```mermaid
flowchart TD
    subgraph PDS["⚡ 1. Power Storage & Distribution (PDS)"]
        BAT["6S Solid-State Battery (22.2V, 39Ah)"]
        BMS["6S Smart BMS Board"]
        PMU["Holybro PM08-CAN PMU (200A)"]
        UBEC["5V 7A Dedicated UBEC"]
        XL["XL4005 Buck (7.0V @ 5A)"]
        
        BAT --> BMS
        BAT --> PMU
        BAT --> UBEC
        BAT --> XL
    end

    subgraph AVIONICS["🕹️ 2. Primary Flight Avionics & Navigation"]
        FC["CUAV V6X Autopilot (ArduPilot)"]
        GPS["CUAV NEO V3 GPS + Compass"]
        RP3["RadioMaster RP3 Diversity RC (2.4GHz)"]
        
        GPS -->|"UART + I2C"| FC
        RP3 -->|"CRSF @ 416k"| FC
    end

    subgraph COMPANION["🧠 3. Companion Compute, Vision & RF"]
        RPI["Raspberry Pi 5 (8GB RAM)"]
        AICAM["Raspberry Pi AI Camera (Sony IMX500)"]
        LIDAR["Benewake TF-Luna LiDAR"]
        WIFI["BL-M8812EU2 5GHz Link (800mW)"]
        LTE["CAPUF EC200U 4G LTE Modem"]
        BUZZ["Acoustic Buzzer / Speaker"]
        PBUFF["500mAh UPS Buffer Battery"]

        PBUFF -. "UPS Backup" .-> RPI
        RPI -->|"MIPI CSI-2"| AICAM
        RPI -->|"UART"| LIDAR
        RPI -->|"USB 2.0 (High-Power)"| WIFI
        RPI -->|"USB 3.0"| LTE
        RPI -->|"GPIO 23 (pin 16)"| BUZZ
    end

    subgraph PROPULSION["🚀 4. Propulsion & Speed Control"]
        ESC["6x Hobbywing XRotor 40A OPTO ESCs"]
        MOT["6x T-Motor MN4110 KV400 + 16x5.5 Props"]
        
        ESC --> MOT
    end

    subgraph ROBOTICS["🦾 5. Robotic Actuation & Auxiliary"]
        SDRV["Waveshare Servo Driver Board"]
        ST["ST3215 Servo (30kg·cm Release)"]
        SC["2x SC09 Servos (Claw Jaws A/B)"]
        ESP["ESP32 Neopixel LED Controller"]
        
        SDRV --> ST
        SDRV --> SC
    end

    %% Cross-Subsystem Interconnects
    PMU ==>|"5.2V FC Power + DroneCAN"| FC
    PMU ==>|"22.2V DC Main Bus"| ESC
    UBEC ==>|"5.0V @ 7.0A Logic DC"| RPI
    XL ==>|"7.0V @ 5.0A Servo Rail"| SDRV
    FC <==>|"MAVLink2 over Ethernet (UDP 14551)"| RPI
    FC -->|"PWM / OneShot (M1-M6)"| ESC
    RPI -->|"USB / UART Control"| SDRV
    FC -. "Arming Status Sync" .-> ESP
```
</details>

> 💡 **Interactive Digital Twin & Wiring Diagram:**
> * Open [system_wiring_diagram.html](file:///w:/JECH_UI/system_wiring_diagram.html) for the live 3D schematic and pin-level circuit inspector.
> * Open [wiring_and_connection_guide.md](file:///w:/JECH_UI/wiring_and_connection_guide.md) for pinouts, wire gauges, color codes, and parameter mappings.
> * Open [bench_test_graph.html](file:///w:/JECH_UI/bench_test_graph.html) for thrust curves, current draw, and bench efficiency analytics.

---

## 2. Airframe & Structural Specifications

| Attribute | Specification | Notes |
| :--- | :--- | :--- |
| **Frame Type** | Custom Heavy-Lift Carbon Fiber Hexacopter | Dual center plates with carbon boom clamps |
| **Wheelbase** | 780 mm (Lateral) to 950 mm (Diagonal) | Accommodates 16-inch propellers with generous clearance |
| **Construction Material** | 3K Twill Carbon Fiber & CNC 6061 Aluminum | High torsional rigidity and RF transparency |
| **Landing Gear** | Fixed High-Clearance Struts | 320 mm ground clearance for underslung payload bay |
| **Chassis Dry Weight** | 5.50 kg | Complete mechanical structure, wiring, and avionics |

### 2.1 Aerodynamic Supercar Canopy & GNSS Cutout (AERO_CAR_CANOPY)

To protect the avionics and optimize forward flight aerodynamics, the airframe features a custom automotive/supercar-styled fastback canopy:

* **CF Plate Border Inset:** The base perimeter is strictly contoured to sit **inside the carbon fiber top plate border** ($X \in [-68\text{ mm}, +68\text{ mm}]$, $Y \in [-160\text{ mm}, +160\text{ mm}]$), maintaining a clean 5–10 mm exposed carbon fiber margin along all edges and avoiding interference with arm clamp bolts.
* **Dedicated GNSS/GPS Cutout:** Features a precision $\varnothing 68\text{ mm}$ circular aperture centered at $(X = 0\text{ mm}, Y = +98.7\text{ mm})$ directly framing the CUAV NEO 3 Pro GNSS module (`GPS_TOP:1`). This ensures 100% unobstructed satellite sky visibility and eliminates RF attenuation from the canopy shell.
* **Cabin & Fastback Geometry:** Lofted multi-section profile with low forward aerodynamic nose ($Z = 24\text{ mm}$), shoulder beltline ($Z = 65\text{ mm}$), and cockpit roof apex ($Z = 108\text{ mm}$) providing generous internal headroom over the CUAV V6X autopilot ($Z = 96.4\text{ mm}$) and companion computer before tapering into a sleek fastback tail.
* **Wall Thickness & Finish:** 2.0 mm high-impact lightweight polymer/composite shell finished in Gloss Enamel Black (`Paint - Enamel Glossy (Black)`).

---

## 3. Propulsion System

The propulsion architecture features six brushless outrunner motors and carbon fiber propellers powered by two centralized 4-in-1 speed controllers:

### 3.1 Motors (6 × T-Motor MN4110 KV400)
* **Model:** T-MOTOR MN4110
* **Stator Configuration:** 12N14P
* **KV Rating:** 400 RPM/V
* **Dimensions:** Φ47.4 mm × 36.7 mm
* **Shaft Diameter:** 6 mm (internal) / 4 mm (output shaft)
* **Weight:** 144 g (bare motor) / ~152 g (with motor leads)
* **Max Continuous Current:** 32 A (180 s)
* **Max Continuous Power:** 750 W per motor
* **Nominal Operating Voltage:** 6S LiPo / Li-ion (22.2 V – 25.2 V)
* **Hover Operating Point (6.5 kg AUW):** ~7.5 A – 8.0 A per motor (~3,650 RPM)
* **Hover Operating Point (10.5 kg AUW):** ~14.5 A – 15.5 A per motor (~4,800 RPM)
* **Thermal Design:** 220°C high-temperature copper windings, N45SH neodymium magnets, and centrifugal internal cooling fins

### 3.2 Electronic Speed Controllers (6 × Hobbywing XRotor 40A OPTO)
* **Model:** Hobbywing XRotor 40A Multi-Rotor ESC (6 Standalone Units, 1 per motor arm)
* **Continuous / Burst Current:** 40 A continuous / 60 A burst (10s)
* **Input Voltage:** 2S–6S LiPo (7.4 V – 25.2 V)
* **Core Microcontroller & Firmware:** Dedicated multirotor-optimized core program with fast throttle response and ultra-low latency
* **Signal Transmission:** Twisted-pair signal leads for high noise immunity against electromagnetic interference
* **Control Protocol:** PWM (up to 621Hz throttle signal frequency compatible with ArduPilot)
* **Mounting Standard:** Mounted along carbon fiber arms directly beneath motors in propwash airflow
* **BEC Output:** None (Opto-isolated design; prevents RF interference and ground loops)
* **Channel Allocations:**
  * **CUAV V6X M1–M6 Outputs:** Channels 1 to 6 directly driving ESC 1 through ESC 6 (Motors 1 to 6)

### 3.3 Propellers (6 × 16×5.5" Carbon Fiber)
* **Dimensions:** 16 inches diameter × 5.5 inches pitch
* **Construction:** Ultralight solid carbon fiber composite
* **Mounting Pattern:** Dual-hole direct mount (M3 on 12 mm circle)
* **Configuration:** 3 × Clockwise (CW) + 3 × Counter-Clockwise (CCW) matched pairs

---

## 4. Power Storage, Management & Regulation

### 4.1 Primary Battery Pack
* **Chemistry:** Advanced Solid-State Lithium-Ion (Silicon-Anode High-Energy Density)
* **Pack Configuration:** 6S1P (6 cells in series)
* **Nominal / Maximum Voltage:** 22.2 V Nominal / 25.2 V Full Charge (3.7 V / 4.2 V per cell)
* **Pack Capacity:** 39,000 mAh (39 Ah)
* **Total Energy Capacity:** ~865.8 Wh (Watt-hours)
* **Discharge Rating:** 7C continuous (~273 A continuous output)
* **Weight:** 2.80 kg
* **Dimensions:** 210 mm × 88 mm × 67 mm
* **Specific Energy Density:** ~309 Wh/kg
* **Main Power Termination:** Genuine Amass XT90-S (Anti-Spark) with 8AWG high-strand silicone cable

### 4.2 Battery Management System (BMS)
* **Model:** 6S Smart BMS Protection Board
* **Overcharge Cutoff:** 4.25 V ± 0.05 V per cell
* **Overdischarge Cutoff:** 2.80 V – 3.00 V per cell
* **Thermal Cutoff Protection:** Integrated NTC temperature sensor shutdown
* **Balancing:** Passive multi-cell resistive balancing during CV charge phase
* **Charge Method:** CC/CV (Constant Current / Constant Voltage) via dedicated high-current leads (25.2 V max)

### 4.3 Power Distribution Unit & Voltage Regulators
* **Primary Power Monitor (Holybro PM08-CAN):**
  * **Core Processor:** STM32F405RG (168 MHz)
  * **Input Range:** 2S–14S DC (7.0 V to 60.9 V)
  * **Current Rating:** 200 A continuous / 400 A burst (1s) / 1000 A peak (<1s); hall sensor calibrated up to 376 A
  * **Telemetry Interface:** DroneCAN / UAVCAN bus directly to CUAV V6X CAN1 port
  * **Autopilot Supply:** Regulated 5.2 V / 3.0 A low-noise DC rail
  * **Enclosure:** CNC Aluminum heatsink casing with dual XT90-S connectors
* **Companion Compute UBEC (5V / 7A):**
  * **Role:** High-current step-down powering Raspberry Pi 5, AI Camera, 4G Modem, and 800mW Wi-Fi
  * **Output Rating:** Regulated 5.0 V DC @ 7.0 A continuous
* **Robotic Actuator Buck Converter (XL4005):**
  * **Role:** Dedicated step-down powering Waveshare Servo Driver, ST3215, and SC09 servos
  * **Output Rating:** Tuned to 7.0 V DC @ 5.0 A peak

---

## 5. Primary Flight Avionics & Navigation

### 5.1 Flight Controller (CUAV V6X)
* **Autopilot Architecture:** Open-hardware Pixhawk standard running ArduPilot Copter
* **Main Processor:** STM32H753IIK6 (ARM® Cortex®-M7 @ 480 MHz, 2MB Flash, 1MB RAM, Double-Precision FPU)
* **Fail-Safe Coprocessor:** STM32F103 (ARM® Cortex®-M3 @ 72 MHz)
* **Triple Redundant, Shock-Isolated, Heated IMU Suite:**
  * **IMU 1:** Bosch BMI088 (Ultra vibration-resistant 6-axis accelerometer/gyro)
  * **IMU 2:** InvenSense ICM-20649 (High-G 6-axis accelerometer/gyro)
  * **IMU 3:** InvenSense ICM-42688-P (Ultra low-noise 6-axis IMU)
* **Barometers:** Dual redundant InvenSense ICP-20100 high-accuracy digital barometers
* **Internal Compass:** PNI RM3100 automotive-grade geomagnetometer
* **Physical Enclosure:** CNC Machined aluminum alloy casing (45 × 45 × 17 mm)

### 5.2 Autopilot Serial Port Allocation Table

Read from the CUAV V6X parameters over USB on 2026-12-09 (ArduCopter, 1241 parameters; backup in `Gathered_Logs/fc_params_after_tempcal_20261209_all.parm`).

| Port | Hardware UART (V6X connector) | Protocol (`SERIALx_PROTOCOL`) | Assigned Device / Function | Baud (`SERIALx_BAUD`) & Notes |
| :--- | :--- | :--- | :--- | :--- |
| **SERIAL0** | USB | `2` (MAVLink2) | Ground Station USB Interface | Bench connection (Windows COM5) |
| **SERIAL1** | UART7 (TELEM1) | `2` (MAVLink2) | Not assigned to a known device | 115200; RTS/CTS auto (`BRD_SER1_RTSCTS = 2`) |
| **SERIAL2** | UART5 (TELEM2) | `2` (MAVLink2) | Not assigned to a known device | 115200; RTS/CTS auto (`BRD_SER2_RTSCTS = 2`) |
| **SERIAL3** | USART1 (GPS1) | `5` (GPS) | **CUAV NEO V3 GNSS** (+ IST8310 compass on I2C) | 230400 (`GPS1_TYPE = 1` auto, `GPS_AUTO_CONFIG = 1`) |
| **SERIAL4** | UART8 (GPS2) | `16` (ESC Telemetry) | Nothing expected: the XRotor 40A OPTO ESCs have no telemetry wire | 115200. Set to `-1` unless a telemetry device is added |
| **SERIAL5** | USART2 (TELEM3) | `23` (RC Input) | **RadioMaster RP3 Diversity Rx** (`RC_PROTOCOLS = 512`, CRSF only) | 57600 set; the CRSF driver switches to 416666 itself |
| **SERIAL6** | UART4 (UART4 & I2C) | `9` (Rangefinder) | **Benewake TF-Luna LiDAR** | 115200 (`RNGFND1_TYPE = 27`, see 5.4) |
| **SERIAL7** | USART3 (Debug) | `-1` (None) | Unused | — |
| **SERIAL8** | USB virtual (2nd USB port) | `2` (MAVLink2) | Second USB MAVLink channel | Not SLCAN; set `CAN_SLCAN_CPORT` for CAN tooling |
| **Ethernet** | ETH (`NET_ENABLE = 1`) | `NET_P1`: UDP server, MAVLink2 | **Raspberry Pi 5 Companion** (MAVProxy) | FC `192.168.144.14/24`, gateway `192.168.144.1`, UDP port `14551` |
| **CAN1 / CAN2** | FDCAN1 / FDCAN2 | DroneCAN (`CAN_Dx_PROTOCOL = 1`) | **Holybro PM08-CAN** power monitor (`BATT_MONITOR = 8`) | 1 Mbit/s, FC node ID 10 |

**Compasses:** internal **RM3100** (device ID 1122305, detected) and external **IST8310** in the NEO V3 (device ID 658953, `COMPASS_PRIO1_ID`; calibrated, but not detected on the bench because the GPS was unplugged).

> ⚠️ **Live check on 2026-12-09:** the FC was off the drone (temperature calibration), so GPS, RC receiver, rangefinder, external compass and PM08 sent no data. Re-check every port once it is reinstalled.

### 5.3 Satellite Navigation & Compass (CUAV NEO V3)
* **GNSS Engine:** u-blox M9N (Concurrent tracking of GPS, GLONASS, Galileo, BeiDou)
* **Navigation Update Rate:** Up to 25 Hz
* **External Compass:** Integrated Honeywell/iSentek IST8310 3-axis magnetometer
* **RF Front-End:** Triple SAW filter + Low Noise Amplifier (SAW+LNA+SAW) architecture
* **Auxiliary Features:** Built-in RGB flight status LED, safety switch, and piezo arming chime
* **Mounting:** Elevated mast on the rear top carbon deck to eliminate electromagnetic interference

### 5.4 Precision Rangefinder / LiDAR (Benewake TF-Luna)
* **Optical Principle:** 850 nm Infrared Time-of-Flight (ToF) Solid-State LiDAR
* **Operational Range:** 0.20 m – 8.00 m (@ 90% target reflectivity)
* **Distance Accuracy:** ±6 cm (0.2 m – 3.0 m), ±2% (3.0 m – 8.0 m)
* **Distance Resolution:** 1 cm | **Field of View (FoV):** 2° conical
* **Frame Rate:** 100 Hz (configurable from 1 Hz to 250 Hz)
* **Mounting & Orientation:** Downward-facing on the forward underslung chin (`RNGFND1_ORIENT = 25`)
* **ArduPilot Parameters (as set on the FC, 2026-12-09):**
  ```text
  SERIAL6_PROTOCOL = 9       # Lidar / Rangefinder protocol (UART4 port)
  SERIAL6_BAUD     = 115     # 115200 baud rate
  RNGFND1_TYPE     = 27      # Benewake TF03 driver; the TF-Luna's own driver is 20 (Benewake-Serial)
  RNGFND1_MIN      = 0.01    # metres (the TF-Luna is only reliable from 0.20 m)
  RNGFND1_MAX      = 7       # metres
  RNGFND1_ORIENT   = 25      # Downward orientation for precision landing & AGL hold
  ```
  Both drivers read the same Benewake serial frame, but `RNGFND1_TYPE = 20` and `RNGFND1_MIN = 0.2` match the TF-Luna.

---

## 6. Companion Compute & Edge AI Vision

### 6.1 Companion Computer (Raspberry Pi 5 - 8GB)
* **Processor:** Broadcom BCM2712 (Quad-core 64-bit ARM® Cortex®-A76 @ 2.4 GHz)
* **RAM:** 8 GB LPDDR4X-4267 SDRAM
* **System Storage:** High-speed NVMe PCIe M.2 SSD + MicroSD failover
* **Operating System:** Ubuntu Server 24.04 LTS / Raspberry Pi OS 64-bit (Linux Kernel 6.x) with ROS 2
* **Inter-System MAVLink Bridge:** Ethernet to the CUAV V6X (FC `192.168.144.14`, UDP 14551, MAVLink2). MAVProxy on the Pi fans it out to the autonomy stack (UDP 14555), the LAN and the WFB-ng tunnel (UDP 14550).
* **UPS Buffer Power:** 500 mAh Li-Po buffer circuit preventing storage corruption during sudden battery disconnections

### 6.2 Intelligent Vision Sensor (Raspberry Pi AI Camera - Sony IMX500)
* **Sensor Model:** Sony IMX500 Intelligent Vision Sensor (1/2.3" optical format)
* **Still Resolution:** 12.3 Megapixels (4056 × 3040 active pixel array)
* **Pixel Architecture:** 1.55 µm × 1.55 µm back-illuminated stacked CMOS
* **Neural Network Accelerator:** Integrated on-chip hardware tensor processing engine (executes deep learning inference directly on sensor silicon, offloading 100% host CPU load)
* **Lens & Optics:**
  * **Focal Length:** 4.74 mm | **Aperture:** F1.79
  * **Field of View (FOV):** 78.3° Diagonal / 66.0° Horizontal / 52.3° Vertical
  * **Focus Mechanism:** Integrated adjustable focus (hyperfocal sharp from 0.4 m to infinity; immune to motor vibration hunting)
  * **Optical Filter:** Built-in IR-cut filter
* **Video & Inference Capture Modes:**
  * `4056 × 3040` @ 10 FPS (Full sensor resolution capture)
  * `2028 × 1520` @ 40 FPS (2×2 Binned high-definition mode)
  * `1920 × 1080` @ 60 FPS (FHD 1080p live downlink)
  * `1280 × 720` @ 60 FPS (720p HD low-latency feed)
  * `640 × 480` @ 60 FPS (Low-latency ArUco pose tracking & landing pad guidance)
* **Interface:** MIPI CSI-2 (2-lane high speed) via 15-to-22 pin FPC connected to Raspberry Pi 5 `CAM0`/`CAM1`
* **Software Driver:** Native in-tree Linux kernel driver (`imx500` / `imx500-pi5`), `rpicam-apps` with neural post-processing
* **Primary Mission Roles:** Real-time 60 FPS ArUco marker pose estimation for precision landing docks, autonomous target classification, and live FPV video streaming

---

## 7. Wireless Communication & RF Telemetry

To ensure total RF isolation and prevent cross-channel interference, the platform utilizes three distinct, frequency-separated links:

### 7.1 Multi-Tier Radio Architecture

| Link Name | Operating Band | Protocol | Transmit Power | Primary Function | Operational Range |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **RadioMaster RP3** | **2.4 GHz** (ISM) | ExpressLRS (CRSF) | 100 mW Telemetry | Manual Pilot Control & Instant Kill Switch | 10+ km |
| **BL-M8812EU2** | **5.8 GHz** (UNII-3 / Ch 165, 5825 MHz) | WFB-ng (monitor mode) | 14 dBm set (20 dBm once on a BEC; 29 dBm max) | Low-Latency HD Video & Local ROS 2 Data | 3–8+ km |
| **CAPUF EC200U** | **Cellular LTE** | 4G Cat 1 (ZeroTier VPN) | 23 dBm (~200 mW) | Unlimited BVLOS Telemetry & Cloud Tracker | Global Cellular |

### 7.2 Manual Pilot Control Link (RadioMaster RP3)
* **Receiver:** RadioMaster RP3 ExpressLRS 2.4 GHz True-Diversity Receiver
* **Microcontroller & RF Core:** ESP8285 MCU + Semtech SX1280IMLTRT transceiver
* **RF Front-End:** Dual Skyworks SE2431L Power Amplifiers / Low-Noise Amplifiers with integrated TCXO
* **Antenna Setup:** Dual 65 mm dipole T-antennas mounted orthogonally on opposite arms
* **Connection to Autopilot:** Wired to CUAV V6X TELEM3 (`SERIAL5`) running RC input (`SERIAL5_PROTOCOL = 23`, `RC_PROTOCOLS = 512` CRSF)
* **Ground Transmitter:** RadioMaster Pocket running EdgeTX with hall-sensor gimbals

### 7.3 High-Power 5GHz Digital Video & Telemetry (BL-M8812EU2)
* **Module Chipset:** Realtek RTL8812EU-CG (High-performance 802.11a/n/ac 2T2R Dual-Stream WLAN)
* **Frequency Range:** 5.150 GHz – 5.850 GHz (WFB-ng on Channel 165 / 5825 MHz, 20 MHz wide, since 2026-12-09: channels 149–161 are used by a nearby 80 MHz router; completely avoids the 2.4 GHz RC band)
* **RF Output Power:** Up to **29 dBm (~800 mW)** continuous RF output
* **Receiver Sensitivity:** -93 dBm @ 10 MHz BPSK; -71 dBm @ 80 MHz MCS9
* **Bandwidth Options:** 10 MHz (Long-range +3dB budget mode), 20 MHz (Standard), 40 MHz, 80 MHz
* **Interface to Pi 5:** USB 2.0 High-Speed (480 Mbps) header
* **Antenna Configuration:** 2T2R Dual IPEX to SMA bulkheads driving 5.8 GHz circularly polarized cloverleaf antennas
* **Thermal Management:** Aluminum finned heatsink with dedicated forced propwash airflow
* **Software Stack:** Linux kernel module (`8812eu`), supporting **WFB-ng (WiFiBroadcast)** and low-latency RTSP streaming (30–60 ms glass-to-glass latency)

### 7.4 4G LTE Cellular Modem & BVLOS Cloud Tracker (CAPUF EC200U)
* **Core Modem:** Quectel EC200U-CN LTE Cat 1 module with integrated GNSS engine
* **Cellular Band Support:**
  * **LTE-FDD:** Bands B1 / B3 / B5 / B8
  * **LTE-TDD:** Bands B34 / B38 / B39 / B40 / B41
  * **GSM/EDGE:** 900 / 1800 MHz fallback
* **Throughput:** Up to 10 Mbps Downlink / 5 Mbps Uplink
* **Integrated Secondary GNSS:** Dual GPS / BeiDou / GLONASS / Galileo engine for redundant cloud asset tracking
* **Host Interconnect:** USB Type-C high-speed CDC-ECM/RNDIS interface to Raspberry Pi 5
* **System Role:** Encrypted ZeroTier / Tailscale VPN tunnel routing MAVLink telemetry between `mavlink-router` and remote Ground Control Stations worldwide

---

## 8. Robotic Actuation & Payload Mechanism

### 8.1 Servo Driver Board (Waveshare Serial Bus)
* **Interface:** Connected to Raspberry Pi 5 via USB / UART
* **Power Supply:** Regulated 7.0 V DC from the dedicated XL4005 step-down converter
* **Communication Protocol:** ST / SC bi-directional serial bus protocol with magnetic angle and load telemetry

### 8.2 Actuator Units
1. **Primary Winch / Payload Latch (1 × ST3215 Servo):**
   * **Torque Rating:** 30 kg·cm @ 7.0 V
   * **Feedback:** Magnetic encoder telemetry (continuous position, operational load, internal temperature)
   * **Mechanism:** High-force emergency cargo release and motorized tether winch mechanism
2. **Robotic Gripper Claws (2 × SC09 Servos):**
   * **Torque Rating:** 2.3 kg·cm @ 7.0 V
   * **Operating Range:** 300° position control or 360° continuous rotation
   * **Mechanism:** Dual articulated mechanical gripper jaws (Jaw A and Jaw B) for precision object capture

---

## 9. Auxiliary Hardware & Status Indicators

### 9.1 Lighting Controller Subsystem (ESP32)
* **Processor:** ESP32 Dual-Core 32-bit Xtensa® LX6 @ 240 MHz
* **Role:** Dedicated deterministic hardware driver for WS2812B / Neopixel RGB lighting
* **Lighting Channels:**
  * **Motor Arm Rings:** 2 × 8-pixel high-intensity rings (16 LEDs total) for pilot orientation
  * **Navigation & Status Eyes:** 21 LEDs across forward nose guidance eyes, lateral markers, and electronics bay
* **RF Status:** **Wi-Fi and Bluetooth hardware radios permanently disabled** to eliminate 2.4 GHz interference with the primary RadioMaster RP3 control link

### 9.2 Acoustic Sound System & Lost Drone Beacon
* **Hardware:** Piezo acoustic buzzer and active speaker module wired to Raspberry Pi 5 GPIO
* **Buzzer Pin:** **GPIO 23 (BCM) = physical header pin 16**, ground on pin 14 or 20. The pin drives a MOSFET gate that switches the active piezo on and off; the buzzer is not powered from the pin. Set as `ALARM_PIN = board.D23` in `src/led_controller.py` (test script: `scripts/07_test_buzzer.py`)
* **Functions:** Spoken arming/disarming voice announcements, battery failsafe chimes, obstacle proximity beeps, and high-decibel lost-drone beacon

---

## 10. Autopilot Firmware & Flight Modes

* **Flight Stack:** ArduPilot Copter
* **Firmware Version:** ArduCopter v4.6.3
* **Ground Control Software:** Mission Planner / QGroundControl
* **Configured Flight Modes:**
  1. **Stabilize:** Full manual flight control with self-leveling attitude stabilization
  2. **AltHold:** Barometer and LiDAR assisted altitude hold with manual horizontal translation
  3. **Loiter:** Full GPS position hold with automatic wind drift compensation
  4. **RTL (Return To Launch):** Autonomous climb, transit to home coordinates, and vertical descent
  5. **Land:** Auto-descent with LiDAR-assisted ground proximity deceleration and automatic disarming
  6. **AUTO:** Fully autonomous waypoint navigation, survey grid scanning, and payload delivery
  7. **BRAKE:** Instant emergency velocity arrest and stationary hover

---

## 11. Master Hardware & Avionics Directory

| # | Subsystem | Module / Component | Model / Specs | Key Role / Interfaces | Physical Dimensions (L×W×H mm) | Mounting Location |
| :---: | :--- | :--- | :--- | :--- | :--- | :--- |
| **1** | **Flight Avionics** | **CUAV V6X Autopilot** | STM32H753 (480 MHz), Triple IMU, Dual Baro | Primary Flight Controller (ArduPilot Copter) | 45 × 45 × 17 mm | Center Top Carbon Deck |
| **2** | **Flight Avionics** | **CUAV NEO V3 GPS** | u-blox M9N Multi-GNSS + IST8310 Compass | Centimeter GNSS Position & Heading (UART/I2C) | 56 × 56 × 16 mm | Rear Top Carbon Deck |
| **3** | **Sensors** | **Benewake TF-Luna LiDAR** | 850 nm ToF Rangefinder (0.2 m – 8.0 m) | Terrain Following & Precision Auto-Landing (UART) | 35 × 35 × 24 mm | Forward Underslung Nose |
| **4** | **RC Link** | **RadioMaster RP3 Receiver** | ExpressLRS 2.4 GHz True-Diversity | Low-Latency Manual Control (CRSF @ 416 kbaud) | 22 × 13 × 6 mm | Internal Bay (Right Flank) |
| **5** | **Lighting Control** | **ESP32 Subsystem** | Dual-Core 240 MHz MCU (Wi-Fi/BLE Disabled) | Dedicated WS2812B / Neopixel RGB LED Lighting Driver | 48 × 26 × 10 mm | Internal Bay (Left Flank) |
| **6** | **Acoustics** | **RPi Speaker / Buzzer** | Piezo Acoustic Beacon & Audio Header | Arming Alerts, Warning Chimes & Lost Drone Finder | 22 × 22 × 14 mm | Top Deck Flank |
| **7** | **Power System** | **6S Solid-State Battery** | 22.2 V (25.2 V Max), 39 Ah (~865.8 Wh), 7C | Primary High-Density Propulsion Power Source | 210 × 88 × 67 mm | Underslung Belly Tray |
| **8** | **Power System** | **Holybro PM08-CAN PMU** | STM32F405, 2S–14S In, 200 A Cont. / 1000 A Peak | 5.2 V / 3 A FC Supply + DroneCAN Telemetry | 50 × 38 × 14 mm | Internal Center Chassis Bay |
| **9** | **Power System** | **6S Smart BMS Board** | 6-Cell Passive Balancing & Thermal Cutoff | Individual Cell Health, Overcharge/Discharge Protection | 120 × 55 × 12 mm | Battery Belly Enclosure |
| **10** | **Power System** | **5V 7A Dedicated UBEC** | High-Efficiency Synchronous Step-Down | Dedicated 5.0 V @ 7.0 A Power for RPi 5, Vision & RF | 48 × 26 × 12 mm | Internal Chassis Bay |
| **11** | **Power System** | **XL4005 Buck Converter** | DC-DC Step-Down (Tuned to 7.0 V @ 5 A Peak) | Dedicated 7.0 V Regulated Rail for Robotic Servos | 43 × 21 × 14 mm | Internal Chassis Bay |
| **12** | **Companion** | **Raspberry Pi 5 (8GB)** | Broadcom BCM2712 Quad-Core 2.4 GHz (8 GB RAM) | Companion Computer (ROS2, MAVLink-Router, Edge AI) | 85 × 56 × 17 mm | Rear Top Carbon Deck |
| **13** | **Vision** | **Raspberry Pi AI Camera** | Sony IMX500, 12.3MP + On-Sensor NPU (RP2040 DSP) | Edge AI Object Detection & Precision Landing (CSI-2) | 25 × 24 × 12 mm | Forward Nose Bay |
| **14** | **Connectivity** | **CAPUF EC200U 4G LTE** | Quectel EC200U-CN Cat 1 Modem + GNSS | Beyond Visual Line of Sight (BVLOS) Telemetry (USB) | 40 × 30 × 10 mm | Top Deck Flank |
| **15** | **Connectivity** | **BL-M8812EU2 5GHz Wi-Fi** | Realtek RTL8812EU (800mW / 29dBm, 2T2R 802.11ac) | Long-Range Digital Video & Local ROS2 Link (USB 2.0) | 32 × 32 × 10 mm | Internal Chassis Bay (Right Flank) |
| **16** | **Propulsion** | **6 × Hobbywing XRotor 40A ESC** | 2S–6S 40A OPTO Multi-Rotor ESCs (High Noise Immunity) | Individual Motor Speed Control for Motors 1–6 (PWM) | 68 × 25 × 8.7 mm (ea.) | Motor Arms 1 to 6 (Propwash) |
| **18** | **Propulsion** | **6 × T-Motor MN4110 KV400** | 12N14P Brushless Motors + 16×5.5 Carbon Props | 6-Rotor Heavy-Lift Propulsion System | Φ47.4 × 36.7 mm (ea.) | Arm Tips 1 to 6 |
| **19** | **Actuation** | **Waveshare Servo Driver** | Multi-Channel Serial Bus Servo Interface Board | ST/SC Protocol Command & Power Router (UART/USB) | 45 × 35 × 12 mm | Underslung Actuator Base |
| **20** | **Actuation** | **ST3215 Servo (30 kg·cm)** | High-Torque Programmable Serial Bus Servo | Heavy Payload Drop & Winch Articulation | 40 × 20 × 40 mm | Underslung Payload Rig |
| **21** | **Actuation** | **2 × SC09 Servos (2.3 kg·cm)** | Dual Micro Serial Bus Servos (Jaws A & B) | Precision Robotic Gripper Jaw Actuation | 23 × 12 × 25 mm (ea.) | Robotic Claw Mechanism |

---

## 12. Technical Documentation & Interactive Tooling

* **[wiring_and_connection_guide.md](file:///w:/JECH_UI/wiring_and_connection_guide.md):** Complete pin-to-pin wiring manual, terminal block mapping, wire gauges, and ArduPilot parameters.
* **[system_wiring_diagram.html](file:///w:/JECH_UI/system_wiring_diagram.html):** Interactive 3D graphical digital twin, subsystem layer toggles, and live pin-level circuit inspector.
* **[bench_test_graph.html](file:///w:/JECH_UI/bench_test_graph.html):** Interactive dual-axis motor bench test charts, throttle curves, dynamic current modeling, and efficiency analytics.
