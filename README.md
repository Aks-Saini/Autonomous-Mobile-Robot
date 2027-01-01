# Autonomous Mobile Robot (AMR)
This repository holds the ROS 2 Jazzy software stack and ESP32 firmware for a ~15 kg, 2WD differential-drive Autonomous Mobile Robot We built in November 2026 during my first semester of M.Tech Robotics at IIT Delhi under Prof. Sunil Jha.

## Physical Specifications

- **Dimensions:** 480 × 380 mm chassis top plate (wheels protrude ~6 mm past the 380 mm side)
- **Wheel Track Width:** 420 mm (wheel-center to wheel-center)
- **Wheel Diameter:** 100 mm
- **Total Mass:** ~15 kg
- **Drive Configuration:** 2WD differential drive with 2× omni-directional castor wheels
- **Odometry & Sensing:** 540 ticks/rev quadrature encoders fused with BNO085/BNO080 IMU yaw rate via `robot_localization` EKF (`odom` → `base_link`)
- **LiDAR:** Slamtec RPLIDAR S2E (30 m max range, 10.0 Hz, static Ethernet `192.168.11.2:8089`)
- **Power System:** Dual LiFePO4 rails -> 12.8 V 12 Ah (4S2P) for motors, 12.8 V 6 Ah (4S1P) for compute/logic, 50 A isolator E-stop & inline blade fuses

## Repository Structure

```text
Autonomous-Mobile-Robot/
├── ros_package/         # ROS 2 Jazzy package (amr_bringup, launch, config, urdf, worlds)
│   ├── amr_bringup/     # Custom CRC8 UART serial bridge (amr_serial_bridge.py)
│   ├── config/          # EKF, Nav2, SLAM, twist_mux & velocity_smoother YAMLs
│   ├── launch/          # Hardware bringup, Nav2 & Gazebo simulation launch files
│   ├── urdf/            # Robot description (amr.urdf)
│   ├── worlds/          # Gazebo simulation environment (maze.sdf)
│   └── test/            # Package lint & unit tests (copyright, flake8, pep257)
├── firmware_esp32/      # Final ESP32 PID, encoder (PCNT), IMU & serial bridge firmware
├── cad/                 # Full Fusion 360 robot assembly (Model V3.f3z)
├── Testing_files/       # Iterative bringup sketches for ESP32 integration (open-loop, IMU, encoder, PID v1)
└── build_images/        # Build gallery photos and demo run videos
```


## Build Gallery

| Finished Exterior | Internal Layout & Wiring |
| :---: | :---: |
| ![Final External Look](build_images/final_external_look.jpg) | ![Final Internal View](build_images/final_internal_view.jpeg) |

| Enclosure & LiDAR Mount | Initial Chassis Build |
| :---: | :---: |
| ![Orthographic Top View](build_images/orthro_top_view.jpeg) | ![Initial Chassis Build](build_images/intial_chasis_build.jpeg) |


## Demo Runs

| Indoor (Lab) Run | Outdoor Run |
| :---: | :---: |
| <video src="https://github.com/user-attachments/assets/01b5abb4-0f35-4c9d-a8fa-1011663912c3" width="320" controls></video> | <video src="https://github.com/user-attachments/assets/7177299c-5f7d-49d9-a6b0-10f224f77ef4" width="320" controls></video> |

## Serial Protocol (RPi 5 ↔ ESP32)

- **Baud Rate:** `460800` baud, little-endian, packed structs (`#pragma pack(push, 1)`)
- **Frame Sync Header:** `0xAA 0x55`
- **Loop / Telemetry Rate:** `50 Hz` (`20 ms` period)
- **Watchdog:** Motors zero out if no valid command is received for `250 ms`
- **CRC-8 Algorithm:** Dallas/Maxim-style, **MSB-first**, polynomial `0x31`, init `0x00`, no reflection, xorout `0x00`, computed over all bytes preceding `crc8` (including the `0xAA 0x55` header).

### Command Packet (RPi 5 → ESP32, 12 bytes)

| Offset | Type | Field | Description |
|---|---|---|---|
| `0` | `uint8_t[2]` | `header` | Sync bytes: `0xAA, 0x55` |
| `2` | `float` | `target_vel_l` | Left wheel target velocity (`m/s`, clamped to `±1.20`) |
| `6` | `float` | `target_vel_r` | Right wheel target velocity (`m/s`, clamped to `±1.20`) |
| `10` | `uint8_t` | `flags` | Bit `0` (`0x01`): E-stop / zero velocity & reset PI · Bit `1` (`0x02`): rising-edge reset encoders & re-anchor yaw |
| `11` | `uint8_t` | `crc8` | CRC-8 over bytes `0..10` |

### Telemetry Packet (ESP32 → RPi 5, 56 bytes)

| Offset | Type | Field | Description |
|---|---|---|---|
| `0` | `uint8_t[2]` | `header` | Sync bytes: `0xAA, 0x55` |
| `2` | `uint32_t` | `timestamp_ms` | ESP32 `millis()` timestamp |
| `6` | `int32_t` | `enc_l` | Left encoder cumulative ticks |
| `10` | `int32_t` | `enc_r` | Right encoder cumulative ticks |
| `14` | `float[4]` | `qi, qj, qk, qr` | BNO085 game rotation vector quaternion (yaw-reanchored) |
| `30` | `float[3]` | `gx, gy, gz` | Calibrated gyroscope (`rad/s`) |
| `42` | `float[3]` | `ax, ay, az` | Accelerometer (`m/s²`) |
| `54` | `uint8_t` | `imu_valid` | `1` if IMU reports active, `0` during reset/recovery |
| `55` | `uint8_t` | `crc8` | CRC-8 over bytes `0..54` |


## Bill of Materials (BOM)

<details>
<summary><b>Click to expand full Bill of Materials (Total: ₹89,596)</b></summary>

<br>

| Component | Part / Model | Qty | Unit Price | Total |
| :--- | :--- | :---: | :---: | :---: |
| Battery (Motors) | [Pro-Range IFR 32650 12.8V 12000mAh 3C 4S2P LiFePO4](https://robu.in/product/pro-range-ifr-32650-lifepo4-12000mah-12-8v-4s2p-protected-battery-pack-3c/) | 1 | ₹3,359 | ₹3,359 |
| Battery (Logic/Compute) | [Pro-Range IFR 32650 12.8V 6000mAh 4S1P LiFePO4](https://robu.in/product/pro-range-ifr-32650-lifepo4-6000mah-12-8v-4s1p-protected-battery-pack-3c-dc-jack-male-female/) | 1 | ₹1,889 | ₹1,889 |
| SBC | [Raspberry Pi 5 (8GB)](https://robu.in/product/raspberry-pi-5-model-8gb/) | 1 | ₹20,049 | ₹20,049 |
| Active Cooler | [Official Raspberry Pi 5 Active Cooler](https://robu.in/product/official-raspberry-pi-5-active-cooler/) | 1 | ₹519 | ₹519 |
| Storage | [SanDisk microSDXC UHS-I 64GB Class 10](https://robu.in/product/sandisk-micro-sdxc-ush-i-64gb-class-10-memory-card/) | 1 | ₹1,949 | ₹1,949 |
| Microcontroller | [ESP32 Dev Board WiFi+Bluetooth (RKI-1454)](https://robokits.co.in/wireless-solutions/iot-esp-module/esp32-development-board-wifi-bluetooth) | 1 | ₹420 | ₹420 |
| 2D LiDAR | [Slamtec RPLIDAR S2E (30m, Ethernet, IP65)](https://robu.in/product/rplidar-s2e-360-degree-laser-range-scanner-30m-range-2d-point-cloud-map-80000-lux-light-resistance-ip65-high-safety-for-human-eye/) | 1 | ₹41,450 | ₹41,450 |
| IMU | [Adafruit 9-DOF Orientation Fusion BNO080 (STEMMA QT)](https://robu.in/product/adafruit-9-dof-orientation-fusion-bno080-stemma-qt/) | 1 | ₹3,941 | ₹3,941 |
| Motor (with Encoder) | [Pro-Range 147.2 N-cm 370 RPM 12V Planetary Gear Motor PGM45775-19.2K (ME-775, 7PPR)](https://robu.in/product/pro-range-planetary-gear-dc-motor-12v-370-rpm-147-2-n-cm-pgm45775-19-2k-with-encoder-me-7757ppr/) | 2 | ₹3,229 | ₹6,458 |
| Motor Driver | [Cytron 20A 6V–30V Dual-Channel DC Motor Driver](https://robu.in/product/cytron-20amp-6v-30v-dc-motor-driver-2-channels/) | 1 | ₹4,034 | ₹4,034 |
| Wheel | [Heavy Duty Disc Wheel 100mm (Grey)](https://robu.in/product/modified-heavy-dutyhd-disc-wheel-100mm-dia-grey-color/) | 2 | ₹639 | ₹1,278 |
| Motor Coupling | [Anti-Slip Motor Coupling (10mm ID)](https://robu.in/product/anti-slip-motor-coupling-10mm-internal-dia-id/) | 2 | ₹839 | ₹1,678 |
| Motor Bracket | [EasyMech Universal Bracket (IG42/IG45 Tauren Bend)](http://robu.in/product/universal-bracket-ig42ig45-tauren-motor-bend/) | 2 | ₹349 | ₹698 |
| Castor Wheel | [Omni-Directional Castor Wheel (RKI-2771)](https://robokits.co.in/robot-parts/castors/castor-wheel-for-omni-directional-robots) | 2 | ₹54 | ₹108 |
| Buck Converter | [XY-3606 24V/12V to 5V 5A DC-DC Module](https://robu.in/product/24v-12v-to-5v-5a-power-module-dc-dc-xy-3606-power-converter/) | 1 | ₹139 | ₹139 |
| Control Switch | [30A Illuminated Rocker Switch (Blue)](https://robu.in/product/4-pins-250v-12v-ul-illuminated-30a-rocker-switch-blue/) | 1 | ₹299 | ₹299 |
| Main / E-Stop Switch | [50A Battery Isolator Selector Switch](https://robu.in/product/50a-battery-isolator-selector-switch-black/) | 1 | ₹699 | ₹699 |
| Fuse Holder | [Waterproof In-Line Blade Fuse Holders (5 pcs)](https://robu.in/product/waterproof-in-line-blade-fuse-with-holders-for-car-fuse-replacement-socket-5pcs/) | 1 | ₹629 | ₹629 |
| Chassis & Extrusion | 2020 Aluminium Extrusion & 3mm Sheet (IIT Delhi Fab Lab) | 1 | ₹0 | ₹0 |
| **Total** | | | | **₹89,596** |

</details>

## Commands to run the robot
Run each command in a separate terminal:

```bash
ros2 launch amr_bringup robot_base.launch.py
```
```bash
ros2 launch sllidar_ros2 sllidar_s2e_launch.py frame_id:=laser_frame
```
```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```
```bash
ros2 launch amr_bringup nav2.launch.py
```

## CAD & Prototyping
- **Full Assembly:** Open `cad/Model V3.f3z` in Autodesk Fusion 360 for the complete chassis, motor mounts, LiDAR bracket, and enclosure layout.
- **Bringup Sketches:** `Testing_files/` preserves the incremental hardware tests used during development (`open_loop_control.ino`, `esp8266_test.ino`, `imu_testing.ino`, `imu_testing_I2C.ino`, `imu_encoder_test.ino`, and `pid_control_v1.ino`).
