# UC-SLAM on the X500 UAV, from parts to VIO flight

Holybro X500 V2 with a Pixhawk 6C, a Jetson Orin NX, a RealSense D455 and a Garmin LIDAR-Lite v3. It flies indoors without GPS. UC-SLAM gives the position (stereo-inertial VIO) and PX4 fuses it. The TX16S with the R81 receiver is the safety pilot's link. The laptop works with the Jetson over Wi-Fi. [pairs_uav_system](https://github.com/pairs-lab/pairs_uav_system) adds autonomous flight at the end.

**Status.** Nothing in this guide has run on this vehicle yet. Each step ends with a **Check**. Do not go on until it passes.

## Contents

- [0 Overview](#0-overview), [1 Parts and wiring](#1-parts-and-wiring)
- [Part A, airframe on the radio](#part-a-airframe-on-the-radio). [2 QGroundControl](#2-qgroundcontrol-on-the-laptop), [3 Firmware](#3-firmware-and-airframe), [4 No GPS](#4-no-gps-no-compass-sensor-calibration), [5 Radio](#5-radio), [6 Battery](#6-battery-and-safety-parameters), [7 Motors](#7-motors-with-the-props-off), [8 LIDAR](#8-lidar-lite-v3-and-range-height), [9 First hovers](#9-props-on-and-first-hovers)
- [Part B, Jetson and D455](#part-b-jetson-and-d455). [10 Check](#10-jetson-check-power-mode-swap), [11 Build](#11-build-uc-slam), [12 D455](#12-realsense-d455-and-the-stereo-settings), [13 Bench test](#13-bench-test-stereo-pass-test)
- [Part C, links](#part-c-links). [14 Laptop](#14-laptop-and-jetson), [15 Serial link](#15-jetson-and-pixhawk-serial-link), [16 MAVROS](#16-mavros-and-qgroundcontrol-over-wi-fi)
- [Part D, VIO flight on the radio](#part-d-vio-flight-on-the-radio). [17 PX4](#17-px4-vision-parameters-and-failsafes), [18 Bridge](#18-the-bridge), [19 Checks](#19-checks-with-the-props-off), [20 Ladder](#20-flight-ladder)
- [Part E, pairs_uav_system](#part-e-pairs_uav_system). [21 Container](#21-pairs-in-a-container), [22 Configs](#22-pairs-configs), [23 Session and flight](#23-pairs-session-and-flight)
- [24 After a flight](#24-after-a-flight), [25 Troubleshooting](#25-troubleshooting), [26 Mono mode](#26-appendix-mono-mode-with-the-depth-prior), [27 Sources](#27-sources)

---

## 0 Overview

### 0.1 Links

| Link | Between | Carries | Part |
|---|---|---|---|
| RC 2.4 GHz, FrSky D8 | TX16S, R81, Pixhawk `RC` (SBUS) | sticks, flight mode, kill, offboard switch | A |
| USB-C | laptop, Pixhawk | firmware and setup on the bench | A |
| SiK radio | laptop USB, Pixhawk `TELEM1` | QGroundControl. Works without the Jetson | A |
| I2C | LIDAR-Lite v3, Pixhawk | height over the floor | A |
| USB 3 | D455, Jetson | IR stereo images and IMU | B |
| Wi-Fi | laptop, Jetson | SSH with tmux, QGroundControl over TCP 5760 | C |
| UART 2 Mbit/s | Jetson, Pixhawk `TELEM3` | MAVLink for MAVROS | C |

No GPS is used. The GPS module stays plugged in only for its safety switch, buzzer and LED.

### 0.2 Data flow

```text
D455 IR stereo + IMU -> slam_node -> px4_bridge -> /uav1/mavros/odometry/out -> PX4 EKF2
PX4 EKF2 = IMU + vision (x, y, yaw) + LIDAR (height)
  part D  PX4 Position mode, flown on the RC
  part E  /uav1/mavros/odometry/in -> pairs passthrough estimator -> pairs control -> PX4 Offboard
```

### 0.3 Order of work

| Part | Sections | Done when |
|---|---|---|
| A Airframe on the radio | 2 to 9 | steady hover in Altitude mode on the LIDAR height |
| B Jetson and D455 | 10 to 13 | stereo pass test of section 13 |
| C Links | 14 to 16 | MAVROS connected, QGroundControl over Wi-Fi |
| D VIO flight on the radio | 17 to 20 | Position mode holds on VIO |
| E pairs_uav_system | 21 to 23 | take off, go to and land in Offboard |

Do not start part D before part A flies well. A shaky airframe and a new estimator cannot be debugged together.

### 0.4 What was tested

| Part | Status |
|---|---|
| Airframe steps | written from the PX4, Holybro, RadioMaster and Garmin docs. Not run on this vehicle |
| UC-SLAM on the Jetson | tested on the x86 desktop and in the `ucslam:humble` container. Never on the Orin |
| Stereo-inertial tracking | EuRoC replays on the desktop only. Never on D455 data |
| Bridge, MAVROS, PX4 | unit tests and replays. Never with MAVROS or PX4. The `odometry` output never ran live |
| pairs_uav_system on the Jetson | not tried (section 21) |
| Rate and latency | earlier desktop tests only. 17 to 18.5 Hz from a 20 Hz camera, latency p50 106 ms on a loaded machine. PX4 asks for 30 to 50 Hz |

---

## 1 Parts and wiring

| Part | Connects to | Note |
|---|---|---|
| X500 V2 frame, 4x 2216 KV920 motor, 4x BLHeli_S 20A ESC, 1045 props | ESC signals to PWM out 1 to 4 | white signal wire up |
| Pixhawk 6C | centre of the top plate | arrow forward |
| PM02 V3 power module | battery, `POWER1` | 5 V and battery readings |
| GPS module of the kit | `GPS1` | safety switch, buzzer and LED only. PX4 ignores its GPS and compass (section 4) |
| RadioMaster R81 | `RC` (SBUS) | black GND, red 5 V, yellow signal |
| SiK radio pair | air side on `TELEM1`, ground side on the laptop USB | same band (433 or 915 MHz), shipped paired |
| Garmin LIDAR-Lite v3 | `I2C` | 680 uF capacitor, section 8 |
| Jetson Orin NX | `TELEM3` over its UART (section 15) | powered from the flight battery through a regulator rated for its power mode |
| RealSense D455 | Jetson USB 3 | rigid mount, short USB 3 cable, vibration damped. Its IMU is inside the camera |
| 4S LiPo | power distribution board | the Jetson and the camera also draw from it |

`TELEM2` stays free. `TELEM3` goes to the Jetson because the lab's PX4 SD-card file (section 15.3) starts MAVLink there.

PX4 numbers a quad X like this. You confirm it in section 7.

| PX4 output | Position | Turns | Prop |
|---|---|---|---|
| Motor 1 | front right | counter-clockwise | white or silver tip |
| Motor 2 | back left | counter-clockwise | white or silver tip |
| Motor 3 | front left | clockwise | black tip |
| Motor 4 | back right | clockwise | black tip |

---

## Part A, airframe on the radio

Laptop and Pixhawk only, no Jetson. **Props stay off until section 9.**

## 2 QGroundControl on the laptop

QGroundControl is needed for every setup step below. Use it, not Mission Planner (the ArduPilot station).

```bash
sudo usermod -aG dialout "$(id -un)"
sudo apt remove --purge -y modemmanager
sudo apt install -y libfuse2 libxcb-xinerama0 libxkbcommon-x11-0 libxcb-cursor0
chmod +x ~/Downloads/QGroundControl-x86_64.AppImage    # from qgroundcontrol.com
~/Downloads/QGroundControl-x86_64.AppImage
```

Log out and in after `usermod`. ModemManager grabs serial ports and breaks the USB and radio links.

**Check.** QGroundControl opens and shows "Not Connected".

## 3 Firmware and airframe

1. Connect the Pixhawk by USB, no battery.
2. **Vehicle Setup, Firmware.** Unplug and replug the USB while the page is open. Pick **PX4 Pro**, stable release.
3. **Vehicle Setup, Airframe.** Pick **Quadrotor x, Holybro 500 V2** (`SYS_AUTOSTART` 4019). If it is missing, pick **Holybro S500**. Apply and restart.

Choices on the first QGroundControl screens are PX4, Multi-Rotor and metric units.

**Check.** The Summary page shows the firmware version. Write it down, because EKF defaults depend on it (section 17). **Vehicle Setup, Actuators** shows four motors in an X.

## 4 No GPS, no compass, sensor calibration

Set in **Vehicle Setup, Parameters**, then reboot.

| Parameter | Value | Why |
|---|---|---|
| `EKF2_GPS_CTRL` | 0 | no GPS fusion |
| `SYS_HAS_MAG` | 0 | arming needs no compass |
| `EKF2_MAG_TYPE` | 5 (None) | no compass fusion. Steel indoors bends the field. Heading comes from vision in part D |
| `COM_ARM_WO_GPS` | 1 | arming without GPS allowed. It is the default, check it |
| `CBRK_IO_SAFETY` | 22027 | only if you remove the GPS module. It turns the safety switch off |

Then **Vehicle Setup, Sensors**, with the vehicle off the ground and still.

| Step | What you do |
|---|---|
| Accelerometer | six positions, hold each still until it turns green |
| Gyroscope | keep it still |
| Level horizon | set it level, press OK |

Skip the compass.

**Check.** The three are green. After a reboot there is no compass or GPS preflight error. Until part D the heading has no reference and drifts slowly. Stabilized and Altitude modes do not need it.

## 5 Radio

### 5.1 Bind the R81

The R81 is a FrSky D8 receiver.

1. On the TX16S, make a model for the X500. **Model Setup**, internal RF module **MULTI**, protocol **FrSky D**, sub-protocol **D8**, channels Ch1 to Ch16.
2. Props off, battery out. Hold the R81 button and plug the battery in. The LED turns solid red after about 3 s (bind mode).
3. Press **Bind** on the TX16S. The receiver LED blinks, then settles.
4. Leave bind mode and power cycle the vehicle.

Bind on battery power, not on USB alone. The USB 5 V rail is weak.

**Check.** **Vehicle Setup, Radio** shows the bars move with the sticks.

### 5.2 Channels and calibration

Set one source per channel on the TX16S **Mixer** page. The R81 passes 8 channels.

| Channel | TX16S | Use | PX4 parameter |
|---|---|---|---|
| 1 to 4 | sticks | roll, pitch, throttle, yaw | radio calibration |
| 5 | SA, 3 positions | flight mode | `RC_MAP_FLTMODE` 5 |
| 6 | SF, 2 positions | kill switch | `RC_MAP_KILL_SW` 6 |
| 7 | SB, used as 2 positions (up off, down on) | offboard switch, part E | `RC_MAP_OFFB_SW` 7 |
| 8 | free | spare | |

Then **Vehicle Setup, Radio**. Press OK, pick stick mode 2 (TX16S default, throttle on the left), follow the screen and move every switch through its travel.

**Check.** Each stick moves the right bar over its whole range. Throttle low is at the bottom.

### 5.3 Flight modes, kill, arming

**Vehicle Setup, Flight Modes.** Mode channel 5, kill switch channel 6, offboard switch channel 7.

| SA | Mode | Needs |
|---|---|---|
| up | Stabilized | nothing. The pilot holds everything |
| middle | Altitude | a height estimate (LIDAR, section 8) |
| down | Position | a position estimate (vision, part D) |

- Arm with the stick gesture (throttle down, yaw right). Hold the safety switch on the GPS module for 1 s first.
- The kill switch stops the motors at once. Flipped back within `COM_KILL_DISARM` (5 s) the motors restart. After that the vehicle disarms.

**Check.** Props off. Flip SA and see the mode change in QGroundControl. Flip SF and see the kill state. Find SF without looking. Offboard on SB is refused until part E, which is expected.

## 6 Battery and safety parameters

| Parameter | Value | Meaning |
|---|---|---|
| `BAT1_N_CELLS` | 4 | 4S pack |
| `BAT1_V_CHARGED`, `BAT1_V_EMPTY` | 4.2, 3.5 | volts per cell |
| `COM_LOW_BAT_ACT` | warning | the pilot lands |
| `NAV_RCL_ACT` | 3 (Land) | RC loss. Return needs a home position and GPS |
| `NAV_DLL_ACT` | 0 (off) | ground link loss. Wi-Fi can drop and the RC is the safety link |

**Check.** The voltage in QGroundControl matches a meter on the pack within about 0.1 V.

## 7 Motors with the props off

### 7.1 Motor test

**Props off. Say it out loud.** Battery in. **Vehicle Setup, Actuators**, switch Actuator Testing on and move each motor slider a little.

**Check.** Each motor spins at the position and in the direction of the table in section 1. Wrong position, move the ESC lead. Wrong direction, swap two of the three motor wires. The console equivalent is `motor_test test -m 1 -p 10`, then `motor_test stop`.

### 7.2 ESC calibration

The kit's BLHeli_S ESCs run PWM and need this once. **Props off.**

1. Battery out, Pixhawk on USB.
2. **Vehicle Setup, Power**, ESC **Calibrate**.
3. Plug the battery in when asked. Wait for the success message, then unplug it.

Never with props on. An ESC that misses the signal runs at full throttle. DShot600 (`DSHOT_CONFIG` 600) needs no calibration. Switch to it only after the airframe flies, then redo 7.1.

**Check.** All four motors start together at low throttle in the motor test.

## 8 LIDAR-Lite v3 and range height

| LIDAR wire | Pixhawk `I2C` |
|---|---|
| red | 5 V |
| black | GND |
| green | SCL |
| blue | SDA |
| orange, yellow | not connected. An open yellow wire selects I2C |

**Solder a 680 uF electrolytic capacitor across 5 V and GND, close to the sensor, with the right polarity.** The laser draws up to 135 mA in bursts. Without it you get I2C errors and jumping readings. If the readings stay noisy, power it from a separate 5 V BEC with the ground shared. Mount it looking straight down, clear of the legs and the props.

| Parameter | Value | Meaning |
|---|---|---|
| `SENS_EN_LL40LS` | 2 | driver on I2C. Reboot |
| `EKF2_RNG_POS_X`, `_Y`, `_Z` | measured | sensor position from the centre of gravity, m, forward-right-down |
| `EKF2_RNG_PITCH` | 0 | straight down |
| `EKF2_MIN_RNG` | your reading on the ground | range when the vehicle stands on the floor |
| `EKF2_HGT_REF` | 2 (range) | height from the LIDAR. Needs a flat floor. Reboot |
| `EKF2_RNG_CTRL` | 2 (enabled) | always fuse the range |
| `EKF2_BARO_CTRL` | 1 | barometer as backup height |

With range height, Altitude mode never depends on vision. It stays a clean fallback when VIO fails in part D. Over an uneven floor use vision height instead (section 17). pairs uses the same sensor as its height above ground (`garmin_agl`, part E). It reaches pairs through PX4 and MAVROS.

In **Analyze Tools, MAVLink Console**

```text
ll40ls status
listener distance_sensor
listener vehicle_local_position
```

**Check.** The device is at `0x62`. `current_distance` follows the true height when you lift the frame (0.5 m reads near 0.5). The `z` of `vehicle_local_position` follows too (negative is up).

## 9 Props on and first hovers

### 9.1 Spin check

Battery out. Fit the props (table of section 1) and tighten the nuts. Battery in, arm, about 20 % throttle in Stabilized for 2 s, disarm.

**Check.** The frame tries to sit still. A violent twitch means a prop or a direction is wrong. Redo 7.1.

### 9.2 Preflight

| Check | Pass |
|---|---|
| props tight and the right way round, frame screws tight | yes |
| battery strapped, leads clear of the props | yes |
| TX16S on, X500 model, throttle down, SA up (Stabilized), SB up | yes |
| QGroundControl "Ready to Fly", no red warning | yes |
| battery voltage matches your meter | yes |
| safety switch held 1 s | yes |
| you reach SF without looking | yes |

### 9.3 Hovers

Indoors in a net or a large clear room, or outdoors in open space. Nobody within 5 m.

1. Stand behind the vehicle, facing the same way.
2. Arm in Stabilized. Raise the throttle slowly. Hover at 1 m for 20 s. Land, disarm.
3. Next flight, the same in Altitude mode. The height now comes from the LIDAR.
4. Download each log (**Analyze Tools, Log Download**).

No Position mode yet, it needs vision (part D). If it gets dangerous, flip SF.

**Check (end of part A).** Altitude mode holds the height steadily. No twitches, no estimator warnings.

---

## Part B, Jetson and D455

The Jetson already runs Ubuntu 22.04 (JetPack 6). Nothing to flash. Work on the bench.

## 10 Jetson check, power mode, swap

```bash
cat /etc/nv_tegra_release             # R36 (release), REVISION: 4.x is JetPack 6.1 or newer
sudo nvpmodel -m 0                    # MAXN
sudo jetson_clocks                    # again after every boot
sudo fallocate -l 16G /swapfile_ucslam && sudo chmod 600 /swapfile_ucslam
sudo mkswap /swapfile_ucslam && sudo swapon /swapfile_ucslam
echo '/swapfile_ucslam none swap sw 0 0' | sudo tee -a /etc/fstab
free -h
```

- Add the swap before the build. On an 8 GB module the compiler can run out of memory without it. Run the swap lines once, they append to `/etc/fstab`.
- Use mode 0. The 20W and 25W modes cap the GPU at 408 MHz.
- JetPack 6.0 (R36.3) is not recommended. Its TensorRT 8.6 is untested.

**Check.** `sudo nvpmodel -q` prints MAXN. `free -h` shows about 16 GiB more swap.

## 11 Build UC-SLAM

```bash
git clone --recurse-submodules https://github.com/pairs-lab/uc-slam.git ~/ucslam    # private, needs your GitHub login
cd ~/ucslam
scripts/jetson/setup_jetson.sh --steps check
scripts/jetson/setup_jetson.sh --steps check,deps,sysctl,build,ws
```

Run it as your user, not with sudo. It asks for your password when it needs it. Read every `[FAIL]` and `[WARN]` of the check first. Logs go to `~/ucslam_logs/setup/`.

| Step | Does |
|---|---|
| `check` | read only. JetPack, CUDA, OpenCV, ROS, power mode, swap, `rmem_max`, dialout, serial ports |
| `deps` | ROS 2 Humble, MAVROS, GeographicLib, RealSense apt driver, dialout. No `apt upgrade`, which can upgrade the L4T packages |
| `sysctl` | `net.core.rmem_max` and `~/.ros/cyclonedds.xml`. Without them DDS drops images silently |
| `build` | `./build.sh` (Pangolin, vocabulary, `libORB_SLAM3`). Needs internet the first time |
| `ws` | `colcon build` into `~/ucslam_ws`, writes `~/ucslam_ws/ucslam_env.sh` |

Stereo flight needs only these steps. The default run (no `--steps`) also installs the depth network of mono mode (section 26). If the build is killed for memory, add `--jobs 1`.

```bash
source ~/ucslam_ws/ucslam_env.sh
ldd ~/ucslam_ws/install/ucslam_ros/lib/ucslam_ros/slam_node | grep -c libopencv_core
ldd ~/ucslam_ws/install/ucslam_ros/lib/ucslam_ros/slam_node | grep -E 'cv_bridge|not found'
cat /proc/sys/net/core/rmem_max
echo 'export ROS_DOMAIN_ID=42' >> ~/.bashrc
```

**Check.** `1` (one OpenCV, JetPack's 4.8), then no output, then `2147483647`. Keep JetPack's OpenCV. Source `ucslam_env.sh` in every shell before a launch. Domain 42 keeps other computers off the Jetson's ROS graph. Any number from 1 to 101 that nobody else uses works.

## 12 RealSense D455 and the stereo settings

### 12.1 Driver and IMU

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false imu_chip:=bmi055
```

In a second window

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 topic hz /camera/camera/infra1/image_rect_raw
ros2 topic hz /camera/camera/imu
```

**Check.** About 30 Hz and about 200 Hz. If the IMU is silent, try the other chip.

| IMU chip | Units | Accelerometer rates | Launch argument |
|---|---|---|---|
| BMI055 | SKU K83122-100 | 62.5 or 250 Hz | `imu_chip:=bmi055` |
| BMI085 | SKU K83122-110/111, D455f | 100 or 200 Hz | `imu_chip:=bmi085` |

Still silent means the JetPack 6 kernel lacks the HID drivers. Build librealsense with the RSUSB backend.

```bash
sudo apt remove ros-humble-realsense2-camera ros-humble-librealsense2    # stop if apt lists an OpenCV package
git clone https://github.com/realsenseai/librealsense.git ~/librealsense && cd ~/librealsense
git checkout "$(git tag --list '*2.58*' | sort -V | tail -1)"
mkdir -p build && cd build && cmake .. -DFORCE_RSUSB_BACKEND=ON -DBUILD_WITH_CUDA=ON -DCMAKE_BUILD_TYPE=Release
make -j2 && sudo make install && cd .. && sudo ./scripts/setup_udev_rules.sh
mkdir -p ~/rs_ws/src && cd ~/rs_ws/src
git clone -b ros2-master https://github.com/realsenseai/realsense-ros.git
git -C realsense-ros checkout "$(git -C realsense-ros tag --list '*4.58*' | sort -V | tail -1)"
cd ~/rs_ws && source /opt/ros/humble/setup.bash && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
cd ~/ucslam && scripts/jetson/setup_jetson.sh --steps ws --no-realsense-apt
```

**Check.** `ros2 pkg prefix realsense2_camera` prints a path under `~/rs_ws/install`. The camera firmware is 5.17.3.10 or newer (`rs-enumerate-devices`).

### 12.2 Stereo settings file

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false record:=true imu_chip:=bmi055
```

Hold the camera level and still for 10 s, then Ctrl-C.

```bash
cd ~/ucslam
BAG=$(ls -d ~/ucslam_bags/d455_stereo_* | tail -1)
python3 scripts/jetson/make_d455_settings.py --bag $BAG --which stereo --imu-rate 200
```

| Printed | Expected |
|---|---|
| IMU rate | about 200 Hz, no long gaps |
| mean accelerometer | y near -9.8 (camera level and still) |
| stereo baseline | about 95 mm |
| file | `configs/d455/d455_stereo_inertial.yaml` |

**Check.** The infra1 image shows no IR dots. The launch turns the emitter off, because the moving dot pattern breaks tracking. Keep `Camera.type: "PinHole"`. `"Rectified"` crashes stereo-inertial ORB-SLAM3.

### 12.3 Kalibr and IMU noise, before flight

`/tf_static` holds factory design values, not a calibration of your unit. Wrong extrinsics break the IMU initialization. Run a Kalibr camera-IMU calibration of the IR pair, then

```bash
python3 scripts/jetson/make_d455_settings.py --bag $BAG --which stereo \
  --kalibr ~/kalibr/camchain-imucam-ir.yaml --kalibr-cam cam0 --imu-noise-scale 3
```

It prints `imu_time_offset:=<value>`. Pass it to every launch (0.0 without Kalibr). Propeller vibration raises the IMU noise. Use `--imu-noise-scale` 2 to 5 for flight and check it with the IMU recorded in ladder step 2 (section 20).

## 13 Bench test, stereo pass test

Props off, no MAVROS yet.

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo imu_chip:=bmi055 imu_time_offset:=0.0
```

In a second window

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 topic echo --once /ucslam/slam_node/status | grep -E 'message|key|value'
ros2 topic hz /ucslam/slam_node/odom
tegrastats
```

Move the camera by hand until the status goes from `waiting for IMU initialization` to `settling` to `tracking`.

| Status key | Expected |
|---|---|
| `state` | 2 tracking (3 recently lost, 4 lost) |
| `imu_initialized`, `settling` | true, then false after about 16 s of motion |
| `frames` | grows about 30 per second. Slower means lost images |
| `imu_short_frames`, `bad_images`, `imu_fill_skipped` | 0 |
| `track_ms_p90` | below 33 ms |
| `latency_ms_p50`, `latency_ms_p90` | positive, p90 below 200 ms. Write both down for section 17 |

A negative latency, or one above 1 s, means the camera stamps are not on the Jetson clock. Do not connect PX4 then.

**Stereo pass test (gate of part B).** Mark a start point. Settle the camera there and read the position. Carry it for 5 minutes (walk, turn, lift), put it back on the mark and read again.

```bash
ros2 topic echo --once /ucslam/slam_node/odom --field pose.pose.position
```

| Check | Pass |
|---|---|
| `state`, echoed every 30 s | always 2 |
| second read minus first read | a few cm in x, y and z |
| odometry rate | near 30 Hz. The bridge warns below 20 Hz |

If it fails, check `rmem_max` (section 11), try `image_qos_reliable:=true`, or a 15 Hz camera with a matching settings file. Do not go to part C before it passes.

Stop with Ctrl-C once and wait up to a minute. `slam_node` saves `f_ucslam.txt`, `kf_ucslam.txt` and the settings to `~/ucslam_out`.

---

## Part C, links

## 14 Laptop and Jetson

### 14.1 Network and SSH

Put both on the same Wi-Fi, a 5 GHz router near the flight area. Give the Jetson a fixed address (DHCP reservation on the router, or `nmcli`). On the laptop

```bash
cat >> ~/.ssh/config <<'EOF'
Host uav
    HostName <jetson-ip>
    User jetson
EOF
ssh-copy-id uav
ssh uav hostname
```

**Check.** The last line prints the Jetson's name without asking for a password.

### 14.2 What runs where

| Job | Where | How |
|---|---|---|
| all ROS nodes | Jetson | inside tmux, so a Wi-Fi drop does not stop them |
| start, watch, stop | laptop | `ssh uav -t tmux new -A -s uav` (attaches when the session exists) |
| QGroundControl | laptop | SiK radio always, TCP to the Jetson as a second link (section 16.2) |
| logs and bags | laptop | `rsync` after landing (section 24) |
| RViz, plots | laptop, bench only | same `ROS_DOMAIN_ID`, small topics only |

tmux keys are `Ctrl-b c` for a new window, `Ctrl-b n` for the next one and `Ctrl-b d` to detach.

During flights keep the laptop off the Jetson's ROS domain. Never subscribe to images over Wi-Fi. It loads both the Jetson and the link.

## 15 Jetson and Pixhawk serial link

### 15.1 Wire and test the UART

Jetson header pin 8 (TX) goes to the Pixhawk `TELEM3` RX, pin 10 (RX) to TX, pin 6 to GND. Leave the 5 V wire of the TELEM cable open. Both sides use 3.3 V logic.

Loopback test first. Disconnect the Pixhawk and join pins 8 and 10.

```bash
stty -F /dev/ttyTHS1 2000000 raw -echo
cat /dev/ttyTHS1 &
echo hello > /dev/ttyTHS1
sleep 1; kill %1
```

**Check.** `hello` is printed. `/dev/ttyTHS1` is the header UART of the Orin Nano devkit carrier on JetPack 6. Other carriers differ, and the lab's own rule uses `ttyTHS0`. Plan B is a USB-serial adapter (`/dev/ttyUSB0`).

### 15.2 The name /dev/pixhawk

pairs opens `/dev/pixhawk` at 2 Mbit/s (`pairs_uav_px4_api`, `mavros_realworld.launch.py`). Name the port that passed the loopback.

```bash
echo 'KERNEL=="ttyTHS1", MODE="0666", SYMLINK+="pixhawk"' | sudo tee /etc/udev/rules.d/99-pixhawk.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/pixhawk
```

**Check.** `/dev/pixhawk` points to the UART.

### 15.3 PX4 side, extras.txt on the SD card

PX4 runs `etc/extras.txt` from the SD card at boot. This is the lab's file (`pairs_uav_deployment`, `miscellaneous/pixhawk_sdcard_config/pixhawk_6x_6c/etc/extras.txt`). On the 6C `/dev/ttyS1` is `TELEM3`. The file starts MAVLink there at 2 Mbit/s and streams odometry, IMU and the LIDAR at 100 Hz for pairs.

```text
mavlink start -d /dev/ttyS1 -b 2000000
mavlink stream -d /dev/ttyS1 -s ATTITUDE -r 100
mavlink stream -d /dev/ttyS1 -s ATTITUDE_TARGET -r 100
mavlink stream -d /dev/ttyS1 -s HIGHRES_IMU -r 100
mavlink stream -d /dev/ttyS1 -s RC_CHANNELS -r 10
mavlink stream -d /dev/ttyS1 -s LOCAL_POSITION_NED -r 100
mavlink stream -d /dev/ttyS1 -s ODOMETRY -r 100
mavlink stream -d /dev/ttyS1 -s GLOBAL_POSITION_INT -r 100
mavlink stream -d /dev/ttyS1 -s SYS_STATUS -r 10
mavlink stream -d /dev/ttyS1 -s DISTANCE_SENSOR -r 100
mavlink stream -d /dev/ttyS1 -s HEARTBEAT -r 100
mavlink stream -d /dev/ttyS1 -s UTM_GLOBAL_POSITION -r 1
mavlink stream -d /dev/ttyS1 -s SERVO_OUTPUT_RAW -r 1
usleep 100000
```

Put the SD card in the laptop, save the file as `etc/extras.txt` (create `etc` at the root if needed), put the card back and reboot the Pixhawk. Nothing else may use `TELEM3`. `MAV_0_CONFIG`, `MAV_1_CONFIG`, `MAV_2_CONFIG` and `UXRCE_DDS_CFG` must not name TELEM 3.

**Check.** In the MAVLink console, `mavlink status` lists an instance on `/dev/ttyS1` at 2000000 baud.

## 16 MAVROS and QGroundControl over Wi-Fi

### 16.1 MAVROS on the Jetson

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 launch mavros px4.launch fcu_url:=/dev/pixhawk:2000000 gcs_url:=tcp-l:// namespace:=uav1/mavros
```

In a second window

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 topic echo --once /uav1/mavros/state | grep connected
ros2 topic hz /uav1/mavros/imu/data
```

**Check.** `connected: true` and about 100 Hz. The `/uav1/mavros` names match the MAVROS that pairs starts in part E, so nothing changes later.

### 16.2 QGroundControl over Wi-Fi

`gcs_url:=tcp-l://` makes MAVROS a TCP server on port 5760. In QGroundControl open **Application Settings, Comm Links, Add**. Type TCP, server address `<jetson-ip>`, port 5760, then Connect.

**Check.** QGroundControl shows the vehicle and loads the parameters over Wi-Fi. The SiK link keeps working at the same time. It is the link that survives a crash of the Jetson.

---

## Part D, VIO flight on the radio

## 17 PX4 vision parameters and failsafes

Check your PX4 version first. The default of `EKF2_EV_CTRL` changed from 15 (1.14, 1.15) to 0 (1.16 and newer).

| Parameter | Set | Meaning |
|---|---|---|
| `EKF2_EV_CTRL` | 9 | bit 0 horizontal position and bit 3 yaw. No vision height (the LIDAR has it), no velocity (the bridge sends none) |
| `EKF2_HGT_REF` | 2 (range) | from section 8. Over an uneven floor use 3 (vision) with `EKF2_EV_CTRL` 11 |
| `EKF2_MAG_TYPE`, `EKF2_GPS_CTRL` | 5, 0 | from section 4. The heading now comes from vision |
| `EKF2_EV_DELAY` | 0 to start | see below |
| `EKF2_EV_POS_X`, `_Y`, `_Z` | 0 | the bridge already applies the camera lever arm |
| `EKF2_EV_NOISE_MD` | 0 | message variance with a floor |
| `EKF2_EVP_NOISE`, `EKF2_EVA_NOISE` | 0.1, keep | the floor wins over the 0.01 that UC-SLAM sends |
| `EKF2_EV_QMIN` | 0 | MAVROS sends no quality |

Reboot and read the values back.

The pose carries the image stamp and MAVROS time sync maps it to the PX4 clock. So start `EKF2_EV_DELAY` at 0. If the vision innovations grow with fast motion, try a value near `latency_ms_p50` (section 13) and keep the one with the smaller innovations. PX4 starts vision fusion when samples come less than 200 ms apart and stops it after 400 ms without data.

| Failsafe | Value | Meaning |
|---|---|---|
| `COM_POSCTL_NAVL` | 0 | on position loss, Altitude mode with the pilot on the RC |
| `COM_POS_FS_EPH` | 5 m (default) | accuracy limit of a valid position |
| `COM_POS_FS_DELAY` | 1 s (default) | delay before the position failsafe |

The position failsafe acts only when PX4 judges the position invalid. After vision stops the position drifts first, which can take seconds. The pilot switches to Altitude at once instead. These values come from reading the PX4 parameter files and are not tested on this vehicle.

## 18 The bridge

### 18.1 Topic file for /uav1

The bridge sends `odometry` to `/uav1/mavros/odometry/out`. The MAVROS of pairs loads the `odometry` plugin and not `vision_pose`, so this one output serves parts D and E.

```bash
cp ~/ucslam/ros/ros2/ucslam_px4/config/px4_bridge.yaml ~/ucslam_ws/px4_bridge_uav1.yaml
sed -i -e 's#^\(\s*output:\).*#\1 odometry#' \
       -e 's#^\(\s*odometry_topic:\).*#\1 /uav1/mavros/odometry/out#' ~/ucslam_ws/px4_bridge_uav1.yaml
grep -nE '^\s*(output|odometry_topic):' ~/ucslam_ws/px4_bridge_uav1.yaml
```

**Check.** `output: odometry` and `odometry_topic: /uav1/mavros/odometry/out`. For slow indoor flights you can lower `max_speed_mps` in this file. It sets the jump detection (section 20).

### 18.2 Mount of the camera

The bridge turns the pose of the D455 IMU into the pose of `base_link` (FLU). Measure from the D455 IMU to the `base_link` point (the Pixhawk or the frame centre) along the camera axes. Right is +x, down is +y, forward is +z.

| Launch argument | Meaning | Example |
|---|---|---|
| `base_x`, `base_y`, `base_z` | base_link origin in the IMU optical axes, m | 5 cm behind and 3 cm below the IMU gives 0.0, 0.03, -0.05 |
| `base_roll`, `base_pitch`, `base_yaw` | rotation, rad. The default (1.5708, -1.5708, 0) is a camera that looks forward and level | keep for a forward level mount |
| `px4_use_tf:=true` | read the mount from TF (`imu` to `base_link`) instead | other mounts |

### 18.3 Start

Use three tmux windows on the Jetson. Window 1 runs MAVROS (section 16.1). Window 2 runs UC-SLAM and the bridge.

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo imu_chip:=bmi055 imu_time_offset:=0.0 \
  px4:=true px4_output:=odometry px4_params_file:=$HOME/ucslam_ws/px4_bridge_uav1.yaml \
  base_x:=0.0 base_y:=0.03 base_z:=-0.05 record:=true record_images:=false
```

Put in your own mount and time offset. `px4_output:=odometry` must be on the command line too, because the launch passes its own default (`vision_pose`) to the bridge. Window 3 watches.

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 topic echo --once /ucslam/px4_bridge/status | grep -E 'message|key|value'
ros2 topic hz /uav1/mavros/odometry/out
```

| Bridge status key | Expected |
|---|---|
| `state` | `hold: status: settling` until UC-SLAM is OK, then `sending` |
| `output` | `odometry` |
| `sent`, `invalid` | `sent` grows, `invalid` 0 |
| `jumps`, `resets` | 0 at rest |
| `rate_hz` | near 30, warning below 20 |
| `latency_ms_p50`, `latency_ms_p90` | close to the `slam_node` values |

The bridge sends only while UC-SLAM reports IMU initialized, not settling, and tracking.

## 19 Checks with the props off

### 19.1 Axes

```bash
ros2 topic echo /uav1/mavros/odometry/out --field pose.pose
```

Yaw in degrees from one message

```bash
python3 -c "import math,sys;x,y,z,w=map(float,sys.argv[1:]);print(math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))))" <x> <y> <z> <w>
```

| Action | Expected |
|---|---|
| level and still | orientation x and y near 0 |
| tilt forward, then sideways | roll and pitch match `/uav1/mavros/local_position/pose` within a few degrees |
| carry it forward | x and y move along the heading |
| lift it | z goes up |
| yaw left | the printed yaw grows (ENU). The heading in QGroundControl drops (NED) |

Roll or pitch near 90 deg means a wrong mount.

### 19.2 PX4 fuses vision

In the MAVLink console

```text
listener vehicle_visual_odometry
listener vehicle_local_position
listener estimator_status_flags
```

**Check.**

- `vehicle_visual_odometry` updates with your pose, and `vehicle_local_position` follows it while you carry the vehicle.
- `cs_ev_pos`, `cs_ev_yaw` and `cs_rng_hgt` are true. Field names can differ by version.
- In `vehicle_visual_odometry`, `timestamp` minus `timestamp_sample` is tens of ms, close to the bridge latency. Never negative, never seconds. That proves the time sync.

The QGroundControl heading is now the x axis of the SLAM map at start, not North. That is expected. Two points come from reading code, not from a run. PX4 ignores the NaN velocity of the `odometry` output, and it accepts vision yaw in its FRD frame without GPS. This check is the proof.

## 20 Flight ladder

### 20.1 Before each flight

1. Battery in, props on, **disarmed**, SF on kill.
2. Start the tmux windows of section 18.3.
3. Hold the frame by hand, away from the props. Move and turn it for 20 to 30 s until the bridge says `sending`.
4. Put it on the take-off spot. `/uav1/mavros/local_position/pose` follows the vision pose and is still.
5. QGroundControl offers Position mode while disarmed.
6. SF off kill. Arm in Altitude.

Repeat 3 to 5 after any restart of the launch.

### 20.2 Ladder

| Step | Setup | Pass | Stop when |
|---|---|---|---|
| 1 Hand-carried walk | props off, disarmed, bridge on, recording | local position follows the walk, no jumps, about 30 Hz, the path closes at the start | an axis is wrong, `rate_hz` below 20, `resets` grow |
| 2 Hover in Altitude | net or tether, vision fused. Record the IMU (`record_images:=false`) for the noise scale of 12.3 | PX4 position stays still while the vehicle hovers still, no estimator warnings | the position drifts or jumps |
| 3 Short Position hover | same place, ready to switch to Altitude | holds position, small moves follow the sticks | any jump, oscillation or `hold:` in the bridge |
| 4 Longer flights | larger area, loop back to the start | end position matches the start, latency and temperature stay in range | `tegrastats` shows throttling, low battery |

Rules

- Take off only when the bridge says `sending`. Never set `require_status_ok:=false` on a vehicle.
- On a lost track the bridge holds. PX4 stops vision fusion after 0.4 s and the position drifts. Switch to Altitude at once (the LIDAR keeps the height) and land. Do not wait for the failsafe.
- After any `hold:`, jump or reset in flight, no more Position mode in that flight. Land.
- Loop closures move the map. The bridge re-anchors large steps (`jumps`). Smaller corrections reach PX4 as small twitches.
- The Jetson and the camera draw from the flight battery. A brownout stops SLAM. Land with margin.
- If `slam_node` dies, the whole launch stops, bridge included. PX4 sees the vision timeout.

---

## Part E, pairs_uav_system

pairs is the lab's onboard stack, derived from the CTU-MRS UAV system. It flies the vehicle in Offboard. It reads PX4's fused estimate through its `passthrough` estimator and the LIDAR through `garmin_agl`. UC-SLAM, the bridge and the PX4 setup of part D stay the same. **Part E has not been tried.** Start it only after part D flies well.

## 21 pairs in a container

The pairs ROS 2 branch needs ROS 2 Jazzy (Ubuntu 24.04). The Jetson runs Ubuntu 22.04 with Humble, and the PAIRS apt repository has amd64 packages only (53 for jazzy, 0 for arm64 on 2026-12-13). So pairs runs in a `ros:jazzy` container on the Jetson, and UC-SLAM stays on the host.

| Way | How | Note |
|---|---|---|
| 1, simplest later | publish arm64 jazzy packages to the PAIRS apt repository | then the pairs `docker/Dockerfile` (`FROM ros:jazzy`) works on the Jetson as it is |
| 2, now | build pairs from source inside the container | below. A long build, it uses the swap of section 10 |
| no | build the ros2 branch on Humble | it targets Jazzy |

On the Jetson

```bash
docker --version || sudo apt install -y docker.io
sudo usermod -aG docker $USER            # log out and in
mkdir -p ~/pairs_ws/src ~/pairs_ws/config
docker run -d --name pairs --restart unless-stopped --net host --ipc host \
  --device "$(readlink -f /dev/pixhawk)":/dev/pixhawk \
  -v ~/pairs_ws:/pairs_ws -v ~/.ros/cyclonedds.xml:/root/.ros/cyclonedds.xml:ro \
  -e UAV_NAME=uav1 -e UAV_TYPE=x500 -e RUN_TYPE=realworld -e ROS_DOMAIN_ID=42 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e CYCLONEDDS_URI=file:///root/.ros/cyclonedds.xml \
  ros:jazzy sleep infinity
docker exec -it pairs bash
```

Inside the container

```bash
apt-get update && apt-get install -y python3-pip tmux ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-mavros ros-jazzy-mavros-extras
/opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
pip3 install --break-system-packages gitman
cd /pairs_ws/src
git clone -b ros2 https://github.com/pairs-lab/pairs_uav_core.git
git clone -b ros2 https://github.com/pairs-lab/pairs_uav_px4_api.git
cd pairs_uav_core/ros_packages && gitman install && cd /pairs_ws
rosdep update && rosdep install --from-paths src --ignore-src -r -y
MAKEFLAGS=-j2 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

UC-SLAM (Humble, host) and pairs (Jazzy, container) meet on one topic, `/uav1/mavros/odometry/out`. Both sides use Cyclone DDS and domain 42. ROS does not support mixing Humble and Jazzy officially. Section 23.2 checks that this topic crosses.

**Check.** `colcon build` ends without a failed package.

## 22 pairs configs

Four files go in `~/pairs_ws/config/`, which the container sees as `/pairs_ws/config/`.

`custom_config.yaml`

```yaml
pairs_uav_managers:
  estimation_manager:
    state_estimators: ["passthrough"]
    initial_state_estimator: "passthrough"
    agl_height_estimator: "garmin_agl"
  constraint_manager:
    allowed_constraints:
      passthrough: ["slow", "medium"]
    default_constraints:
      passthrough: "slow"
  uav_manager:
    takeoff:
      takeoff_height: 1.0
```

`world_config.yaml`, the safety box in the estimator frame (as the lab's `world_local.yaml`)

```yaml
pairs_uav_managers:
  world_origin:
    units: "LATLON"
    origin_x: 0.0
    origin_y: 0.0
  safety_area_manager:
    safety_area:
      enabled: true
      horizontal:
        frame_name: "local_origin"
        points: [-2.0, -2.0, 2.0, -2.0, 2.0, 2.0, -2.0, 2.0]
      vertical:
        frame_name: "local_origin"
        max_z: 2.0
        min_z: 0.5
      obstacles:
        present: false
```

Measure your room and keep 1 m from every wall and the ceiling. The estimator frame starts near the point where UC-SLAM started, so start UC-SLAM on the take-off spot.

`network_config.yaml`

```yaml
network:
  robot_names: [uav1]
```

`x500.yaml`, the platform file

```bash
curl -fsSL -o ~/pairs_ws/config/x500.yaml \
  https://raw.githubusercontent.com/pairs-lab/pairs_multirotor_simulator/ros2/config/pairs_uav_system/x500.yaml
```

Set `uav_mass` to the take-off mass with battery, Jetson and camera. The thrust model `motor_params` (a, b) in this file is the simulator's. The lab's real X500 file (`pairs_uav_deployment`, `config/pairs_uav_system/x500.yaml`) uses a 0.27665 and b -0.19642. Use those if your motors and props match.

## 23 pairs session and flight

### 23.1 Windows

Add a helper to the Jetson's `~/.bashrc`.

```bash
pairs() { docker exec -it pairs bash -lc 'source /opt/ros/jazzy/setup.bash && source /pairs_ws/install/setup.bash && cd /pairs_ws/config && exec "$@"' pairs "$@"; }
```

Stop the MAVROS of section 16.1 first. Only one process may own `/dev/pixhawk`, and pairs starts its own MAVROS with the same `/uav1/mavros` names. QGroundControl over TCP 5760 still works.

| Window | Command |
|---|---|
| hw_api (starts MAVROS) | `pairs ros2 launch pairs_uav_px4_api api.launch.py` |
| core | `pairs ros2 launch pairs_uav_core core.launch.py platform_config:=x500.yaml world_config:=world_config.yaml custom_config:=custom_config.yaml network_config:=network_config.yaml` |
| status | `pairs ros2 run pairs_uav_status status.sh` |
| autostart | `pairs ros2 launch pairs_uav_autostart automatic_start.launch.py` |
| ucslam, on the host | the launch of section 18.3 |

Keep the autostart `safety_timeout` at its default of 5 s. It is your time to abort a take-off.

### 23.2 Checks with the props off

| Check | Command | Pass |
|---|---|---|
| the UC-SLAM pose crosses into the container | `pairs ros2 topic hz /uav1/mavros/odometry/out` | near 30 Hz, as on the host |
| PX4 still fuses vision | `listener estimator_status_flags` in the MAVLink console | `cs_ev_pos` true |
| PX4 odometry reaches pairs | `pairs ros2 topic hz /uav1/hw_api/odometry` | near 100 Hz |
| the LIDAR reaches pairs | `pairs ros2 topic echo --once /uav1/hw_api/distance_sensor` | the true height |
| estimator | status window | `passthrough` active, no red line |

If the first check fails, the Humble to Jazzy hop is the cause. Go back to the host MAVROS of part D and report it.

### 23.3 Fly

1. Do section 20.1, then arm in Position mode (SA down).
2. Flip SB down. PX4 enters Offboard and pairs takes off to `takeoff_height` after the 5 s safety timeout. Flip SB up within 5 s to abort.
3. Go to a point inside the safety box (x, y, z, heading in the estimator frame)
   ```bash
   pairs ros2 service call /uav1/control_manager/goto pairs_msgs/srv/Vec4 "{goal: [1.0, 0.0, 1.0, 0.0]}"
   ```
4. Land
   ```bash
   pairs ros2 service call /uav1/uav_manager/land std_srvs/srv/Trigger "{}"
   ```
5. Take over at any time. SB up returns to Position mode. SA to Altitude if the vision is suspect. SF kills.

| PX4 parameter | Value | Meaning |
|---|---|---|
| `COM_OF_LOSS_T` | 1 s (default) | time without setpoints before an offboard loss |
| `COM_OBL_RC_ACT` | 0, Position (default) | action on offboard loss with the RC present |

---

## 24 After a flight

- Press Ctrl-C once in the UC-SLAM window and wait up to a minute. It saves `f_ucslam.txt`, `kf_ucslam.txt` and the settings in `~/ucslam_out`. Bags are in `~/ucslam_bags`.
- Get the PX4 log with **Analyze Tools, Log Download** (faster over TCP than over the SiK radio), or read the SD card.
- Copy the runs to the laptop.

```bash
D=~/uav_runs/$(date +%F)
mkdir -p $D && rsync -a uav:ucslam_out uav:ucslam_bags $D/
```

- Battery out. Let the motors, the Jetson and the battery cool.

## 25 Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| QGroundControl does not connect on USB | ModemManager, or not in `dialout` | section 2, then log out and in |
| no channels on the Radio page | bind failed, SBUS wires swapped | section 5.1 on battery power |
| will not arm, no reason shown | safety switch | hold it 1 s |
| will not arm, compass or GPS error | section 4 not applied | `SYS_HAS_MAG` 0, `EKF2_GPS_CTRL` 0, reboot |
| motors beep but do not spin | no ESC calibration | section 7.2 |
| one motor turns the wrong way | motor wires | swap two of the three |
| jumping LIDAR readings, I2C errors | no capacitor, weak 5 V | 680 uF, then a separate BEC |
| Altitude mode pumps | noisy range | `listener distance_sensor` on the ground and in the hand |
| no IMU from the D455 | JetPack 6 kernel without HID drivers | RSUSB build, section 12.1 |
| `frames` grows slower than 30 per second | DDS drops images | `rmem_max` (section 11), `image_qos_reliable:=true` |
| status stays at `waiting for IMU initialization` | too little motion, wrong extrinsics | move more, Kalibr (section 12.3) |
| latency negative or above 1 s | camera stamps not on the Jetson clock | do not fly. Check `global_time_enabled` in `ros2 param list /camera/camera` |
| UART silent | wrong device or baud, TX and RX swapped, a console on the port | loopback (15.1), `extras.txt`, `mavlink status` |
| MAVROS topics under `/mavros` | the namespace argument was not applied | check the launch line of 16.1 |
| bridge stays at `hold:` | UC-SLAM not tracking or still settling | `slam_node` status (section 13) |
| `vehicle_visual_odometry` silent | wrong topic or output | section 18.1, `px4_output:=odometry` |
| no Position mode in QGroundControl | vision not fused | section 19.2 |
| no odometry inside the pairs container | Humble to Jazzy hop | section 23.2 |

Buzzer and LED patterns are in the PX4 tune list (section 27).

## 26 Appendix, mono mode with the depth prior

Stereo flight does not use the depth network. Mono mode (color camera with the learned depth prior) is the research mode. The full procedure with every check is in the old Jetson guide, `git show 7574281:runJetson.md`, sections 7 to 10 and 11.2.

| Step | Where | Command | Pass |
|---|---|---|---|
| venv and weights | Jetson | `scripts/jetson/setup_jetson.sh --steps venv,model,verify` | 0 failed, torch 2.11.0 with CUDA |
| ONNX | desktop | `HF_HUB_OFFLINE=1 uv run --frozen --with onnx==1.23.2 python scripts/jetson/export_depth_onnx.py --width 848 --height 480 --out ~/ucslam_engines/da2b_518x910.onnx`, then copy the `.onnx` and `.onnx.json` to the Jetson | input (1, 3, 518, 910) |
| engine | Jetson in MAXN | `scripts/jetson/build_trt_engine.sh ~/ucslam_engines/da2b_518x910.onnx ~/ucslam_engines/da2b_518x910_fp16n.engine` | TensorRT 10.3.0. Never `--plain-fp16`, it failed parity |
| parity | Jetson | `scripts/jetson/depth_parity.py` on 60 D455 frames | p99 of abs(d log z) at most 0.02 |
| mono settings | Jetson | `make_d455_settings.py --bag <calib bag> --which mono --imu-rate 200` | `configs/d455/d455_mono_inertial.yaml` |
| depth constants | Jetson | `fit_depth_constants.py --bags <bags> --fit <2 bags> --backend trt-fp16 --engine <engine> --settings configs/d455/d455_mono_inertial.yaml`, three rooms or more | held-out "inside 1 sigma" near 0.68 |
| mono file with constants | Jetson | `make_d455_settings.py --bag <bag> --which mono --imu-rate 200 --constants configs/d455/d455color_depth_constants.yaml` | `UCSLAM.PriorNet: 1` |
| bench | Jetson | `ucslam_d455.launch.py mode:=mono` | `depth_pushed` close to `depth_requests`, `depth_refused` 0 |

Mono mode settles after 76 s of map time (stereo after 16 s). Fly it with `px4:=false` (record only) until it is proven. The weights (372 MB, `depth-anything/Depth-Anything-V2-Metric-Indoor-Base-hf`) download in the `model` step. Offline, copy `~/.cache/huggingface/hub/models--depth-anything--Depth-Anything-V2-Metric-Indoor-Base-hf` from the desktop.

## 27 Sources

- PX4. [X500 V2 with Pixhawk 6C](https://docs.px4.io/main/en/frames_multicopter/holybro_x500v2_pixhawk6c.html), [Pixhawk 6C and its serial ports](https://docs.px4.io/main/en/flight_controller/pixhawk6c.html), [radio setup](https://docs.px4.io/main/en/config/radio.html), [arming](https://docs.px4.io/main/en/advanced_config/prearm_arm_disarm.html), [safety](https://docs.px4.io/main/en/config/safety), [actuators](https://docs.px4.io/main/en/config/actuators.html), [ESC calibration](https://docs.px4.io/main/en/advanced_config/esc_calibration.html), [LIDAR-Lite](https://docs.px4.io/main/en/sensor/lidar_lite.html), [rangefinders](https://docs.px4.io/main/en/sensor/rangefinders.html), [SiK radio](https://docs.px4.io/main/en/telemetry/sik_radio.html), [external position estimation](https://docs.px4.io/main/en/ros/external_position_estimation.html), [offboard control](https://docs.px4.io/main/en/ros/offboard_control.html), [tunes](https://docs.px4.io/main/en/getting_started/tunes), EKF2 parameter files [v1.15.4](https://github.com/PX4/PX4-Autopilot/blob/v1.15.4/src/modules/ekf2/module.yaml) and [v1.16.0](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/ekf2/params_external_vision.yaml).
- Hardware. [Holybro X500 V2 kit](https://docs.holybro.com/drone-development-kit/px4-development-kit-x500v2), [Garmin LIDAR-Lite v3 manual](https://static.garmin.com/pumac/LIDAR_Lite_v3_Operation_Manual_and_Technical_Specifications.pdf), [R81 setup, CTU MRS](https://ctu-mrs.github.io/docs/hardware/radios/r81_receiver_setup/), [EdgeTX internal RF](https://manual.edgetx.org/color-radios/model-settings/model-setup/internal-external-rf), [QGroundControl install](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html).
- Jetson and camera. [Orin power modes, Jetson Linux r36.4.3](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html), [librealsense on Jetson](https://github.com/realsenseai/librealsense/blob/master/doc/installation_jetson.md), [Orin UART on JetPack 6, NVIDIA forum 299825](https://forums.developer.nvidia.com/t/orin-nano-jetpack-6-0-uart1-issue/299825), [MAVROS px4.launch](https://github.com/mavlink/mavros/blob/ros2/mavros/launch/px4.launch).
- pairs. [pairs_uav_system](https://github.com/pairs-lab/pairs_uav_system), [pairs_uav_core](https://github.com/pairs-lab/pairs_uav_core), [pairs_uav_px4_api](https://github.com/pairs-lab/pairs_uav_px4_api), [pairs_uav_state_estimators](https://github.com/pairs-lab/pairs_uav_state_estimators), [pairs_multirotor_simulator](https://github.com/pairs-lab/pairs_multirotor_simulator).
