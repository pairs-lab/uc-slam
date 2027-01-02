# UC-SLAM on the X500 UAV, from parts to VIO flight

Holybro X500 V2 with a Pixhawk 6X, a Jetson Orin NX, a RealSense D455 and a Garmin LIDAR-Lite v3. It flies indoors without GPS. UC-SLAM gives the position (stereo-inertial VIO) and PX4 fuses it. The TX16S with the R81 receiver is the safety pilot's link. The laptop works with the Jetson over Wi-Fi. [pairs_uav_system](https://github.com/pairs-lab/pairs_uav_system) adds autonomous flight at the end.

**Status.** Part A has run on this vehicle up to arming with the props off (PX4 1.18, December 2026). The first hover and parts B to E have not. Each step ends with a **Check**. Do not go on until it passes.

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

No GPS is used. The GPS module stays plugged in only for its buzzer and LED.

### 0.2 Data flow

```text
D455 IR stereo + IMU -> slam_node -> px4_bridge -> /uav1/mavros/odometry/out -> PX4 EKF2
PX4 EKF2 = IMU + vision (x, y, yaw) + LIDAR (height)
  part D  PX4 Position mode, flown on the RC
  part E  /uav1/mavros/odometry/in -> pairs passthrough estimator -> pairs control -> PX4 Offboard
  23.6    OptiTrack -> vrpn_mocap -> mocap_bridge -> /uav1/mavros/odometry/out, in place of UC-SLAM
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
| Airframe steps | run on this vehicle up to arming with the props off. The first hover is open |
| Switches, Land, kill, signal loss (section 5) | flown in the PX4 1.18 simulator with the same settings. The TX16S as a USB joystick works with QGroundControl 5.1.5, sticks and the five switch buttons checked, not flown yet |
| UC-SLAM on the Jetson | runs on the Orin with the live D455 at 30 images per second, vehicle still. In motion only with a recording |
| Stereo-inertial tracking | EuRoC replays on the desktop. The Kalibr recordings of this D455, replayed on the laptop and on the Jetson, 0.2 cm error near the board. The walk of section 13 is open |
| Bridge, MAVROS, PX4 | unit tests and replays, the `odometry` output included. Never with MAVROS or PX4 |
| PX4 parameters and defaults | read in the source of 1.15.4, 1.16.0 and 1.18.0. Not tried on a vehicle |
| pairs_uav_system on the Jetson | not tried. It needs the crash fix of section 21 |
| Configs of section 22, paths of section 23.4 | flown in the pairs simulator on the laptop, without PX4 and without UC-SLAM. The paths also fly on PX4 alone in the PX4 1.18 simulator (section 23.5) |
| OptiTrack bridge and recorder (section 23.6) | in the `ucslam:humble` container with a fake 120 Hz VRPN stream and fake D455 streams. The holds, the Y-up turn and the bag work. Never with Motive, a D455 or PX4 |
| Rate and latency | earlier desktop tests only. 17 to 18.5 Hz from a 20 Hz camera, latency p50 106 ms on a loaded machine. PX4 asks for 30 to 50 Hz |

---

## 1 Parts and wiring

| Part | Connects to | Note |
|---|---|---|
| X500 V2 frame, 4x 2216 KV920 motor, 4x BLHeli_S 20A ESC, 1045 props | ESC signals to pins 1 to 4 of the PWM board, its `PWM IN` cable to `I/O PWM OUT` | white signal wire up. `FMU PWM OUT` works too and is needed for DShot (section 3) |
| Pixhawk 6X | centre of the top plate | arrow forward |
| PM02D power module | battery, `POWER1` | 5 V and battery readings. The 6X needs a digital (I2C) module. The analog PM02 of the 6C gives no readings |
| GPS module of the kit | `GPS1` | buzzer and LED only. PX4 ignores its GPS and compass (section 4) |
| RadioMaster R81 | `RC` (SBUS) | black GND, red 5 V, yellow signal |
| SiK radio pair | air side on `TELEM1`, ground side on the laptop USB | same band (433 or 915 MHz), shipped paired |
| Garmin LIDAR-Lite v3 | `I2C`, 5 V from a BEC | 680 uF capacitor, section 8 |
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

Laptop and Pixhawk only, no Jetson. **Props stay off until section 9.** "USB" is a USB-C cable from the laptop to the USB-C port of the Pixhawk.

| Step | Laptop to Pixhawk | Battery |
|---|---|---|
| firmware, airframe, sensors (3, 4) | USB | out |
| binding the R81 (5.2) | not needed | in |
| radio calibration and modes (5.3 to 5.5) | USB or SiK radio | in |
| motor test (7.1) | USB or SiK radio | in |
| ESC calibration (7.2) | USB | out, then in when QGroundControl asks |
| LIDAR (8) | USB or SiK radio | in, it feeds the BEC |
| flying (9) | SiK radio, cable removed | in |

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

1. Connect the laptop to the Pixhawk with the USB-C cable, battery out.
2. **Vehicle Setup, Firmware.** Unplug and replug the USB while the page is open. Pick **PX4 Pro**, stable release.
3. **Vehicle Setup, Airframe.** Pick **Quadrotor x, Holybro X500 V2** (`SYS_AUTOSTART` 4019). Apply and restart.
4. **Vehicle Setup, Actuators.** Give the four motors their outputs. The tab is **PWM AUX** for the `FMU PWM OUT` pins and **PWM MAIN** for `I/O PWM OUT`. Set outputs 1 to 4 to Motor 1 to Motor 4 and leave the other tab without motors. PX4 1.16 and newer set no outputs for this airframe. PX4 1.15 sets them on PWM MAIN.

Choices on the first QGroundControl screens are PX4, Multi-Rotor and metric units.

**Check.** The Summary page shows the firmware version. Write it down, because some defaults depend on it. This guide was checked against 1.15.4, 1.16.0 and 1.18.0 (the newest stable release in December 2026). The Actuators page shows four motors in an X, each with an output.

## 4 No GPS, no compass, sensor calibration

Set in **Vehicle Setup, Parameters**, then reboot.

| Parameter | Value | Why |
|---|---|---|
| `EKF2_GPS_CTRL` | 0, all boxes empty | no GPS fusion |
| `SYS_HAS_MAG` | 0 | arming needs no compass |
| `EKF2_MAG_TYPE` | 5 (None) | no compass fusion. Steel indoors bends the field. Heading comes from vision in part D |
| `COM_ARM_WO_GPS` | 1 (allow, with warning) | arming without GPS allowed. It is the default, check it |
| `CBRK_IO_SAFETY` | 22027 | the default, check it. The safety switch on the GPS module is off and you never press it. 0 turns it on |

QGroundControl shows `EKF2_GPS_CTRL` with tick boxes and saves only the boxes. A 0 typed in the field is ignored. Untick every box, then Save, or type `param set EKF2_GPS_CTRL 0` in **Analyze Tools, MAVLink Console**. PX4 1.18 also has `EKF2_SENS_EN`. Leave it at 8191, because vision and the LIDAR need it later.

Then **Vehicle Setup, Sensors**, with the vehicle off the ground and still.

| Step | What you do |
|---|---|
| Accelerometer | six positions, hold each still until it turns green. Not the quick calibration. It ends with "calibration done: accel". The scales stay at 1.0 when the sensor is within 1 %, which is normal |
| Gyroscope | keep it still |
| Level horizon | set it level, press OK |

Skip the compass.

**Check.** The three are green. After a reboot there is no compass or GPS preflight error. Until part D the heading has no reference and drifts slowly. Stabilized and Altitude modes do not need it.

## 5 Radio

The TX16S is the transmitter in your hands. The R81 is the receiver on the vehicle and speaks FrSky D8, which carries 8 channels. Set up the radio, bind the two, then calibrate in QGroundControl.

### 5.1 TX16S settings and the X500 model

The names are those of EdgeTX, the software of the radio. Turn the roller to move and press it to select, or touch the screen. **RTN** goes back, the **PAGE** keys change the tab. "Hold" is a long press.

Once per radio

| Step | Where | Set |
|---|---|---|
| 1 | hold **SYS** (Radio Setup) | stick mode 2, throttle on the left |
| 2 | press **SYS**, tab **Hardware** | internal RF type **Multi**. If it shows **CRSF**, the radio is the ELRS version. It cannot bind the R81 and needs an ELRS receiver |
| 3 | same tab | ADC filter off, as for every model with a flight controller |
| 4 | same tab, **Calibration** | follow the screen. Move the sticks left to right and up to down, not in circles |

The model

| Step | Where | Set |
|---|---|---|
| 5 | hold **MDL**, **New Model**, **Blank Model** | double tap the new model and choose **Select model** |
| 6 | press **MDL**, tab **Model Setup** | model name `X500` |
| 7 | Model Setup, **Internal RF** | mode **Multi**, protocol **FrSky**, sub-protocol **D8** (the radio then shows FrSky D). Not FrSkyX2, FrSkyL or FrSkyRX. Set channels CH1 to CH8, a free receiver number. If there is a Failsafe field, set **Receiver** |
| 8 | Model Setup, **Trims** | reset them to zero and never use them. PX4 does the trimming |
| 9 | Model Setup, **Pre-start checks** | throttle state on, and SA, SB, SD and SF in the up position. The radio then warns you when a switch is wrong |
| 10 | tab **Mixes**, **+** | one line each for CH5, CH6 and CH7 as below, weight 100 |
| 11 | tab **Mixes**, CH5, add a second line below SA | source **MAX**, weight **-60**, switch **SD down**, multiplex **Replace**. This is the Land switch |

| Channel | Source | Use | PX4 parameter (section 5.4) |
|---|---|---|---|
| CH1 to CH4 | the sticks, already in a blank model | roll, pitch, throttle, yaw | found by the calibration |
| CH5 | SA, 3 positions, and SD down | flight mode, Land | `RC_MAP_FLTMODE` 5 |
| CH6 | SF, 2 positions | kill switch, down stops the motors | `RC_MAP_KILL_SW` 6 |
| CH7 | SB, 3 positions | offboard switch for part E, only down is on | `RC_MAP_OFFB_SW` 7 |
| CH8 | free | spare | |

**Check.** Hold **TELE** for the channel monitor. Each stick moves one of CH1 to CH4 over the whole range. SA gives -100, 0 and 100 on CH5, and SD down gives -60 at every position of SA. SF and SB give 100 on CH6 and CH7 only when they are down.

### 5.2 Bind the R81

1. Props off, battery out, R81 in the `RC` port (section 1), TX16S on with the X500 model.
2. Hold the button on the R81 and plug the battery in. The LED turns solid red (bind mode). Bind on battery power, the USB 5 V rail is weak.
3. On the TX16S, **Model Setup, Internal RF, Bind**. The receiver LED blinks and the radio beeps.
4. Press **Bind** again to leave the bind mode. Battery out and in.

If it does not bind, change **RF freq. fine tune** on the Internal RF page in steps of 40 and try again.

**Check.** The Internal RF page shows an RSSI above 0 and the R81 LED stays on. RSSI is 0 while **Bind** is on, which is normal. If RSSI is already above 0, the two are bound and you do not need to bind again. In QGroundControl, **Vehicle Setup, Radio** shows bars that move with the sticks.

### 5.3 Calibration in QGroundControl

**Vehicle Setup, Radio.** Pick mode 2 and press Calibrate. Follow the screen, and at the end move SA, SB and SF through all their positions.

**Check.** Each stick moves the right bar over its whole range. Throttle low is at the bottom. QGroundControl lists 18 channels, because SBUS always carries 18. Only CH1 to CH8 come from the TX16S. CH16 rises when the link comes up, the others stay fixed.

### 5.4 Flight modes, kill, arming

**Vehicle Setup, Flight Modes.** **Mode Channel** 5, **Emergency Kill switch** 6, **Offboard switch** 7. Leave **Arm switch** Unassigned. On channel 5 it would arm and disarm the motors with SA, also in flight. An arm switch also sets `MAN_ARM_GESTURE` to 0 and PX4 does not set it back, so check that it is 1. PX4 has six mode slots. A 3-position switch reaches slots 1, 4 and 6. The value -60 of SD reaches slot 2.

| Switch | Slot in QGroundControl | Mode | Needs |
|---|---|---|---|
| SA up | Flight Mode 1 | Stabilized | nothing. The pilot holds everything |
| SA middle | Flight Mode 4 | Altitude | a height estimate (LIDAR, section 8) |
| SA down | Flight Mode 6 | Position | a position estimate (vision, part D) |
| SD down | Flight Mode 2 | Land | a position estimate (vision, part D). Refused before that |

- Arm with throttle down and yaw right, held for 1 s. Disarm with throttle down and yaw left.
- SF down stops the motors at once. Flipped back within 5 s the motors restart. After that the vehicle disarms. "Flight termination active" means that SF is still down.
- Set `COM_RC_IN_MODE` to 0 (RC only). Then a joystick in QGroundControl (section 5.7) can never control the real vehicle.

**Check.** Props off. Flip SA and see the mode change in QGroundControl. Flip SF and see the kill state. Find SF without looking. Offboard on SB is refused until part E, which is expected.

### 5.5 Signal loss test

The R81 reports a lost link to PX4 over SBUS. Nothing has to be set. `RC_MAP_FAILSAFE` stays unassigned and `RC_FAILS_THR` stays 0.

Props off, disarmed. Switch the TX16S off, then on again.

**Check.** QGroundControl says "Manual control lost", then "Manual control regained". If it does not, do not fly.

| After a loss in flight | PX4 |
|---|---|
| 0.5 s (`COM_RC_LOSS_T`) | reports the loss |
| then at once | lands (`NAV_RCL_ACT`, section 6). Also in Offboard. Without a position it comes straight down and drifts |

PX4 waits 5 s (`COM_FAIL_ACT_T`) only when Hold mode is available. Hold needs a global position, so this vehicle never waits.

### 5.6 What the sticks and switches do

Mode 2. Left and right are seen from the vehicle, so stand behind it.

| Stick | Move | Control | The vehicle |
|---|---|---|---|
| left | up, down | throttle | climbs, descends |
| left | left, right | yaw | turns its nose |
| right | forward, back | pitch | moves forward, back |
| right | left, right | roll | moves left, right |

| Mode | Left stick up and down | Right stick released |
|---|---|---|
| Stabilized | motor power. The hover point is near the middle | level, but drifts |
| Altitude | climb speed. The middle holds the height | level, but drifts |
| Position | as in Altitude | stops and holds its place |

The left stick stays where you leave it, the right one springs back. Before you switch from Stabilized to Altitude in the air, keep the left stick near the middle.

| Emergency | Do | Works |
|---|---|---|
| it drifts or turns the wrong way | right stick against it, then land | always |
| the autopilot or Offboard does something strange | SB up, SA middle (Altitude), then land by stick | always |
| land by itself | **SD down**. SD up gives you the control back | from part D |
| danger for people | **SF down**. The motors stop and it falls | always |
| the radio is lost | nothing. PX4 lands | always |

Do not assign Return or Loiter to a switch. Both need a global position, and Return would first climb to 30 m (`RTL_RETURN_ALT`). SC, SE, SG and SH stay free. Few switches are easier to find in an emergency.

### 5.7 Practise in the simulator

PX4 1.18 with a simulated X500 in Gazebo on the laptop. You fly it with the real TX16S over USB. The arming, the sticks and the modes are the same.

**Unplug the Pixhawk first.** Never connect the real vehicle while you practise.

**On the TX16S, once.** Hold the X500 model, **Duplicate model**, select the copy and name it `SIM`.

| Where | Set |
|---|---|
| Model Setup, Internal RF | mode **OFF**, so it cannot reach the real vehicle |
| Mixes, CH3 and CH5 | move the throttle line from CH3 to CH5 (source **Thr**, weight 100) and leave CH3 empty. Over USB the radio is a game pad, and CH3 would be a trigger with half the range |
| Mixes, CH6 to CH8 | delete the lines, so the calibration cannot take a switch for a stick |
| Mixes, one line each in CH9, CH10, CH12, CH13 and CH15 | source **MAX**, weight 100, switch **SA up**, **SA middle**, **SD down**, **SF down** and **SA down**. They become joystick buttons |
| Mixes, CH11, CH14 and CH16 | empty. QGroundControl cannot see CH11 and CH14, and a line on CH16 is a button that is always pressed |

**Start the simulator.** The image takes about 3 GB of disk.

```bash
xhost +local:root
docker run --rm -it --name px4_sim --network host --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix px4io/px4-sitl-gazebo:v1.18.0 -i 1
```

A Gazebo window opens with the X500, and QGroundControl connects to it as vehicle 2. `Ctrl+C` stops it.

The camera follows the vehicle, so in flight it seems to stand still. For a still camera add `-e PX4_GZ_NO_FOLLOW=1` before the image name and move the view with the mouse. The path script of section 23.5 sets a still camera by itself.

**Connect the radio, once**

1. Select the `SIM` model, plug the USB cable into the TX16S and choose **USB Joystick (HID)** on its screen.
2. QGroundControl, **Vehicle Configuration, Joystick**. Pick the radio and **Mode 2**, then **Calibrate**. Keep all sticks still in the middle at the first step, because any move there becomes a dead zone. Then move only the stick the picture shows. Afterwards the throttle bar must follow the left stick up and down.
3. **Settings** tab. Leave **Center stick is zero throttle** off. Turn on **Advanced Settings** and turn off **Deadband**.
4. **Buttons** tab. Flip each switch, see which button lights up and give it the action below. The Flight Modes page is not used in the simulator.

| Switch | Button | Action |
|---|---|---|
| SA up | 0 | Stabilized |
| SA middle | 1 | Altitude |
| SA down | 9 | Position |
| SD down | 2 | Land |
| SF down | 3 | Emergency Stop |

QGroundControl sends the sticks to the simulator only while the Joystick page is closed.

If the calibration waits at the throttle step, the throttle is still on CH3.

| Exercise | Until |
|---|---|
| arm, release the corner, disarm (section 9.3) | 10 times without thinking |
| Altitude. Take off, hover at 1 m for 30 s, land | 10 good landings in a row |
| Stabilized, the same | 10 good landings in a row |
| Altitude. Fly a 3 m square, nose away from you | it stays inside your square |
| somebody says "kill" or "land" in the flight | the right switch within 1 s, without looking |
| a path by itself (section 23.5), take over with SA in the middle of it | it hovers and you land it |

The simulator has GPS, so Position and Land always work there. On the real vehicle they need part D. The real hover point and drift also differ.

**After practice.** Turn the joystick off in QGroundControl, unplug the radio, and select the `X500` model again.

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

**Props off. Say it out loud.**

1. **Vehicle Setup, Actuators.** Actuator Testing off, so all sliders are down.
2. Plug the battery in. USB feeds the Pixhawk only, not the motors. Listen to the ESCs.
3. Switch Actuator Testing on and move one slider up slowly. Pull it down before you touch anything. A slider that stays up keeps its motor running.

| Sound at battery in | Meaning |
|---|---|
| nothing | the ESCs have no power. Check the battery plug and the power distribution board |
| three short tones only | the ESCs get no signal. The cable is in the PWM port that has no motors on the Actuators page, a plug is turned, or its pin is Disabled on the Actuators page |
| three short tones, one low, one high | ready |

**Check.** Each motor spins at the position and in the direction of the table in section 1. Wrong position, move the ESC lead. Wrong direction, swap two of the three motor wires. The console equivalent is `actuator_test set -m 1 -v 0.1 -t 2` (motor 1, 10 %, 2 s).

### 7.2 ESC calibration

The kit's BLHeli_S ESCs run PWM and need this once. **Props off.**

1. Battery out, Pixhawk on USB.
2. **Vehicle Setup, Power**, ESC **Calibrate**.
3. Plug the battery in when asked. Wait for the success message, then unplug it.

Never with props on. An ESC that misses the signal runs at full throttle. DShot needs no calibration. Switch to it only after the airframe flies. It works only on the `FMU PWM OUT` pins, so move the cable there, give the motors to PWM AUX 1 to 4, set that group to DShot600 and redo 7.1.

**Check.** All four motors start together at low throttle in the motor test.

## 8 LIDAR-Lite v3 and range height

| LIDAR wire | Pixhawk `I2C` |
|---|---|
| red | 5 V of a separate BEC, not of the port |
| black | GND, shared with the BEC |
| green | SCL |
| blue | SDA |
| orange, yellow | not connected. An open yellow wire selects I2C |

**Solder a 680 uF electrolytic capacitor across 5 V and GND, close to the sensor, with the right polarity.** The laser draws up to 135 mA in bursts. Without it you get I2C errors and jumping readings. The separate 5 V supply is what the PX4 guide asks for. Mount it looking straight down, clear of the legs and the props.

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

**Check.** The device is at `0x62`. Compare `current_distance` with a tape measure at 0.5, 1.0 and 1.5 m. From 1 m up it should be within about 3 cm. Below 1 m the sensor is not linear and can read too high close to the surface. The `z` of `vehicle_local_position` follows too (negative is up). Its zero can differ from the ground by some decimetres, so compare changes, not the value. `dist_bottom` is the height above the ground. With the vehicle still for 2 minutes, `z` should move by less than 5 cm. `xy_valid: False` is normal until vision runs (part D).

## 9 Props on and first hovers

### 9.1 Spin check

Battery out. Fit the props (table of section 1) and tighten the nuts. Battery in, arm, about 20 % throttle in Stabilized for 2 s, disarm.

**Check.** The frame tries to sit still. A violent twitch means a prop or a direction is wrong. Redo 7.1.

### 9.2 Preflight

| Check | Pass |
|---|---|
| props tight and the right way round, frame screws tight | yes |
| battery strapped, leads clear of the props | yes |
| TX16S on, X500 model, throttle down, SA up (Stabilized), SB, SD and SF up | yes |
| QGroundControl "Ready to Fly", no red warning | yes |
| battery voltage matches your meter | yes |
| you reach SF without looking | yes |

### 9.3 Hovers

Practise in the simulator first (section 5.7).

Indoors in a net or a large clear room, or outdoors in open space. Nobody within 5 m.

1. Stand behind the vehicle, facing the same way.
2. Arm in Stabilized. Hold the left stick in the bottom right corner for 1 s, then let it return to the bottom centre. The motors idle. PX4 disarms after about 10 s without takeoff.
3. Move the left stick straight up, smoothly, until the vehicle lifts off near the middle of the stick. Hover at 1 m for 20 s. Lower the stick gently to land, then hold the bottom left corner for 1 s to disarm.
4. Next flight, the same in Altitude mode. Put SA in the middle before arming. Above the middle of the stick it climbs, at the middle it holds the height, below it descends. The height now comes from the LIDAR.
5. Download each log (**Analyze Tools, Log Download**).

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
| `deps` | ROS 2 Humble, MAVROS, the VRPN client of OptiTrack, GeographicLib, RealSense apt driver, dialout. No `apt upgrade`, which can upgrade the L4T packages |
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
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false imu_chip:=bmi085
```

In a second window

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 topic hz /camera/camera/infra1/image_rect_raw
ros2 topic hz /camera/camera/imu
```

**Check.** About 30 Hz and about 200 Hz, and the launch prints `Open profile: stream_type: Accel(0)... FPS: 200` with no `Given value ... is invalid`. That message means the other chip. The IMU topic still shows 200 Hz then, but the accelerometer runs at 100 Hz.

| IMU chip | Units | Accelerometer rates (`rs-enumerate-devices \| grep Accel`) | Launch argument |
|---|---|---|---|
| BMI055 | SKU K83122-100 | 62.5 or 250 Hz | `imu_chip:=bmi055` |
| BMI085 | SKU K83122-110/111, D455f | 100 or 200 Hz, also 400 Hz on newer firmware | `imu_chip:=bmi085` |

The D455 of this vehicle has a BMI085 (checked 2026-12-28), so all commands of this guide use `imu_chip:=bmi085`.

An IMU that stays silent with both chips means the JetPack 6 kernel lacks the HID drivers. Build librealsense with the RSUSB backend.

```bash
sudo apt remove ros-humble-realsense2-camera ros-humble-librealsense2    # stop if apt lists an OpenCV package
git clone https://github.com/realsenseai/librealsense.git ~/librealsense && cd ~/librealsense
git checkout "$(git tag --list '*2.58*' | sort -V | tail -1)"
mkdir -p build && cd build && cmake .. -DFORCE_RSUSB_BACKEND=ON -DBUILD_WITH_CUDA=ON -DCMAKE_BUILD_TYPE=Release
make -j2 && sudo make install && cd .. && sudo ./scripts/setup_udev_rules.sh
mkdir -p ~/rs_ws/src && cd ~/rs_ws/src
git clone -b ros2-master https://github.com/realsenseai/realsense-ros.git
git -C realsense-ros checkout "$(git -C realsense-ros tag --list '*4.58*' | sort -V | tail -1)"
sed -i 's/\r$//' realsense-ros/realsense2_camera_msgs/msg/Metadata.msg      # Windows line end, rosbags cannot read bags with it
cd ~/rs_ws && source /opt/ros/humble/setup.bash && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
cd ~/ucslam && scripts/jetson/setup_jetson.sh --steps ws --no-realsense-apt
```

**Check.** `ros2 pkg prefix realsense2_camera` prints a path under `~/rs_ws/install`. The camera firmware is 5.17.3.10 or newer (`rs-enumerate-devices`).

Then turn off the uvcdynctrl helper of udev. The RSUSB driver reconnects the camera at every start, and uvcdynctrl hangs on it and writes `/var/log/uvcdynctrl-udev.log` until the disk is full (124 GB on 2026-12-28). guvcview keeps working.

```bash
sudo pkill -x uvcdynctrl; sudo truncate -s 0 /var/log/uvcdynctrl-udev.log
sudo ln -s /dev/null /etc/udev/rules.d/80-uvcdynctrl.rules && sudo udevadm control --reload
```

**Firmware update**, if `rs-enumerate-devices -s` shows an older one. Download `d400_series_production_fw_5.17.3.10.zip` (download ID 42256) from the [D400 firmware releases page](https://dev.realsenseai.com/docs/firmware-releases-d400) into `~/rs_fw` and unzip it. Nothing else may use the camera.

```bash
cd ~/rs_fw && rs-fw-update -l                                    # serial number and firmware
rs-fw-update -s <serial> -b backup_<serial>.bin                  # copy of the camera flash, about 2 MB
rs-fw-update -s <serial> -f Signed_Image_UVC_5_17_3_10.bin       # about 1 minute, do not unplug
rs-fw-update -l
```

The tool may end with a segmentation fault after `successfully updated`. The last `rs-fw-update -l` shows 5.17.3.10. The calibration stays, the settings file of 12.2 came out the same before and after.

### 12.2 Stereo settings file

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false record:=true imu_chip:=bmi085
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

The same camera on the laptop gives the same file. If you made it there (`runLaptop.md`, section 8), copy it with `scp ~/ucslam/configs/d455/d455_stereo_inertial.yaml uav:ucslam/configs/d455/` instead.

**Check.** The infra1 image shows no IR dots. The launch turns the emitter off, because the moving dot pattern breaks tracking. Keep `Camera.type: "PinHole"`. `"Rectified"` crashes stereo-inertial ORB-SLAM3.

### 12.3 Kalibr and IMU noise, before flight

`/tf_static` holds factory design values, not a calibration of your unit. Wrong extrinsics break the IMU initialization. [Kalibr](https://github.com/ethz-asl/kalibr) measures the pose of the IR cameras in the IMU frame and the time offset between them.

| Step | Where | Result |
|---|---|---|
| 1 Kalibr in Docker | x86 PC | image `kalibr` |
| 2 Print the AprilGrid | x86 PC, printer | board and `aprilgrid.yaml` |
| 3 Record 90 s in front of the board | Jetson or laptop | ROS 2 bag |
| 4 Copy and convert to ROS 1 | x86 PC | `d455_kalibr.bag` |
| 5 Stereo pair | x86 PC, Kalibr | `d455_kalibr-camchain.yaml` |
| 6 Camera and IMU | x86 PC, Kalibr | `d455_kalibr-camchain-imucam.yaml` |
| 7 Settings file | Jetson | `d455_stereo_inertial.yaml` and `imu_time_offset` |

**1. Kalibr in Docker, on an x86 PC (laptop or desktop).** Kalibr is ROS 1. Its image builds only on x86 (the base image `osrf/ros:noetic-desktop-full` has no arm64), so not on the Jetson. The build takes about 10 min and the image is 8.1 GB, so keep about 12 GB free. The lab laptop has it since 2026-12-30.

```bash
git clone https://github.com/ethz-asl/kalibr.git ~/kalibr && cd ~/kalibr
docker build -t kalibr -f Dockerfile_ros1_20_04 .          # once, about 10 min
# less than 2 GB RAM per core: sed 's/-j$(nproc)/-j8/' Dockerfile_ros1_20_04 | docker build -t kalibr -f - .
mkdir -p ~/kalibr_data && xhost +local:root
docker run -it --rm -e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v ~/kalibr_data:/data kalibr
source devel/setup.bash                                     # inside the container, it starts in /catkin_ws
```

The image ignores a command written after `kalibr`. For one command without a shell use `docker run --rm --entrypoint bash -v ~/kalibr_data:/data kalibr -c 'source /catkin_ws/devel/setup.bash && cd /data && rosrun kalibr ...'`.

**2. AprilGrid.** Take one of these.

| Board | How to get the PDF | Hold at | tagCols, tagRows, tagSize |
|---|---|---|---|
| A0, 6 x 6 tags of 8.8 cm (best) | official Kalibr [target.pdf](https://raw.githubusercontent.com/wiki/ethz-asl/kalibr/target.pdf), 73 x 73 cm, print on A0 | 0.6 to 1.5 m | 6, 6, 0.088 |
| A3, 5 x 7 tags of 4 cm | in the container `rosrun kalibr kalibr_create_target_pdf --type apriltag --nx 5 --ny 7 --tsize 0.04 --tspace 0.3 /data/aprilgrid_a3` writes `aprilgrid_a3.pdf` | 0.4 to 0.7 m | 5, 7, 0.04 |
| A4, 4 x 6 tags of 3.3 cm (works, weakest) | same command with `--nx 4 --ny 6 --tsize 0.033` and `/data/aprilgrid_a4` | 0.3 to 0.5 m | 4, 6, 0.033 |

The Google Drive links on the Kalibr downloads page are dead (404 on 2026-12-29). The `target.pdf` above is the same A0 board, kept in the Kalibr wiki. A 6 x 6 board of 3.5 cm tags is 29 cm wide and does not fit A3 with printer margins. Never print one size on another paper, the printer scales it. A small board leaves the view quickly when you tilt the camera, so the A4 board needs slower motion and gives a weaker camera and IMU result.

Print at 100 % (actual size) on a laser printer. Inkjet black can be almost invisible to the infrared cameras. Glue it flat on a stiff board. Measure one tag edge with a ruler and write it as `tagSize`.

```yaml
# ~/kalibr_data/aprilgrid.yaml, A0 board (A3: 5, 7, 0.04. A4: 4, 6, 0.033)
target_type: 'aprilgrid'
tagCols: 6
tagRows: 6
tagSize: 0.088      # edge of one black tag as measured, m
tagSpacing: 0.3     # gap between two tags divided by tagSize
```

**3. Record, on the Jetson or the laptop.** Props off. Any bright room works, it does not have to be the flight room. Board on a wall in good light, no other AprilTags in view. Use the D455 that flies (serial 311322303539 in `rs-enumerate-devices -s`). The calibration of another unit does not apply.

```bash
# Jetson
source ~/ucslam_ws/ucslam_env.sh
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false record:=true imu_chip:=bmi085 \
  ir_exposure:=8000 ir_gain:=65 initial_reset:=true
# or laptop, D455 moved to a USB 3 port of the laptop, inside the container of runLaptop.md section 4
sed -i 's/\r$//' /opt/ros/humble/share/realsense2_camera_msgs/msg/Metadata.msg      # section 25
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false record:=true imu_chip:=bmi085 view:=true \
  ir_exposure:=8000 ir_gain:=65
```

`ir_exposure` is always 8000. `ir_gain` depends on the light, 65 is the lab with the light on. **Time offset and exposure** below shows how to measure it. The launch must print `infrared exposure 8000 us, gain 65`. On the laptop run `build_ws.sh` once after `git pull`, because an older build ignores both values without a message. `view:=true` opens a window with both IR images and their rates while the bag records. It needs a screen. Without one only the window is missing. For a recording on the Jetson use `jetson_view` of section 14.3 on the laptop instead. `q` closes the window, the camera and the bag go on. Check that the tags are sharp before you start the motion. Hold the camera, or the vehicle, at the distance of the board table above. The board should fill about half of the image.

| Time | Motion |
|---|---|
| 0 to 3 s | still |
| 3 to 30 s | turn, roll, pitch and yaw, each about 30 degrees both ways, two or three times |
| 30 to 60 s | move up and down, left and right, forward and back, 20 to 30 cm |
| 60 to 90 s | all mixed, then still for 3 s |

Move smoothly, keep the whole board in both IR images, no knocks at the start and end. Then Ctrl-C. The launch printed the bag path, `~/ucslam_bags/d455_stereo_<time>`, about 2 GB.

**Check** the newest bag on the machine that recorded it, before you take the board down. It prints about 30.

```bash
ros2 bag info $(ls -td ~/ucslam_bags/d455_* | head -1) | \
  awk '/^Duration/{d=$2+0} /infra1\/image_rect_raw/{split($0,a,"Count: "); print a[2]/d, "images per second"}'
```

Much less than 30 means lost images. The usual cause is a program on another machine that reads the images over the Wi-Fi (section 14.2).

**4. Copy and convert, on the x86 PC.** A laptop recording is already in `~/ucslam_bags`. Run `ucslam_own` while the container runs, so the bag belongs to your user. A Jetson recording is copied first (`hostname -I` on the Jetson shows its address).

```bash
rsync -a --progress jetson@<jetson address>:ucslam_bags/d455_stereo_<time> ~/ucslam_bags/   # Jetson recording only
python3 -m venv ~/rosbags-venv && ~/rosbags-venv/bin/pip install rosbags
~/rosbags-venv/bin/rosbags-convert --src ~/ucslam_bags/d455_stereo_<time> --dst ~/kalibr_data/d455_kalibr.bag \
  --include-topic /camera/camera/infra1/image_rect_raw /camera/camera/infra2/image_rect_raw /camera/camera/imu
```

Checked with rosbags 0.11.11 on a ROS 2 Humble MCAP bag with these three topics. The ROS 1 bag holds `sensor_msgs/Image` and `sensor_msgs/Imu` with the stamps unchanged. If it stops with `Could not parse`, see section 25.

**5. Stereo pair, in the container.** Kalibr writes its files next to the bag.

```bash
cd /data
rosrun kalibr kalibr_calibrate_cameras --bag d455_kalibr.bag --target aprilgrid.yaml \
  --models pinhole-radtan pinhole-radtan \
  --topics /camera/camera/infra1/image_rect_raw /camera/camera/infra2/image_rect_raw \
  --bag-freq 4.0 --dont-show-report
```

**Check** in `d455_kalibr-results-cam.txt` and `d455_kalibr-report-cam.pdf`. The reprojection error is below about 0.5 px. In `d455_kalibr-camchain.yaml` the x of `T_cn_cnm1` of cam1 is about -0.095 m (the baseline).

**6. Camera and IMU, in the container.** The noise values are those of the settings file, measured on 2026-12-31 with the white noise x 3 (**IMU noise** below). Another D455 needs its own.

```yaml
# ~/kalibr_data/imu.yaml, D455 311322303539, configs/d455/d455_imu_allan.yaml with the white noise x 3
rostopic: /camera/camera/imu
update_rate: 200.0
accelerometer_noise_density: 2.593e-03   # m/s^2/sqrt(Hz)
accelerometer_random_walk: 1.909e-05     # m/s^3/sqrt(Hz)
gyroscope_noise_density: 6.654e-04       # rad/s/sqrt(Hz)
gyroscope_random_walk: 1.507e-06         # rad/s^2/sqrt(Hz)
```

```bash
rosrun kalibr kalibr_calibrate_imu_camera --bag d455_kalibr.bag --target aprilgrid.yaml \
  --cam d455_kalibr-camchain.yaml --imu imu.yaml --bag-freq 20.0 --dont-show-report
```

**Check** in `d455_kalibr-results-imucam.txt` and `d455_kalibr-report-imucam.pdf`. The reprojection error is below about 1 px. `timeshift_cam_imu` is a few ms (Kalibr defines t_imu = t_cam + shift). `T_cam_imu` of cam0 is close to the factory value, rotation near identity and translation about (0.030, -0.007, -0.016) m.

**Laptop recording.** The intrinsics, the camera to IMU pose and the time offset hold on the Jetson too. The driver stamps images and IMU samples with the camera clock mapped to the host clock (`global_time` in the frame metadata, checked on the Jetson 2026-12-31).

**Time offset and exposure.** The D455 stamps an infrared image at the end of its exposure, not in the middle (checked 2026-12-31, arrival minus stamp stays 7.6 to 8.0 ms for exposures of 5, 15 and 30 ms). So `timeshift_cam_imu` holds for the exposure of the Kalibr recording only. A longer exposure raises `imu_time_offset` by half the difference, and auto exposure reached 32 ms in a dim room. So fix the exposure at 8000 us, short enough against motion blur, for the Kalibr recording (step 3) and for every later launch (sections 13, 18.3 and 23.6). The gain makes up for the light and does not move the stamp. To measure it, start the camera with auto exposure (the launch of 12.1) in the light of the recording or the flight, and run this in a second window.

```bash
ros2 topic echo --once --full-length /camera/camera/infra1/metadata | grep -o -E '"(actual_exposure|gain_level)":[0-9]+' | \
  awk -F: '/exposure/{e=$2} /gain/{g=$2} END{v=g*e/8000; print (!e ? "no camera" : "ir_exposure:=8000 ir_gain:=" (v>248 ? 248 : v<16 ? 16 : int(v)))}'
```

It prints both launch arguments. The gain is `gain_level` x `actual_exposure` / 8000, from 16 to 248, so the images stay as bright as with auto exposure (mean 67.5 and 66.1 of 255 on the Jetson, 2026-12-31). If it prints 248, the place is too dark, so add light. Only the exposure must be the same in the Kalibr recording and in the flights. The light and the gain may differ, so measure the gain in each room. Measure in the flight room before you record for Kalibr, because 8000 us must be bright enough there. Switch Motive on first. The OptiTrack cameras shine infrared light (850 nm), and the infrared cameras of the D455 can probably see it. Recorded bags keep the exposure of each image (`infra1/metadata`).

**Result for this D455** (311322303539, Jetson, 8000 us, 2027-01-02). `imu_time_offset:=-0.00222`. The two halves of the recording gave -0.00229 and -0.00212. `configs/d455/d455_stereo_inertial.yaml` holds the camera and IMU pose of the same run.

**Camera clock.** Every 71 min 35 s (2^32 us) a 32-bit microsecond clock of the camera rolls over. The image and IMU stamps then go wrong for a few seconds, by up to 48 ms. Once in 12 rollovers of a 15 h recording they stayed wrong for 60 s and fell 2.6 s behind. `initial_reset:=true` resets the camera at the start, which restarts its clocks, so the first rollover comes 71 min later (checked once on the Jetson, 2026-12-31). The reset adds about 7 s to the start. Use it on the Jetson in step 3 and in sections 13, 18.3 and 23.6, and keep each run under 70 min. It is not tested on the laptop.

**7. Settings file, on the Jetson.** `$BAG` is the still bag of 12.2. From the laptop, `ssh uav mkdir -p kalibr && scp ~/kalibr_data/d455_kalibr-camchain-imucam.yaml uav:kalibr/` sends the file instead of the scp below.

```bash
mkdir -p ~/kalibr && scp <user>@<pc>:kalibr_data/d455_kalibr-camchain-imucam.yaml ~/kalibr/
cd ~/ucslam
python3 scripts/jetson/make_d455_settings.py --bag $BAG --which stereo --imu-rate 200 \
  --kalibr ~/kalibr/d455_kalibr-camchain-imucam.yaml --kalibr-cam cam0 \
  --noise-gyro 6.654e-04 --noise-acc 2.593e-03 --gyro-walk 1.507e-06 --acc-walk 1.909e-05
```

It checks the Kalibr file against the stream (topic and 848 x 480) and warns when it differs from the factory values by more than 2 cm or 2 degrees. It prints `imu_time_offset:=<value>`. Pass it to every launch (0.0 without Kalibr). The four noise flags are the measured values of this D455, white noise x 3 against propeller vibration. Without them the script writes the D435i start values. For a D455 without a measurement use `--imu-noise-scale` 2 to 5 instead. Check the factor with the IMU recorded in ladder step 2 (section 20).

**IMU noise, optional.** Better noise values come from an Allan deviation of the still IMU over 15 to 24 h ([Kalibr IMU noise model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model)). Put the camera where nothing touches it and power the Jetson from the wall, not the flight battery. The images run but are not saved (about 8 GB per day). `tmux attach -t imu_allan` shows the window again, Ctrl-C there stops early.

```bash
tmux new -s imu_allan
source ~/ucslam_ws/ucslam_env.sh
timeout -s INT 24h ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false record:=true \
  record_images:=false imu_chip:=bmi085 bag_dir:=~/ucslam_bags/imu_allan
# afterwards, in ~/ucslam
python3 scripts/jetson/imu_allan.py --bag $(ls -d ~/ucslam_bags/imu_allan/d455_stereo_* | tail -1) --out-dir ~/kalibr/allan
```

It skips the first 30 min (warm-up) and prints the bench values in Kalibr `imu.yaml` form and the `make_d455_settings.py` flags (`--noise-gyro`, `--noise-acc`, `--gyro-walk`, `--acc-walk`, white noise x 3 for flight). Done for the flight D455 (311322303539) on 2026-12-31. The values are in `configs/d455/d455_imu_allan.yaml` and in steps 6 and 7.

## 13 Bench test, stereo pass test

Props off, no MAVROS yet. After every boot run `sudo jetson_clocks` first (section 10). Without it the CPU drops to 729 MHz and `track_ms_p90` was 34 ms. The time offset is the one of this D455 at 8000 us. Measure the gain in your light (section 12.3).

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo imu_chip:=bmi085 imu_time_offset:=-0.00222 \
  ir_exposure:=8000 ir_gain:=65 initial_reset:=true
```

In a second window

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 topic echo --once /ucslam/slam_node/status | grep -E 'message|key|value'
ros2 topic hz /ucslam/slam_node/odom
tegrastats
```

Move the camera by hand until the status goes from `waiting for IMU initialization` to `settling` to `tracking`. Walk with it in circles of about 1 m, at 0.3 to 0.5 m/s, with some up and down and some tilt, and point it into the room. Do not stop until settling ends, about 20 s. Do not move it back and forth. It stands still at every turning point, and a stop or a turn on the spot resets the map (`Not enough motion for initializing` in the launch window). Then it starts again.

Take no position before `settling` is false. Until then the IMU refinement can still change the map.

No other computer may read the images during this test (section 14.2). Three walks on 2027-01-02 failed because an image window on the laptop slowed the camera to 8 to 11 images per second.

| Status key | Expected |
|---|---|
| `state` | 2 tracking (3 recently lost, 4 lost) |
| `imu_initialized`, `settling` | true, then false after 15 s of real movement and the IMU refinement that follows |
| `frames` | grows about 30 per second. Slower means lost images, or `dropped_frames` grows because the tracking is too slow |
| `imu_short_frames`, `bad_images`, `imu_fill_skipped` | 0. One short frame at the start of the camera is normal |
| `track_ms_p90` | below 33 ms. With 800 features 31 ms in a recording with motion. With 1250 features 44 ms, and 13 % of the images were skipped |
| `latency_ms_p50`, `latency_ms_p90` | positive, p90 below 200 ms. Write both down for section 17 |

A negative latency, or one above 1 s, means the camera stamps are not on the Jetson clock. Do not connect PX4 then.

**Stereo pass test (gate of part B).** Mark a start point. No board is needed, only a place you can return to exactly. Put tape around the feet of the vehicle (or the base of the camera) on a table or the floor, with a mark for the nose, so it goes back to the same place and heading within about 1 cm. Settle the camera there and read the position. Carry it for 5 minutes (walk, turn, lift), put it back on the mark and read again. Turn slowly in front of plain walls. There a turn of 60 to 100 deg/s lost the tracking (`state` 3) for up to half a second.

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
| RViz | laptop, bench only | section 14.3 |

tmux keys are `Ctrl-b c` for a new window, `Ctrl-b n` for the next one and `Ctrl-b d` to detach.

During flights keep the laptop off the Jetson's ROS domain. Never subscribe to images over the Wi-Fi in flight or during a recording, also not with `jetson_ros`. The camera driver waits for the Wi-Fi. With a link of 3 MB/s the camera dropped from 30 to 8 images per second on the Jetson itself, and the IMU lost samples (2027-01-02).

### 14.3 RViz on the laptop, bench only

Start the launch of section 13 on the Jetson with `publish_points:=true publish_map:=true` added. On the laptop open a shell in the container of `runLaptop.md`, section 4.

```bash
ucslam_sh
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
rviz2 -d /ws/ucslam/ros/ros2/ucslam_ros/rviz/ucslam.rviz
```

Leave the **Video** display empty, its topic stays on the Jetson. Over the lab Wi-Fi a test topic from the Jetson reached the laptop container on 2026-12-31 (Cyclone DDS on both sides). RViz with the real topics is not tried yet. If no topic arrives, the router blocks multicast.

**Check.** The path and the map points follow the camera.

**Helpers on the laptop, once.** The Jetson's `~/.bashrc` already sets domain 42 and Cyclone DDS. The laptop has ROS only in the container, so its `~/.bashrc` gets three commands.

```bash
cat >> ~/.bashrc <<'EOF'
# Jetson over the Wi-Fi, runUAV.md 14.3
jetson() { ssh uav -t tmux new -A -s uav; }
jetson_ros() {
  docker exec -it -e ROS_DOMAIN_ID=42 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ucslam bash -ic '[ $# -gt 0 ] && exec "$@"; exec bash' _ "$@"
}
jetson_view() {
  ssh -XCt uav 'source ~/ucslam_ws/ucslam_env.sh; export ROS_DOMAIN_ID=42; exec ros2 run ucslam_ros d455_view.py --rate 4 --max-width 850 --topics /camera/camera/infra1/image_rect_raw /camera/camera/infra2/image_rect_raw'
}
EOF
source ~/.bashrc
```

`jetson_ros` needs the container. Type `ucslam_up` in one terminal and leave it open. It is gone after a reboot or after `exit`, and then the helper says `No such container: ucslam`.

| Command on the laptop | Does |
|---|---|
| `jetson` | logs in to the Jetson, in tmux |
| `jetson_ros ros2 topic list` | runs one ROS command on the topics of the Jetson. `jetson_ros` alone opens a shell |
| `jetson_view` | shows both infrared images, for the Kalibr recording (section 12.3). The rate above each image must be about 30 Hz. `q` closes the window only |

The container keeps its own domain 43 for everything else. Before a flight run `jetson_ros ros2 daemon stop`, so the laptop leaves the domain of the Jetson.

For `jetson_ros` both machines must be on the same Wi-Fi, Tailscale is not enough for ROS 2. `jetson_view` needs only ssh. The viewer runs on the Jetson and sends its window, 4 pictures per second (2 MB/s, about 0.5 s late), so a slow Wi-Fi cannot slow the camera. A test bag kept all 781 images while it was open (2027-01-02). The line `nvbufsurftransform: Could not get EGL display connection` is harmless.

An older `jetson_view` in `~/.bashrc` starts with `jetson_ros` and reads the full images over the Wi-Fi. Delete it with `sed -i '/^jetson_view() {/,/^}/d' ~/.bashrc` and add the one above.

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

PX4 runs `etc/extras.txt` from the SD card at boot. This is the lab's file (`pairs_uav_deployment`, `miscellaneous/pixhawk_sdcard_config/pixhawk_6x_6c/etc/extras.txt`). On the 6X `/dev/ttyS1` is `TELEM3`. The file starts MAVLink there at 2 Mbit/s and streams odometry, IMU and the LIDAR at 100 Hz for pairs.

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

**Check.** In the MAVLink console, `mavlink status` lists an instance on `/dev/ttyS1` at 2000000 baud. PX4 1.18.0 prints two errors at boot (`dmesg`), `stream UTM_GLOBAL_POSITION on device /dev/ttyS1 not found` and the same for `SERVO_OUTPUT_RAW`. They are harmless. Both are 1 Hz extras, and the servo stream runs at 1 Hz anyway under its 1.18 name `SERVO_OUTPUT_RAW_0` (`mavlink status streams`). Checked on this vehicle on 2026-12-31.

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

Check your PX4 version first. The default of `EKF2_EV_CTRL` changed from 15 (1.15) to 0 (1.16 and newer).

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
| `COM_POS_FS_EPH` | 5 m (default) | accuracy limit of a valid position |
| `EKF2_NOAID_TOUT` | 5 s (default) | PX4 calls the position valid for this long after the last vision sample |
| `COM_POSCTL_NAVL` | 0 (default) | on position loss, Altitude mode with the pilot on the RC. PX4 1.18 always does this and has no such parameter |

**The failsafe comes 5 to 6 s after the vision stops.** Until then Position mode flies on a drifting position. The pilot switches to Altitude at once and does not wait for it. These values come from the PX4 source and are not tested on this vehicle.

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
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo imu_chip:=bmi085 imu_time_offset:=-0.00222 \
  ir_exposure:=8000 ir_gain:=65 initial_reset:=true \
  px4:=true px4_output:=odometry px4_params_file:=$HOME/ucslam_ws/px4_bridge_uav1.yaml \
  base_x:=0.0 base_y:=0.03 base_z:=-0.05 record:=true record_images:=false
```

Put in your own mount and gain. The time offset is the one of this D455 at 8000 us (section 12.3). `px4_output:=odometry` must be on the command line too, because the launch passes its own default (`vision_pose`) to the bridge. Window 3 watches.

```bash
source ~/ucslam_ws/ucslam_env.sh
ros2 topic echo --once /ucslam/px4_bridge/status | grep -E 'message|key|value'
ros2 topic hz /uav1/mavros/odometry/out
```

| Bridge status key | Expected |
|---|---|
| `state` | `waiting for odometry` before the IMU initialization, `hold: status: settling` until UC-SLAM is OK, then `sending` |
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

pairs is the lab's onboard stack, derived from the CTU-MRS UAV system. It flies the vehicle in Offboard. It reads PX4's fused estimate through its `passthrough` estimator and the LIDAR through `garmin_agl`. UC-SLAM, the bridge and the PX4 setup of part D stay the same. **Part E has not been tried.** Start it only after part D flies well, and only with the crash fix of section 21.

## 21 pairs in a container

The pairs ROS 2 branch needs ROS 2 Jazzy (Ubuntu 24.04). The Jetson runs Ubuntu 22.04 with Humble, and the PAIRS apt repository has amd64 packages only (53 for jazzy, 0 for arm64 on 2026-12-19). So pairs runs in a `ros:jazzy` container on the Jetson, and UC-SLAM stays on the host.

| Way | How | Note |
|---|---|---|
| 1, simplest later | publish arm64 jazzy packages to the PAIRS apt repository, `pairs-uav-px4-api` included | then `apt-get install` replaces the build below. The pairs `docker/Dockerfile` does not work yet. It asks for `ros-jazzy-pairs-uav-system-full`, which the repository does not have |
| 2, now | build pairs from source inside the container | below. A long build, it uses the swap of section 10 |
| no | build the ros2 branch on Humble | it targets Jazzy |

On the Jetson

```bash
docker --version || sudo apt install -y docker.io
sudo usermod -aG docker $USER            # log out and in
mkdir -p ~/pairs_ws/src ~/pairs_ws/config
docker run -d --name pairs --restart unless-stopped --net host --ipc host \
  --device "$(readlink -f /dev/pixhawk)":/dev/pixhawk \
  -v ~/pairs_ws:/pairs_ws -v ~/ucslam/scripts/jetson:/ucslam:ro \
  -v ~/.ros/cyclonedds.xml:/root/.ros/cyclonedds.xml:ro \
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
git clone -b ros2 https://github.com/pairs-lab/pairs_mpc_solvers.git            # arm64
cd pairs_uav_core/ros_packages && gitman install
git -C pairs_uav_state_estimators apply /ucslam/pairs_passthrough_race.patch     # crash fix
apt-get install -y libnlopt-dev libnlopt-cxx-dev moreutils                       # arm64
mkdir -p /usr/local/lib/cmake/nlopt && cp /ucslam/pairs_nloptConfig.cmake /usr/local/lib/cmake/nlopt/nloptConfig.cmake   # arm64
cd /pairs_ws
rosdep update && rosdep install --from-paths src --ignore-src -r -y
MAKEFLAGS=-j2 colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
printf '#!/bin/sh\nshift\nexec "$@"\n' > /usr/local/bin/debug_roslaunch && chmod +x /usr/local/bin/debug_roslaunch
```

The last line is needed because `api.launch.py` starts its node through `debug_roslaunch`, a lab tool that no package installs. The launch also needs a real terminal, so do not pipe its output.

The lines marked arm64 give what the PAIRS apt repository has for amd64 only. `pairs_mpc_solvers` comes from source, nlopt and moreutils from Ubuntu, and `pairs_nloptConfig.cmake` lets pairs find Ubuntu's nlopt. rosdep still says it cannot resolve `moreutils`, `nlopt` and `pairs-geographiclib-datasets`. That is fine, the lines above install them. On the Orin NX the build took about 45 min (2026-12-31).

Without `/dev/pixhawk` (section 15.2 not done yet) leave out the `--device` line and build first. After 15.2 keep the build with `docker commit pairs pairs:built`, remove the container with `docker rm -f pairs` and run the same `docker run` with `pairs:built` in place of `ros:jazzy`. The workspace stays in `~/pairs_ws`.

**Do not fly without the crash fix.** Two threads of the pairs core use one pointer of the `passthrough` estimator without a common lock, and the core can crash in the air. Simulated flights under a memory checker, 1 to 3 minutes each

| Build | Crashed |
|---|---|
| as published | 9 of 20 |
| with the fix | 0 of 9 |

UC-SLAM (Humble, host) and pairs (Jazzy, container) meet on one topic, `/uav1/mavros/odometry/out`. Both sides use Cyclone DDS and domain 42. ROS does not support mixing Humble and Jazzy officially. Section 23.2 checks that this topic crosses.

Checked on the Jetson on 2026-12-31 with test messages. Odometry crosses both ways at 30 and 100 Hz, and `ros2 bag record` on the host records the topics of the container. Humble cannot read the node list of Jazzy. So on the host `ros2 node list` misses the pairs nodes, and `ros2 topic info -v` names them `_NODE_NAME_UNKNOWN_`. Python nodes on the host, such as the OptiTrack bridge, may print `invalid data size` from Cyclone DDS when a pairs node starts. Both are harmless.

**Check.** `colcon build` ends without a failed package, and `git -C src/pairs_uav_core/ros_packages/pairs_uav_state_estimators diff --stat` lists `passthrough.cpp`.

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

`world_config.yaml`, the safety box (as the lab's `world_local.yaml`)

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

Measure your room and keep 1 m from every wall and the ceiling.

`local_origin` is the pose of the vehicle when the core starts, with height and tilt. x points where the nose points at that moment, y to its left. **Start the core only when the vehicle stands still on the take-off spot.** If you start it while you carry the vehicle at 1.2 m, the box and every path sit 1.2 m too high.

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
pairs() {
  # 11553 is the ROS 2 daemon port of domain 42. Start the daemon on the host if none runs
  (exec 3<> /dev/tcp/127.0.0.1/11553) 2> /dev/null || (source ~/ucslam_ws/ucslam_env.sh > /dev/null 2>&1; ROS_DOMAIN_ID=42 ros2 daemon start > /dev/null 2>&1)
  docker exec -it pairs bash -lc 'source /opt/ros/jazzy/setup.bash && source /pairs_ws/install/setup.bash && cd /pairs_ws/config && exec "$@"' pairs "$@"
}
```

With `--net host` the host and the container share one ROS 2 daemon per domain. A daemon started in the container (Jazzy) breaks `ros2 topic echo` and `ros2 topic info` on the host with `unknown tag 'rclpy.type_hash.TypeHash'`. A daemon of the host (Humble) serves both, so the helper starts it first. The first call takes about 3.5 s, later calls 0.4 s.

Stop the MAVROS of section 16.1 first. Only one process may own `/dev/pixhawk`, and pairs starts its own MAVROS with the same `/uav1/mavros` names. QGroundControl over TCP 5760 still works.

Start them in this order, each in its own tmux window.

| Window | Command |
|---|---|
| 1 hw_api (starts MAVROS) | `pairs ros2 launch pairs_uav_px4_api api.launch.py` |
| 2 ucslam, on the host | the launch of section 18.3. Then steps 3 and 4 of section 20.1, until the bridge says `sending` and the vehicle stands on the take-off spot, nose towards +x |
| 3 core | `pairs ros2 launch pairs_uav_core core.launch.py platform_config:=x500.yaml world_config:=world_config.yaml custom_config:=custom_config.yaml network_config:=network_config.yaml` |
| 4 autostart | `pairs ros2 launch pairs_uav_autostart automatic_start.launch.py` |
| 5 status | `pairs ros2 run pairs_uav_status status.sh` |

Restart core and autostart whenever the vehicle was carried to a new spot. Keep the autostart `safety_timeout` at its default of 5 s. It is your time to abort a take-off.

### 23.2 Checks with the props off

| Check | Command | Pass |
|---|---|---|
| the UC-SLAM pose crosses into the container | `pairs ros2 topic hz /uav1/mavros/odometry/out` | near 30 Hz, as on the host |
| PX4 still fuses vision | `listener estimator_status_flags` in the MAVLink console | `cs_ev_pos` true |
| PX4 odometry reaches pairs without gaps | `pairs ros2 topic hz /uav1/hw_api/odometry`, 5 minutes with UC-SLAM running | near 100 Hz and `max` below 0.05 s. After a gap of 0.1 s in flight pairs starts its failsafe landing |
| the LIDAR reaches pairs | `pairs ros2 topic echo --once /uav1/hw_api/distance_sensor` | the true height |
| estimator | status window | `passthrough` active, no red line |
| autostart is ready | `pairs ros2 topic echo --once /uav1/automatic_start/can_takeoff` | `true` |
| PX4 survives a dead core | arm, SB down, then Ctrl-C in the core window within 5 s | QGroundControl is back in Position mode after about 1 s. Then SF down |

If the first check fails, the Humble to Jazzy hop is the cause. Go back to the host MAVROS of part D and report it.

### 23.3 Fly

1. Mark the take-off spot on the floor. Start the windows in the order of section 23.1.
2. Wait until `can_takeoff` is `true`. If you arm earlier, autostart disarms and stops. Then restart its window.
3. SA down (Position), arm. **Then move the throttle stick to the middle and keep it there.** If pairs stops, PX4 falls back to Position mode, and there a low stick means descend.
4. SB down, within 15 s after arming. PX4 enters Offboard and pairs takes off to `takeoff_height` after 5 s. SB up within the 5 s aborts.
5. First move, 1 m forward. The goal is x forward, y left, z up and heading, all relative to the vehicle.
   ```bash
   pairs ros2 service call /uav1/control_manager/goto_fcu pairs_msgs/srv/Vec4 "{goal: [1.0, 0.0, 0.0, 0.0]}"
   ```
6. Land
   ```bash
   pairs ros2 service call /uav1/uav_manager/land std_srvs/srv/Trigger "{}"
   ```

Do not use the service `goto` here. It counts from the origin of the SLAM map, not from the take-off spot, so the vehicle can turn and fly to an unexpected place.

| Take over | What happens |
|---|---|
| SB up | Position mode, you fly. SA to Altitude if the vision is suspect |
| move a stick fast | the same, on PX4 1.18 only (`MAN_OVERRIDE_SPD`). Otherwise keep your hands still |
| SF down | motors stop |

After a takeover in the air pairs switches its output off, and SB down does not give it back. Land by hand, then restart autostart.

| PX4 parameter | Value | Meaning |
|---|---|---|
| `COM_OF_LOSS_T` | 1 s (default) | time without setpoints before an offboard loss |
| `COM_OBL_RC_ACT` | 0, Position (default) | action on offboard loss with the RC present |
| `COM_DISARM_PRFLT` | 25 s | PX4 disarms if the vehicle is still on the ground after this time. The default of 10 s is too short, because pairs lifts off 7 s after SB down |

### 23.4 Fly a path

`scripts/jetson/fly_trajectory.py` flies test paths. Each one starts and ends above the take-off spot, so after landing the distance to your mark shows the drift. While the vehicle hovers (section 23.3, step 4)

```bash
pairs python3 /ucslam/fly_trajectory.py circle --dry-run    # length, time and speed only
pairs python3 /ucslam/fly_trajectory.py circle              # asks before it moves
```

| Path | Shape, default size | Length, time | Good for |
|---|---|---|---|
| `line` | 1.5 m forward, 1.5 m back behind the start, home | 6.0 m, 19 s | the first path, scale and drift |
| `circle` | 3 m across | 12.4 m, 35 s | steady motion to all sides |
| `square` | 3 x 3 m, rounded corners | 14.4 m, 41 s | straight lines and turns, scale per axis |
| `infinity` | lying 8, 3 m wide and 1.5 m deep | 9.1 m, 25 s | changing acceleration, crosses its own path |
| `helix` | circle, one turn 0.5 m up and one down | 21.9 m, 58 s | height from the LIDAR against the SLAM map |
| `lawnmower` | 4 lanes over 3 x 3 m | 19.7 m, 55 s | covering and mapping an area |

Fly them in this order. Then repeat with `--heading center` (nose to the middle), then `--heading path` (nose along the path). Turning is the hard part for the SLAM. Only then raise the speed.

| Option | Default | Meaning |
|---|---|---|
| `--size` | 3.0 | side of the square that holds the shape, m. The vehicle is 0.75 m wide and needs 1 m to every wall, so 3 m needs a room of about 6 x 6 m. In a free area of 3 x 3 m use 1.0 |
| `--height` | 1.0 | m above the take-off spot |
| `--speed` | 0.4 | m/s. It slows down in bends by itself |
| `--laps` | 1 | |
| `--plot FILE` | | draws the path, works on the laptop without ROS |

The script refuses a path outside the safety box, a `local_origin` that is not on the floor, and a flight while the bridge is not `sending`. Ctrl-C makes the vehicle hover. If UC-SLAM is lost it also hovers, but on a drifting position. **Take over at once, SB up and SA to Altitude.** From the lost pose to standstill it needs about 2.5 s and 0.6 m.

### 23.5 In the simulator first

Fly every new path in both simulators on the laptop. Neither checks UC-SLAM.

**PX4 simulator.** PX4 flies the path alone, and your TX16S takes over as in a real flight. Start the simulator of section 5.7 with the joystick on, then in a second terminal

```bash
python3 ~/ucslam/scripts/jetson/fly_px4_sim.py circle    # or infinity, line, square, helix, lawnmower
```

1. SA down (Position). Wait for "Arm now".
2. Arm with the left stick down and right, then let go.
3. 2 s later it climbs to 1 m, flies the path and lands on the take-off spot. In the climb move the left stick slowly to the middle, in about 3 s, so a takeover holds the height.

| You | What happens |
|---|---|
| SA to the middle | Altitude, you fly. The script stops |
| a fast stick move | Position, you fly (`MAN_OVERRIDE_SPD`). So move the sticks slowly while it flies |
| SD down | Land |
| SF down | motors stop |
| Ctrl-C | it hovers in Hold |

The options of section 23.4 work here too, and `--log FILE` saves the planned and the flown path. Keep QGroundControl off the Joystick page, because without the sticks PX4 flies home and lands. The script talks only to the simulator and refuses the real vehicle.

**Gazebo window.** The script stops the moving camera and sets it behind the take-off spot. It draws a 1 m grid and the path as orange dots, so you see the vehicle fly along them. It reaches Gazebo with `docker exec px4_sim gz`. For another container name give `--gz "docker exec NAME gz"`, and `--gz ""` leaves the window as it is. If the view fails, the script says why in one line and flies anyway. For the moving camera again, right-click the vehicle and choose **Follow Options, Follow**.

**Check.** It ends with "landed and disarmed" and "back in Position". In the tests all six paths stayed within 0.13 m of the path and landed within 0.1 m of the take-off spot.

**pairs simulator.** It checks the path, the safety box and your commands, not PX4. The folder `~/pairs_ws/config` on the laptop holds the files of section 22.

```bash
docker run -it --name pairs_sim -v ~/pairs_ws/config:/config -v ~/ucslam/scripts/jetson:/ucslam:ro \
  -e UAV_NAME=uav1 -e UAV_TYPE=x500 -e RUN_TYPE=simulation -e USE_SIM_TIME=true ros:jazzy-ros-base bash
```

Inside the container, once. It needs about 3 GB of disk.

```bash
apt-get update && apt-get install -y curl gnupg
curl -fsSL https://thanhnguyencanh.github.io/apt/KEY.gpg | gpg --dearmor -o /usr/share/keyrings/pairs.gpg
echo "deb [signed-by=/usr/share/keyrings/pairs.gpg] https://thanhnguyencanh.github.io/apt jazzy main" > /etc/apt/sources.list.d/pairs.list
apt-get update && apt-get install -y ros-jazzy-pairs-uav-core
```

Then start the vehicle, let it take off and fly a path

```bash
source /opt/ros/jazzy/setup.bash && cd /config
tmux new -d -s sim 'ros2 launch pairs_multirotor_simulator multirotor_simulator.launch.py'
tmux neww -t sim 'ros2 launch pairs_multirotor_simulator hw_api.launch.py'
tmux neww -t sim 'ros2 launch pairs_uav_core core.launch.py platform_config:=/opt/ros/jazzy/share/pairs_multirotor_simulator/config/pairs_uav_system/x500.yaml world_config:=world_config.yaml custom_config:=custom_config.yaml network_config:=network_config.yaml'
tmux neww -t sim 'ros2 launch pairs_uav_autostart automatic_start.launch.py'
sleep 15
ros2 service call /uav1/hw_api/arming std_srvs/srv/SetBool "{data: true}"; sleep 1
ros2 service call /uav1/hw_api/offboard std_srvs/srv/Trigger "{}"; sleep 15
python3 /ucslam/fly_trajectory.py circle --no-vio
```

`tmux attach -t sim` shows the windows and `tmux kill-session -t sim` stops them. Come back later with `docker start -ai pairs_sim`. The apt package does not have the crash fix of section 21, so the simulated vehicle can fall once in a while. Then start the session again.

**Check.** The script ends with "path done, the vehicle hovers above the take-off spot".

### 23.6 OptiTrack flights and recording

In the real test OptiTrack gives PX4 the position and UC-SLAM stays off. Each flight is one bag on the Jetson with the D455 images and IMU, the OptiTrack pose and the PX4 topics. UC-SLAM and the baselines run later on the same bags, with the OptiTrack pose as ground truth. Fly each path in the simulators of section 23.5 first.

```text
Motive, VRPN port 3883 -> vrpn_mocap -> mocap_bridge.py -> /uav1/mavros/odometry/out -> PX4 EKF2
D455 color + IR pair + IMU, OptiTrack pose, MAVROS topics -> one bag per flight in ~/ucslam_bags
```

**Do not start UC-SLAM or its bridge (section 18.3) in these flights.** Both bridges write `/uav1/mavros/odometry/out`. The PX4 parameters of section 17 stay as they are.

**Motive.** The lab has OptiTrack PrimeX 13 cameras over a volume of 3.5 x 6 x 2 m (length, width, height).

| Step | What to do |
|---|---|
| Calibration | wand, then the ground plane at the centre of the volume with its X along the 3.5 m side |
| Markers | 4 to 6 on top of the frame, in a pattern without symmetry, away from the props. Motive must show no other marker on the vehicle. Cover shiny parts with matte tape |
| Rigid body | the vehicle level on the take-off spot with its nose along +X. Select its markers, create a rigid body and name it `x500`. Its axes are then x forward, y left, z up |
| Streaming | VRPN on, port 3883, Up Axis Z. Local Interface is the network of the Jetson, not loopback. Allow Motive in the Windows firewall |
| Network | the Motive PC on a cable to the router of section 14.1 |

**Jetson, once.**

```bash
sudo apt install ros-humble-vrpn-mocap
cd ~/ucslam && git pull && scripts/jetson/setup_jetson.sh --steps ws
python3 scripts/jetson/mocap_bridge.py --test
```

**Check.** The test ends with `15/15 PASS`. The `ws` step installs the `dataset` mode of the launch.

**Windows.** Those of section 23.1, with three host windows for OptiTrack in place of UC-SLAM. Source `~/ucslam_ws/ucslam_env.sh` in each host window first.

| Window | Command |
|---|---|
| 1 hw_api | as in section 23.1 |
| 2 VRPN client | `ros2 launch vrpn_mocap client.launch.yaml server:=<motive-ip> port:=3883` |
| 3 OptiTrack bridge | `python3 ~/ucslam/scripts/jetson/mocap_bridge.py` |
| 4 recorder, one run per flight | `ros2 launch ucslam_ros ucslam_d455.launch.py mode:=dataset imu_chip:=bmi085 ir_exposure:=8000 ir_gain:=65 initial_reset:=true bag_name:=line` |
| 5 to 7 core, autostart, status | as in section 23.1. Start the core when the bridge says `sending` and the vehicle stands on the take-off spot |

`ros2 topic list | grep vrpn` shows the topic of the rigid body. If it is not `/vrpn_mocap/x500/pose`, give the right one to the bridge (`--topic`) and to the recorder (`mocap_topic:=`). Measure `ir_gain` in the flight volume first, with Motive on (section 12.3), and look at the infrared images for flicker. Read the bridge with `ros2 topic echo --once /mocap_bridge/status | grep -E 'key|value'`.

| Bridge status key | Expected |
|---|---|
| `state` | `settling` for 0.5 s, then `sending` |
| `rate_in_hz` | the frame rate of Motive, steady |
| `rate_out_hz` | 40 to 50 |
| `invalid`, `old`, `jumps`, `frozen`, `lost` | 0 at rest |
| `x`, `y`, `z`, `yaw_deg` | the newest pose, z up |

The bridge sends nothing while it holds. PX4 then stops vision fusion after 0.4 s.

| State | Cause |
|---|---|
| `hold: lost` | no pose for 0.2 s. The rigid body left the view, or the Wi-Fi dropped |
| `hold: frozen` | the same pose for 0.25 s. Motive lost the rigid body or stopped |
| `hold: jump` | faster than 3 m/s or 6 rad/s. Motive matched the wrong markers |

After 0.5 s of good poses it sends again. In flight take over at any `hold:` (SB up, SA to Altitude) and land, as in section 20.2.

**Checks with the props off**, before the first flight.

1. Stand the vehicle on the take-off spot with its nose along +X. `yaw_deg` is near 0.
2. Carry it forward, then to the left, lift it, and turn it left. In turn `x`, `y`, `z` and `yaw_deg` grow. If `y` grows when you lift it, Motive streams Y up. Restart the bridge with `--up y`. If `x` does not grow when you carry it forward, the rigid body is turned. Make it again with the nose along +X, or PX4 flies the wrong way.
3. The checks of sections 19.1, 19.2 and 23.2 on the OptiTrack pose. `/uav1/mavros/odometry/out` runs at 40 to 50 Hz here.

**Safety box.** Take off at the centre of the volume with the nose along the 3.5 m side (Motive +X). This box in `world_config.yaml` (section 22) keeps 1 m from each side of the volume, and `max_z` keeps the markers under its top.

```yaml
      horizontal:
        frame_name: "local_origin"
        points: [-0.75, -2.0, 0.75, -2.0, 0.75, 2.0, -0.75, 2.0]
      vertical:
        frame_name: "local_origin"
        max_z: 1.6
        min_z: 0.5
```

**Fly.** One bag per path.

1. Start window 4 with the name of the path (`bag_name:=circle`). It prints `recording` and the free space.
2. Take off as in section 23.3, steps 1 to 4.
3. Fly the path, for example `pairs python3 /ucslam/fly_trajectory.py circle --size 1.4 --bridge /mocap_bridge/status`.
4. Land (section 23.3, step 6). When it is disarmed, press Ctrl-C once in window 4 and wait until it ends.
5. Put the vehicle on the mark. Restart core and autostart before the next path.

| Path | Options | Shape and size | Length, time |
|---|---|---|---|
| `line` | `--size 1.4` | 0.7 m forward, 0.7 m behind the start, home | 2.8 m, 11 s |
| `circle` | `--size 1.4` | 1.4 m across | 5.8 m, 18 s |
| `square` | `--size 1.4` | 1.4 x 1.4 m, rounded corners | 6.7 m, 23 s |
| `infinity` | `--size 2.8` | lying 8, 2.8 m wide (y) and 1.4 m deep (x) | 8.5 m, 24 s |
| `helix` | `--size 1.4` | circle 1.4 m across, one turn 0.5 m up and one down | 10.3 m, 34 s |
| `lawnmower` | `--size 1.4` | 4 lanes of 1.4 m along x, 0.47 m apart | 9.2 m, 32 s |
| `circle`, bag `circle_center` | `--size 1.4 --heading center` | as `circle`, nose to the middle | 5.8 m, 22 s |
| `circle`, bag `circle_path` | `--size 1.4 --heading path` | as `circle`, nose along the path | 5.8 m, 31 s |

The take-off spot is the middle of each shape. All fly 1.0 m above it, the helix 1.0 to 1.5 m. They stay within x ±0.7 m and y ±0.7 m, the infinity within y ±1.4 m. Add `--dry-run` to see a path without flying.

**Also record** these on the same day, with Motive on and the props off.

| Bag | How |
|---|---|
| `walk` | carry the vehicle along a circle at take-off height and back to the mark. The first bag, to check the recorder |
| `kalibr` | move the vehicle slowly in front of the AprilGrid for 60 to 90 s, over all axes. For the camera and IMU calibration of section 12.3, all three cameras |

**Check after the first bag.** `ros2 bag info ~/ucslam_bags/<bag>` lists `color/image_raw`, `infra1/image_rect_raw` and `infra2/image_rect_raw` with their `camera_info` at about 30 per second, `/camera/camera/imu` at about 200 per second, `/vrpn_mocap/x500/pose`, `/mocap_bridge/status` and the `/uav1/mavros` topics.

**Disk.** A bag grows by about 4 GB per minute. Check `df -h ~` on the Jetson before the flights. The launch warns below 20 GB. On 2027-01-02 the NVMe disk of the Jetson hung once for 30 s. Other Orin users report the same on the NVIDIA forum, without a confirmed fix. After the flights look for it. If this prints a line with the time of a flight, check the image rate of that bag (section 12.3) and fly it again if images are missing.

```bash
journalctl -k | grep 'completion polled'
```

**Copy** the bags after the flights, one or a few at a time. Check `df -h ~` on the laptop first.

```bash
rsync -a --progress uav:ucslam_bags/circle_20261222_101500 ~/ucslam_bags/
```

The `ucslam` container of `runLaptop.md` sees them in `/root/ucslam_bags`.

**For the evaluation**, note per day the Motive frame rate, the Up Axis, and the offset from the rigid body pivot to the D455 (forward, left, up, in cm). All bag stamps are Jetson time. The VRPN pose is stamped when it reaches the Jetson.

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
| no channels on the Radio page | bind failed, SBUS wires swapped | section 5.2 on battery power |
| the R81 does not bind | ELRS version of the TX16S, or frequency offset | internal RF type (5.1), RF freq. fine tune (5.2) |
| SA does not give the right mode | mode set in the wrong slot | slots 1, 4 and 6 (section 5.4) |
| will not arm, no reason shown | safety switch turned on | `CBRK_IO_SAFETY` 22027 (section 4) |
| "Flight termination active" | kill switch is down | SF up |
| "Switching to Land is currently not available" | no position estimate | normal before part D. Land by stick |
| will not arm, compass or GPS error | section 4 not applied | `SYS_HAS_MAG` 0, `EKF2_GPS_CTRL` 0, reboot |
| the motors do not spin in the test | no battery, wrong PWM port, or no output assigned | the table of section 7.1, then section 7.2 |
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
| `ros2 topic echo` or `ros2 topic info` on the Jetson host fails with `unknown tag 'rclpy.type_hash.TypeHash'` | the container started the ROS 2 daemon | `pairs ros2 daemon stop`, then `ros2 daemon start` on the host (section 23.1) |
| `rosbags-convert` stops with `Could not parse` and `realsense2_camera_msgs/msg/Metadata` | a Windows line end in the driver's `Metadata.msg`, copied into every bag | `sed -i 's/\r$//' ~/rs_ws/install/realsense2_camera_msgs/share/realsense2_camera_msgs/msg/Metadata.msg`, then record again. In the laptop container the file is under `/opt/ros/humble/share` |
| hw_api stops with `debug_roslaunch` not found | the lab tool is missing in the container | last line of the build in section 21 |
| the pairs core stops in flight, `malloc()` message or exit code -6 or -11 | two threads share one pointer in the `passthrough` estimator | crash fix of section 21 |
| pairs disarms right after arming | armed before autostart was ready | restart autostart, wait for `can_takeoff` (section 23.3) |
| a path is refused | outside the safety box, or the core started while the vehicle was carried | a smaller `--size`, or restart the core on the take-off spot (section 22) |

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

Mono mode settles after at least 76 s of map time (stereo 16 s), and not before the second IMU refinement, which needs 15 s of real movement. Fly it with `px4:=false` (record only) until it is proven. The weights (372 MB, `depth-anything/Depth-Anything-V2-Metric-Indoor-Base-hf`) download in the `model` step. Offline, copy `~/.cache/huggingface/hub/models--depth-anything--Depth-Anything-V2-Metric-Indoor-Base-hf` from the desktop.

## 27 Sources

- PX4. [X500 V2 build](https://docs.px4.io/main/en/frames_multicopter/holybro_x500v2_pixhawk6c.html) (shown with a 6C), [Pixhawk 6X and its serial ports](https://docs.px4.io/main/en/flight_controller/pixhawk6x.html), [radio setup](https://docs.px4.io/main/en/config/radio.html), [arming](https://docs.px4.io/main/en/advanced_config/prearm_arm_disarm.html), [safety](https://docs.px4.io/main/en/config/safety), [actuators](https://docs.px4.io/main/en/config/actuators.html), [ESC calibration](https://docs.px4.io/main/en/advanced_config/esc_calibration.html), [LIDAR-Lite](https://docs.px4.io/main/en/sensor/lidar_lite.html), [rangefinders](https://docs.px4.io/main/en/sensor/rangefinders.html), [DShot](https://docs.px4.io/main/en/peripherals/dshot.html), [1.18 release notes](https://docs.px4.io/main/en/releases/1.18.html), [SiK radio](https://docs.px4.io/main/en/telemetry/sik_radio.html), [ready-made simulator](https://docs.px4.io/main/en/simulation/px4_sitl_prebuilt_packages.html), [external position estimation](https://docs.px4.io/main/en/ros/external_position_estimation.html), [offboard control](https://docs.px4.io/main/en/ros/offboard_control.html), [tunes](https://docs.px4.io/main/en/getting_started/tunes), source of [v1.15.4](https://github.com/PX4/PX4-Autopilot/tree/v1.15.4), [v1.16.0](https://github.com/PX4/PX4-Autopilot/tree/v1.16.0) and [v1.18.0](https://github.com/PX4/PX4-Autopilot/tree/v1.18.0).
- Hardware. [Holybro X500 V2 kit](https://docs.holybro.com/drone-development-kit/px4-development-kit-x500v2), [Garmin LIDAR-Lite v3 manual](https://static.garmin.com/pumac/LIDAR_Lite_v3_Operation_Manual_and_Technical_Specifications.pdf), [R81 setup, CTU MRS](https://ctu-mrs.github.io/docs/hardware/radios/r81_receiver_setup/), EdgeTX [hardware page](https://manual.edgetx.org/color-radios/radio-settings/hardware), [new model](https://manual.edgetx.org/color-radios/select-model), [internal RF](https://manual.edgetx.org/color-radios/model-settings/model-setup/internal-external-rf) [mixes](https://manual.edgetx.org/color-radios/model-settings/inputs-mixes-and-outputs/mixes) and [USB joystick](https://manual.edgetx.org/color-radios/model-settings/model-setup/usb-joystick), [frequency tuning of the multi module](https://github.com/pascallanger/DIY-Multiprotocol-TX-Module/blob/master/docs/Frequency_Tuning.md), [QGroundControl install](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/getting_started/download_and_install.html) and [joystick](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/joystick.html).
- Jetson and camera. [Orin power modes, Jetson Linux r36.4.3](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html), [librealsense on Jetson](https://github.com/realsenseai/librealsense/blob/master/doc/installation_jetson.md), [Orin UART on JetPack 6, NVIDIA forum 299825](https://forums.developer.nvidia.com/t/orin-nano-jetpack-6-0-uart1-issue/299825), [MAVROS px4.launch](https://github.com/mavlink/mavros/blob/ros2/mavros/launch/px4.launch).
- pairs. [pairs_uav_system](https://github.com/pairs-lab/pairs_uav_system), [pairs_uav_core](https://github.com/pairs-lab/pairs_uav_core), [pairs_uav_px4_api](https://github.com/pairs-lab/pairs_uav_px4_api), [pairs_uav_state_estimators](https://github.com/pairs-lab/pairs_uav_state_estimators), [pairs_multirotor_simulator](https://github.com/pairs-lab/pairs_multirotor_simulator).
