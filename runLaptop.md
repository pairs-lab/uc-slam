# UC-SLAM on the laptop, from install to a handheld D455 run

The laptop runs Ubuntu 24.04 with an NVIDIA RTX GPU and has no ROS. UC-SLAM runs in the `ucslam:humble` Docker image, which holds Ubuntu 22.04, ROS 2 Humble, the RealSense driver and the CUDA build of torch ([ros/README.md](ros/README.md)). A RealSense D455 plugs into a USB 3 port and is held by hand. The UAV has its own guide, [runUAV.md](runUAV.md).

**Status.** Only the GPU check of section 1 has run on the laptop. The image and the bag replay ran on the x86 desktop. The live D455 has not run anywhere. Each step ends with a **Check**. Do not go on until it passes.

## Contents

- [0 Overview](#0-overview), [1 Laptop check](#1-laptop-check), [2 DDS and socket buffers](#2-dds-and-socket-buffers)
- [Part A, image and replay](#part-a-image-and-replay). [3 Image](#3-image-and-model-weights), [4 Container](#4-start-the-container), [5 Build](#5-build-the-workspace), [6 Replay](#6-replay-test-euroc-mh_01)
- [Part B, D455 by hand](#part-b-d455-by-hand). [7 Driver](#7-d455-driver-and-imu), [8 Settings](#8-settings-files), [9 Stereo test](#9-stereo-pass-test-by-hand)
- [Part C, mono with the depth prior](#part-c-mono-with-the-depth-prior). [10 Fit](#10-fit-the-depth-constants), [11 Mono test](#11-mono-test)
- [12 Ground station of the UAV](#12-ground-station-of-the-uav), [13 After a run](#13-after-a-run), [14 Troubleshooting](#14-troubleshooting), [15 Sources](#15-sources)

---

## 0 Overview

### 0.1 What runs where

| Job | Where |
|---|---|
| NVIDIA driver, Docker, NVIDIA container toolkit, `sysctl` | host |
| ROS 2, RealSense driver, `slam_node`, `depth_node`, bags, D455 tools | container `ucslam` |
| UC-SLAM and ROS 2 build | Docker volume `ucslam_build`. It compiles with `-march=native`, so build on the laptop itself |
| repository, bags, outputs, model weights | host folders mounted into the container (section 4) |

### 0.2 Data flow

```text
D455 on USB 3 -> realsense2_camera -> slam_node -> /ucslam/slam_node/odom, f_ucslam.txt, kf_ucslam.txt
                                      slam_node <-> depth_node on the laptop GPU (mono mode only)
EuRoC bag     -> ros2 bag play     -> slam_node   (part A, no camera)
```

### 0.3 Order of work

| Part | Sections | Done when |
|---|---|---|
| Setup | 1 to 2 | GPU inside Docker, socket buffers raised |
| A Image and replay | 3 to 6 | every MH_01 image tracked |
| B D455 by hand | 7 to 9 | stereo pass test |
| C Mono with the depth prior | 10 to 11 | held-out fit near 0.68, `depth_refused` 0 |

Part B is the bench test of runUAV.md section 13, done on the laptop first. The settings files belong to the camera unit and move to the Jetson with it (section 9).

### 0.4 What was tested

| Part | Status |
|---|---|
| GPU inside Docker on the laptop | done 2026-12-14. RTX 5060 Laptop GPU, driver 595.99, compute capability 12.0 |
| Image `ucslam:humble` and the workspace build | done on the desktop. Not on the laptop |
| torch 2.11.0+cu128 on compute capability 12.0 | not run. Section 3 checks it |
| EuRoC MH_01 stereo replay | desktop only. Every frame tracked, keyframe ATE 4.12 cm at bag rate 0.25 on a loaded host. At rate 0.5 images were lost and the map reset 7 times |
| Fast DDS with a large shared-memory segment | desktop replays got every image. CycloneDDS over UDP lost images there |
| Live D455 | not run anywhere |
| Depth node on the laptop GPU | not run. On the desktop, torch-fp32 delivered most keyframe depths too late |

---

## 1 Laptop check

```bash
nvidia-smi --query-gpu=name,driver_version,compute_cap --format=csv
docker run --rm --gpus all ubuntu:22.04 nvidia-smi --query-gpu=name --format=csv,noheader
groups | grep -c docker
df -h ~
```

- RTX 50 GPUs (compute capability 12.0) need driver 570 or newer and torch built for CUDA 12.8. The image has torch 2.11.0+cu128.
- Without the NVIDIA container toolkit the second line fails. Install it from the NVIDIA guide (section 15), then `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker`.
- Keep 30 GB free before the build. The image holds the CUDA torch, MH_01 takes about 3 GB, and D455 bags grow at 24 to 61 MB/s.
- Run on the charger with the performance profile. On battery the clocks drop and tracking falls behind the camera.

```bash
powerprofilesctl set performance
```

**Check.** The GPU name twice, then `1`, then 30 GB free.

## 2 DDS and socket buffers

The Linux default `net.core.rmem_max` (212992 B) is smaller than one camera image. DDS then drops images without any error. On the desktop, CycloneDDS over UDP lost images in bag replays, and Fast DDS with an 8 MB shared-memory segment delivered every image. All nodes run in one container, so the laptop uses Fast DDS shared memory, with UDP kept for the rest.

```bash
echo 'net.core.rmem_max=2147483647' | sudo tee /etc/sysctl.d/60-ucslam.conf
sudo sysctl --system > /dev/null && sysctl net.core.rmem_max
mkdir -p ~/ucslam_dds ~/ucslam_out ~/ucslam_bags ~/.cache/huggingface
cat > ~/ucslam_dds/fastdds_shm.xml <<'EOF'
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>shm_8mb</transport_id>
      <type>SHM</type>
      <segment_size>8388608</segment_size>
    </transport_descriptor>
    <transport_descriptor>
      <transport_id>udp</transport_id>
      <type>UDPv4</type>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="ucslam_laptop" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>shm_8mb</transport_id>
        <transport_id>udp</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
EOF
```

The folders are made here, by your user, so Docker does not make them as root in section 4.

**Check.** `net.core.rmem_max = 2147483647`.

---

## Part A, image and replay

## 3 Image and model weights

```bash
cd ~/ucslam
git pull && git submodule update --init --recursive
docker build -t ucslam:humble ros/docker
docker images ucslam:humble
```

The build pulls ROS 2 Humble, builds Pangolin v0.6 and installs torch. Then check torch on the GPU.

```bash
docker run --rm --gpus all ucslam:humble python -c "import torch; print(torch.__version__, \
  torch.cuda.get_device_name(0), torch.cuda.get_arch_list()); print((torch.ones(2, device='cuda') * 2).sum().item())"
```

The depth network weights (372 MB) go into the host cache once. The container is offline by default (`HF_HUB_OFFLINE=1`), so this one run turns it off. The revision is the one pinned in `ucslam/depthnet.py`.

```bash
docker run --rm -e HF_HUB_OFFLINE=0 -v $HOME/.cache/huggingface:/opt/hf ucslam:humble python -c \
  "from huggingface_hub import snapshot_download as d; print(d('depth-anything/Depth-Anything-V2-Metric-Indoor-Base-hf', \
  revision='c6d9784685727bfc6d0a7b5452ce94afaee1e7f5'))"
sudo chown -R $USER: ~/.cache/huggingface
```

**Check.** `2.11.0+cu128`, the GPU name, `sm_120` in the list, then `4.0`, with no warning that the GPU is not supported. The last run prints a folder under `/opt/hf/hub`.

## 4 Start the container

Add two shell functions to `~/.bashrc` once.

```bash
cat >> ~/.bashrc <<'EOF'
# UC-SLAM container on the laptop, runLaptop.md section 4
ucslam_up() {
  xhost +local:root > /dev/null
  docker run --rm -it --name ucslam --gpus all --net=host --ipc=host --privileged -v /dev:/dev \
    -e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix \
    -e ROS_DOMAIN_ID=43 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/ws/dds/fastdds_shm.xml -v "$HOME/ucslam_dds:/ws/dds:ro" \
    -v "$HOME/ucslam:/ws/ucslam" -v ucslam_build:/ws/build -v "$HOME/.cache/huggingface:/opt/hf:ro" \
    -v "$HOME/ucslam_out:/root/ucslam_out" -v "$HOME/ucslam_bags:/root/ucslam_bags" \
    ucslam:humble "$@"
}
ucslam_sh() { docker exec -it ucslam bash; }
EOF
source ~/.bashrc
ucslam_up
```

`ucslam_up` opens the first shell. `ucslam_sh` opens more shells in the same container, with ROS and the workspace sourced.

| Option | Why |
|---|---|
| `--privileged -v /dev:/dev` | the D455 and its IMU over USB, also after a replug |
| `--ipc=host` | the Fast DDS shared memory of section 2 |
| `$HOME/ucslam` mounted read and write | the D455 tools write into `configs/d455/` and the fetch script into `data/`. ros/README.md mounts it read only |
| `/root/ucslam_out`, `/root/ucslam_bags` | the default output and bag folders of the launches. `~` is `/root` in the container |
| `ROS_DOMAIN_ID=43` | the Jetson uses 42 (runUAV.md section 11). The laptop never joins the UAV's graph by mistake |
| `DISPLAY`, `/tmp/.X11-unix` | the Pangolin viewer (`viewer:=true`) |

Files written in the container belong to root. Section 13 gives them back to your user.

**Check.** In a second terminal, `ucslam_sh` then `echo $RMW_IMPLEMENTATION $ROS_DOMAIN_ID` prints `rmw_fastrtps_cpp 43`.

## 5 Build the workspace

In the container

```bash
/ws/ucslam/ros/docker/build_ws.sh
source /ws/build/install/setup.bash
cp -n /ws/build/stock/Vocabulary/ORBvoc.txt /ws/ucslam/third_party/ORB_SLAM3/Vocabulary/
ldd /ws/build/install/ucslam_ros/lib/ucslam_ros/slam_node | grep -c libopencv_core
ldd /ws/build/install/ucslam_ros/lib/ucslam_ros/slam_node | grep 'not found'
```

The build lives in the volume `ucslam_build` and survives the end of the container. Run `build_ws.sh` again after every `git pull`. The `cp` puts the vocabulary where the launches look by default (the file is not tracked by git).

**Check.** `1` (one OpenCV), then no output.

## 6 Replay test, EuRoC MH_01

The gate of part A. No camera needed. In the container

```bash
cd /ws/ucslam
python scripts/fetch_datasets.py --dataset euroc --sequences MH_01_easy --delete-archive
ros2 run ucslam_ros asl_to_bag.py --seq data/euroc/MH_01_easy --out /root/ucslam_bags/MH_01_easy --stereo
ros2 launch ucslam_ros ucslam.launch.py settings:=/ws/ucslam/configs/euroc_stereo_inertial.yaml \
  stereo:=true depth:=off output_dir:=/root/ucslam_out/MH_01_stereo \
  use_sim_time:=true frame_drop:=none image_qos_reliable:=true
```

In a second shell (`ucslam_sh`)

```bash
ros2 bag play /root/ucslam_bags/MH_01_easy --rate 0.5 --clock 200
ros2 topic echo --once /ucslam/slam_node/status | grep -E 'message|key|value'
```

When the bag ends, press Ctrl-C once in the launch shell and wait. At shutdown `slam_node` prints `[UCSLAM] track_ms n=<images tracked>`.

| Check | Pass |
|---|---|
| `n=` at shutdown | 3682, the cam0 images of MH_01. Fewer means DDS or the CPU lost images |
| map resets after the IMU initialization | none. Resets before it are normal |
| files in `~/ucslam_out/MH_01_stereo` on the host | `f_ucslam.txt` and `kf_ucslam.txt` |

Then play at `--rate 1.0`. If images get lost at 1.0 but not at 0.5, the CPU is the limit (section 1, power profile). Judge every replay by the images received, not by the map resets.

---

## Part B, D455 by hand

## 7 D455 driver and IMU

Plug the D455 into a USB 3 port of the laptop, without a hub. In the container

```bash
rs-enumerate-devices -s
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false imu_chip:=bmi055
```

In a second shell

```bash
ros2 topic hz /camera/camera/infra1/image_rect_raw
ros2 topic hz /camera/camera/imu
```

**Check.** `rs-enumerate-devices` shows the D455 on USB 3.2 with firmware 5.17.3.10 or newer. Then about 30 Hz and about 200 Hz. If the IMU is silent, try `imu_chip:=bmi085`.

| IMU chip | Units | Launch argument |
|---|---|---|
| BMI055 | SKU K83122-100 | `imu_chip:=bmi055` |
| BMI085 | SKU K83122-110/111, D455f | `imu_chip:=bmi085` |

The image has no `pyrealsense2`, so the default `imu_chip:=auto` stops the launch. Always give the chip.

## 8 Settings files

Stereo file. Launch as in section 7 with `record:=true`, hold the camera level and still for 10 s, then Ctrl-C.

```bash
cd /ws/ucslam
BAG=$(ls -d /root/ucslam_bags/d455_stereo_* | tail -1)
python3 scripts/jetson/make_d455_settings.py --bag $BAG --which stereo --imu-rate 200
```

Mono file, without depth constants yet. Record 30 s in `mode:=calib`, moving slowly.

```bash
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=calib record:=true imu_chip:=bmi055
BAG=$(ls -d /root/ucslam_bags/d455_calib_* | tail -1)
python3 scripts/jetson/make_d455_settings.py --bag $BAG --which mono --imu-rate 200
grep -E '^(Camera.type|Camera.width|Camera.height|Camera.fps|IMU.Frequency|UCSLAM.Dataset|UCSLAM.PriorNet)' configs/d455/*.yaml
```

| Printed | Expected |
|---|---|
| IMU rate | about 200 Hz, no long gaps |
| mean accelerometer | y near -9.8 (camera level and still) |
| stereo baseline | about 95 mm |
| files | `configs/d455/d455_stereo_inertial.yaml` (domain `d455ir`), `configs/d455/d455_mono_inertial.yaml` (domain `d455color`, `UCSLAM.PriorNet 0`) |

**Check.** Width 848, height 480, fps 30, `IMU.Frequency` near 200. Keep `Camera.type: "PinHole"` in the stereo file, `"Rectified"` crashes stereo-inertial ORB-SLAM3. The infra1 image shows no IR dots (the launch turns the emitter off).

`/tf_static` holds factory design values, not a calibration of your unit. A Kalibr camera-IMU calibration is better (runUAV.md section 12.3). It prints an `imu_time_offset:=<value>` to pass to every launch.

## 9 Stereo pass test by hand

```bash
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo imu_chip:=bmi055 viewer:=true
```

In a second shell

```bash
ros2 topic echo --once /ucslam/slam_node/status | grep -E 'message|key|value'
ros2 topic hz /ucslam/slam_node/odom
```

Move the camera until the status goes from `waiting for IMU initialization` to `settling` to `tracking`.

| Status key | Expected |
|---|---|
| `state` | 2 tracking (3 recently lost, 4 lost) |
| `imu_initialized`, `settling` | true, then false after about 16 s of motion |
| `frames` | grows about 30 per second |
| `imu_short_frames`, `bad_images`, `imu_fill_skipped` | 0 |
| `track_ms_p90` | below 33 ms |
| `latency_ms_p50`, `latency_ms_p90` | positive, p90 below 200 ms |

**Stereo pass test (gate of part B).** Mark a start point. Settle the camera there and read the position. Carry it for 5 minutes (walk, turn, lift), put it back on the mark and read again.

```bash
ros2 topic echo --once /ucslam/slam_node/odom --field pose.pose.position
```

| Check | Pass |
|---|---|
| `state`, echoed every 30 s | always 2 |
| second read minus first read | a few cm in x, y and z |
| odometry rate | near 30 Hz |

The viewer costs CPU. If `track_ms_p90` is near 33 ms, run again with `viewer:=false`. If `frames` grows too slowly, check section 2 and add `image_qos_reliable:=true`.

**To the Jetson.** Once the test passes, copy the files of this camera unit (the `uav` host of runUAV.md section 14). Do not copy the mono file after section 10, it names the laptop's backend.

```bash
rsync -a ~/ucslam/configs/d455/d455_stereo_inertial.yaml uav:ucslam/configs/d455/
```

The Jetson then raises the IMU noise for flight (runUAV.md section 12.3).

---

## Part C, mono with the depth prior

Mono mode uses the color camera with the learned depth prior, the research mode of the paper. The four depth constants of a new camera must be fitted from reference depth, with the backend you run. The laptop runs `torch-fp32`, the backend of every provided constant. The Jetson runs `trt-fp16` and fits its own (runUAV.md section 26).

## 10 Fit the depth constants

Record one `calib` bag per room, 30 s each, moving slowly, with 0.3 to 5 m of scene depth. At least three rooms, two for the fit and one held out. A 30 s calib bag is about 1.8 GB.

```bash
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=calib record:=true imu_chip:=bmi055
```

Then fit and write the mono file again with the constants.

```bash
cd /ws/ucslam
mapfile -t BAGS < <(ls -d /root/ucslam_bags/d455_calib_*)
printf '%s\n' "${BAGS[@]}"
python3 scripts/jetson/fit_depth_constants.py --bags "${BAGS[@]}" \
  --fit "$(basename "${BAGS[0]}")" "$(basename "${BAGS[1]}")" \
  --backend torch-fp32 --settings configs/d455/d455_mono_inertial.yaml
python3 scripts/jetson/make_d455_settings.py --bag "${BAGS[0]}" --which mono --imu-rate 200 \
  --constants configs/d455/d455color_depth_constants.yaml
grep -E '^(UCSLAM.PriorNet|UCSLAM.LogBias|UCSLAM.SigmaNetC0|UCSLAM.SigmaNetC1|UCSLAM.NeffOverN|UCSLAM.DepthBackend)' \
  configs/d455/d455_mono_inertial.yaml
```

**Check.** The held-out "inside 1 sigma" in the printed table is near 0.68, and the bias is stable between rooms. The mono file has `UCSLAM.PriorNet: 1`, the four constants and `UCSLAM.DepthBackend: "torch-fp32"`.

## 11 Mono test

```bash
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=mono imu_chip:=bmi055
```

The depth node starts on the laptop GPU with the backend of the settings. Mono settles after 76 s of map time, so keep moving. The depth node logs a line every 10 s.

| Check | Expected |
|---|---|
| `depth_pushed` vs `depth_requests` in the status | close to each other |
| `depth_refused` | 0. Otherwise the domain or backend differs from the settings |
| depth node `failed` | 0 |
| depth node `net_ms_p50` | write it down, the first laptop timing |
| `nvidia-smi` | GPU memory left on the 8 GB card |

Then run the 5 minute loop of section 9 in mono mode. If `depth_pushed` stays far below `depth_requests`, the depth comes too late. A faster backend (`torch-fp16`) needs its own fit, so run section 10 again with `--backend torch-fp16`.

---

## 12 Ground station of the UAV

The laptop also works with the Jetson. Those steps are in runUAV.md, sections 2 (QGroundControl), 14 (SSH and tmux), 16.2 (QGroundControl over Wi-Fi) and 24 (copy the runs). During flights stop the `ucslam` container, or at least keep it on domain 43. Never subscribe to images over Wi-Fi.

## 13 After a run

- Press Ctrl-C once in the launch shell and wait up to a minute. `slam_node` saves `f_ucslam.txt`, `kf_ucslam.txt` and the settings to `~/ucslam_out` on the host. Bags are in `~/ucslam_bags`.
- Give the files written in the container back to your user.

```bash
sudo chown -R $USER: ~/ucslam_out ~/ucslam_bags ~/ucslam/configs/d455 ~/ucslam/data \
  ~/ucslam/third_party/ORB_SLAM3/Vocabulary
```

- Check the disk with `du -sh ~/ucslam_bags` and `docker system df`. Delete the bags you do not need.
- `exit` ends the container. The build stays in the volume (`docker volume rm ucslam_build` deletes it).

## 14 Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `could not select device driver "" with capabilities: [[gpu]]` | no NVIDIA container toolkit | section 1 |
| `no kernel image is available`, or torch says the GPU is not supported | torch without `sm_120` | the image needs cu128 wheels (section 3) |
| `name "/ucslam" is already in use` | an old container | `docker rm -f ucslam` |
| `ros2 topic list` empty in the second shell | shell opened with `docker run` | open it with `ucslam_sh` |
| `rs-enumerate-devices` lists nothing | camera plugged after the start, USB 2 port or cable | replug into a USB 3 port, start the container again |
| no IMU topic | wrong chip | section 7 |
| `frames` grows slower than 30 per second | DDS drops images, laptop on battery | section 2, charger and performance profile |
| `track_ms_p90` above 33 ms | CPU throttles, viewer on | charger, `viewer:=false`, close other programs |
| no viewer window | no X access | `xhost +local:root`, then `echo $DISPLAY` in the container |
| status stays at `waiting for IMU initialization` | too little motion, wrong extrinsics | move more, Kalibr (section 8) |
| launch stops at start and names the backend | `backend:=` differs from `UCSLAM.DepthBackend` | leave `backend:=` empty |
| `depth_refused` grows | domain or backend differs from the settings | section 10 |
| `Permission denied` on files in `~/ucslam` | written as root in the container | section 13 |

## 15 Sources

- [ros/README.md](ros/README.md), the nodes, launch arguments, status keys and depth backends. [runUAV.md](runUAV.md), the Jetson and the flights.
- [NVIDIA container toolkit install guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
- [Fast DDS 2.6 shared-memory transport](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/shared_memory/shared_memory.html), the version of ROS 2 Humble.
- [librealsense Linux packages](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md).
- [Depth Anything V2 Metric Indoor Base](https://huggingface.co/depth-anything/Depth-Anything-V2-Metric-Indoor-Base-hf), the depth network.
