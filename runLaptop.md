# UC-SLAM on the laptop

Ubuntu 24.04 with an NVIDIA RTX 5060 or 5060 Ti and a RealSense D455 held by hand. Ubuntu 24.04 has no ROS 2 Humble, so UC-SLAM runs in the `ucslam:humble` Docker image (Ubuntu 22.04, ROS 2 Humble, RealSense driver, torch with CUDA 12.8). The UAV has its own guide, [runUAV.md](runUAV.md).

Each step ends with a **Check**. Do not go on until it passes.

| Part | Sections | Done when |
|---|---|---|
| Setup | 1 to 2 | GPU inside Docker |
| A Image and replay, no camera | 3 to 6 | every EuRoC MH_01 image tracked |
| B D455 by hand | 7 to 9 | stereo loop test |
| C Mono with the depth prior | 10 to 11 | `depth_refused` 0 |

| Tested | Status |
|---|---|
| GPU inside Docker | done on the RTX 5060 Laptop GPU, compute capability 12.0 |
| image and build | done on the laptop |
| MH_01 replay with RViz | done on the laptop at real-time speed, all 3682 images tracked, keyframe ATE 3.43 cm, one run |
| live D455 | not run |

## 1 Laptop check

```bash
nvidia-smi --query-gpu=name,driver_version,compute_cap --format=csv
head -1 /proc/driver/nvidia/version
docker run --rm --gpus all ubuntu:22.04 nvidia-smi --query-gpu=name --format=csv,noheader
groups | grep -c docker
df -h ~
powerprofilesctl set performance
```

| Need | Why |
|---|---|
| driver 570 or newer, open kernel module (`nvidia-driver-5xx-open`) | RTX 50 GPUs (compute capability 12.0) run only on it |
| NVIDIA container toolkit | `--gpus all`. Install guide in section 14, then `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker` |
| 30 GB free | the image takes 14 GB, MH_01 and its bag 5 GB, D455 bags grow at 24 to 61 MB/s |
| charger and the performance profile | on battery or `power-saver` the clocks drop and tracking falls behind the camera |

**Check.** Compute capability `12.0`, `Open Kernel Module`, the GPU name inside Docker, `1`, 30 GB free.

## 2 Folders and DDS

The Linux default socket buffer is smaller than one image, so DDS drops images without any error. All nodes run in one container, so Fast DDS shared memory with an 8 MB segment carries the images. On the desktop this delivered every image, and CycloneDDS over UDP did not.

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

**Check.** `net.core.rmem_max = 2147483647`.

---

## Part A, image and replay

## 3 Image and model weights

```bash
cd ~/ucslam
git pull && git submodule update --init --recursive
docker build -t ucslam:humble ros/docker
docker run --rm --gpus all ucslam:humble python -c "import torch; print(torch.__version__, \
  torch.cuda.get_device_name(0), torch.cuda.get_arch_list()); print((torch.ones(2, device='cuda') * 2).sum().item())"
```

The depth network weights (372 MB) go into the host cache once, at the revision pinned in `ucslam/depthnet.py`.

```bash
docker run --rm --user "$(id -u):$(id -g)" -e HF_HUB_OFFLINE=0 -v $HOME/.cache/huggingface:/opt/hf ucslam:humble \
  python -c "from huggingface_hub import snapshot_download as d; print(d( \
  'depth-anything/Depth-Anything-V2-Metric-Indoor-Base-hf', revision='c6d9784685727bfc6d0a7b5452ce94afaee1e7f5'))"
```

**Check.** `2.11.0+cu128`, the GPU name, `sm_120` in the list, `4.0`, and no warning that the GPU is not supported. The last command prints a folder under `/opt/hf/hub`.

## 4 Start the container

Add two shell functions to `~/.bashrc` once.

```bash
cat >> ~/.bashrc <<'EOF'
# UC-SLAM container, runLaptop.md section 4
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
ucslam_own() {
  docker exec ucslam chown -R "$(id -u):$(id -g)" /root/ucslam_out /root/ucslam_bags \
    /ws/ucslam/configs/d455 /ws/ucslam/data /ws/ucslam/third_party/ORB_SLAM3/Vocabulary 2> /dev/null; true
}
EOF
source ~/.bashrc
ucslam_up
```

| Function or option | Does |
|---|---|
| `ucslam_up` | starts the container and opens its first shell |
| `ucslam_sh` | opens another shell in it, with ROS and the workspace sourced |
| `ucslam_own` | gives the files the container wrote back to your user (section 12) |
| `--privileged -v /dev:/dev` | the D455 and its IMU over USB |
| `$HOME/ucslam` read and write | the D455 tools write into `configs/d455/`, the fetch script into `data/` |
| `ROS_DOMAIN_ID=43` | the Jetson uses 42, so the laptop never joins the UAV's graph |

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

The build stays in the volume `ucslam_build`. Run `build_ws.sh` again after every `git pull`.

**Check.** `1`, then no output.

## 6 Replay test, EuRoC MH_01

Get the data, once. In the container

```bash
cd /ws/ucslam
python scripts/fetch_datasets.py --dataset euroc --sequences MH_01_easy --delete-archive
ros2 run ucslam_ros asl_to_bag.py --seq data/euroc/MH_01_easy --out /root/ucslam_bags/MH_01_easy --stereo
```

Start UC-SLAM with the live view.

```bash
ros2 launch ucslam_ros ucslam.launch.py settings:=/ws/ucslam/configs/euroc_stereo_inertial.yaml \
  stereo:=true depth:=off output_dir:=/root/ucslam_out/MH_01_stereo \
  use_sim_time:=true frame_drop:=none image_qos_reliable:=true rviz:=true
```

In a second shell (`ucslam_sh`), play the bag at real-time speed. It takes 3 min 4 s. SPACE pauses it.

```bash
ros2 bag play /root/ucslam_bags/MH_01_easy --rate 1.0 --clock 200
```

| Live view | Shows |
|---|---|
| `rviz:=true` | RViz with the video, the map in white, the tracked points in red, the keyframe path in blue and the current pose as axes |
| `viewer:=true` | the two ORB-SLAM3 windows, the video with the tracked points drawn on it and the 3D map |

Both can run together. When the bag ends by itself, press Ctrl-C once in the launch shell and wait.

| Check | Pass |
|---|---|
| `[UCSLAM] track_ms n=` printed at shutdown | 3682, the images of MH_01. Fewer means lost images |
| map resets after the IMU initialization | none. Resets before it are normal |
| `~/ucslam_out/MH_01_stereo` on the host | `f_ucslam.txt` and `kf_ucslam.txt` |

If images are lost, play at `--rate 0.5` or without the live view. No loss then means the CPU is the limit (section 1).

---

## Part B, D455 by hand

## 7 D455 driver and IMU

Plug the D455 into a USB 3 port without a hub, then start the container. In the container

```bash
rs-enumerate-devices -s
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false imu_chip:=bmi085
```

In a second shell

```bash
ros2 topic hz /camera/camera/infra1/image_rect_raw
ros2 topic hz /camera/camera/imu
```

| IMU chip | Units | Launch argument |
|---|---|---|
| BMI055 | SKU K83122-100 | `imu_chip:=bmi055` |
| BMI085 | SKU K83122-110/111, D455f | `imu_chip:=bmi085` |

The image has no `pyrealsense2`, so always give the chip. Add `view:=true` to see the images in a window (`q` closes it, the camera goes on). The lab D455 (serial 311322303539) has a BMI085, checked on the Jetson 2026-12-28.

**Check.** The D455 on USB 3.2, firmware 5.17.3.10 or newer. About 30 Hz and 200 Hz. The launch log shows `Open profile` with `Accel` and `FPS: 200`, and no `Given value ... is invalid`. With the wrong chip the IMU does not stop, the accelerometer falls back to 100 Hz with that message.

## 8 Settings files

Record two bags, each stopped with Ctrl-C, then write the two files.

```bash
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo slam:=false record:=true imu_chip:=bmi085   # 10 s level and still
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=calib record:=true imu_chip:=bmi085                # 30 s moving slowly
cd /ws/ucslam
python3 scripts/jetson/make_d455_settings.py --bag $(ls -d /root/ucslam_bags/d455_stereo_* | tail -1) \
  --which stereo --imu-rate 200
python3 scripts/jetson/make_d455_settings.py --bag $(ls -d /root/ucslam_bags/d455_calib_* | tail -1) \
  --which mono --imu-rate 200
grep -E '^(Camera.type|Camera.width|Camera.height|Camera.fps|IMU.Frequency|UCSLAM.Dataset|UCSLAM.PriorNet)' \
  configs/d455/*.yaml
```

| Printed | Expected |
|---|---|
| IMU rate | about 200 Hz, no long gaps |
| mean accelerometer | y near -9.8 |
| stereo baseline | about 95 mm |
| files | `d455_stereo_inertial.yaml` (`d455ir`), `d455_mono_inertial.yaml` (`d455color`, `PriorNet 0`) |

**Check.** 848 x 480 at 30 fps, `IMU.Frequency` near 200, `Camera.type "PinHole"` in the stereo file (`"Rectified"` crashes). For better extrinsics run Kalibr (runUAV.md section 12.3).

## 9 Stereo loop test

```bash
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=stereo imu_chip:=bmi085 rviz:=true
```

In a second shell

```bash
ros2 topic echo --once /ucslam/slam_node/status | grep -E 'message|key|value'
ros2 topic echo --once /ucslam/slam_node/odom --field pose.pose.position
```

Move the camera until the status reads `tracking`. Mark a start point and read the position there. Carry the camera for 5 minutes (walk, turn, lift), put it back on the mark and read again.

| Check | Pass |
|---|---|
| `state` | 2 the whole time (3 recently lost, 4 lost) |
| `settling` | false after 15 s of real movement and the IMU refinement that follows |
| `frames` | grows about 30 per second |
| `imu_short_frames`, `bad_images` | 0 |
| `track_ms_p90` | below 33 ms. Else no live view |
| `latency_ms_p90` | positive, below 200 ms |
| second read minus first read | a few cm |

**To the Jetson.** Copy only the stereo file of this camera. The Jetson then raises the IMU noise for flight (runUAV.md section 12.3).

```bash
rsync -a ~/ucslam/configs/d455/d455_stereo_inertial.yaml uav:ucslam/configs/d455/
```

---

## Part C, mono with the depth prior

The depth constants of a new camera are fitted from reference depth, for one backend. The laptop uses `torch-fp32`. The Jetson fits its own `trt-fp16` constants (runUAV.md section 26), so the mono file stays on the laptop.

## 10 Fit the depth constants

Record one 30 s `calib` bag per room (about 1.8 GB each), moving slowly, 0.3 to 5 m of depth. Three rooms or more, the first two fit and the rest are held out.

```bash
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=calib record:=true imu_chip:=bmi085
```

```bash
cd /ws/ucslam
mapfile -t BAGS < <(ls -d /root/ucslam_bags/d455_calib_*)
python3 scripts/jetson/fit_depth_constants.py --bags "${BAGS[@]}" \
  --fit "$(basename "${BAGS[0]}")" "$(basename "${BAGS[1]}")" \
  --backend torch-fp32 --settings configs/d455/d455_mono_inertial.yaml
python3 scripts/jetson/make_d455_settings.py --bag "${BAGS[0]}" --which mono --imu-rate 200 \
  --constants configs/d455/d455color_depth_constants.yaml
grep -E '^UCSLAM.(PriorNet|LogBias|SigmaNetC0|SigmaNetC1|NeffOverN|DepthBackend)' configs/d455/d455_mono_inertial.yaml
```

**Check.** Held-out "inside 1 sigma" near 0.68, bias stable between rooms, `PriorNet: 1`, `DepthBackend: "torch-fp32"`.

## 11 Mono test

```bash
ros2 launch ucslam_ros ucslam_d455.launch.py mode:=mono imu_chip:=bmi085
```

Mono settles after 76 s of map time, so keep moving. Then run the loop test of section 9.

| Check | Pass |
|---|---|
| `depth_pushed` vs `depth_requests` | close |
| `depth_refused` | 0 |
| depth node `failed` | 0 |
| depth node `net_ms_p50` | write it down |
| `nvidia-smi` | GPU memory left (8 GB on the 5060 Laptop GPU) |

If `depth_pushed` stays far below `depth_requests`, the depth comes too late. `torch-fp16` is faster but needs its own fit (section 10 with `--backend torch-fp16`).

---

## 12 After a run

- Ctrl-C once in the launch shell, wait up to a minute. Trajectories go to `~/ucslam_out`, bags to `~/ucslam_bags`.
- Run `ucslam_own` on the host while the container runs.
- Delete bags you do not need (`du -sh ~/ucslam_bags`, `docker system df`).
- With the UAV, the laptop is the ground station (runUAV.md sections 14 and 24). Stop the `ucslam` container during flights.

## 13 Troubleshooting

| Symptom | Fix |
|---|---|
| `could not select device driver "" with capabilities: [[gpu]]` | NVIDIA container toolkit (section 1) |
| `no kernel image is available`, GPU not supported | torch without `sm_120`, check section 3 |
| `name "/ucslam" is already in use` | `docker rm -f ucslam` |
| `ros2 topic list` empty in a second shell | open it with `ucslam_sh` |
| `rs-enumerate-devices` lists nothing | USB 3 port, plug in before `ucslam_up` |
| `frames` grows slower than 30 per second | section 2, charger, performance profile |
| `exit code -11` after Ctrl-C with `viewer:=true` | ignore it, the trajectory files are saved |
| `package 'rviz2' not found` | build the image and the workspace again (sections 3 and 5) |
| no RViz or viewer window | `xhost +local:root`, check `echo $DISPLAY` |
| stays at `waiting for IMU initialization` | move more, Kalibr |
| launch stops and names the backend | leave `backend:=` empty |
| `Permission denied` in `~/ucslam` | `ucslam_own` |

## 14 Sources

- [ros/README.md](ros/README.md), launch arguments, status keys, depth backends.
- [NVIDIA container toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), [Fast DDS 2.6 shared memory](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/shared_memory/shared_memory.html), [librealsense Linux](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md), [Depth Anything V2 Metric Indoor Base](https://huggingface.co/depth-anything/Depth-Anything-V2-Metric-Indoor-Base-hf).
