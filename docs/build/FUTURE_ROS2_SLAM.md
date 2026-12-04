# ROS 2 Jazzy and SLAM on a Raspberry Pi 4

Starting point after PulseRT v1.0: a robot with a safe MCU, a trustworthy IMU stream and a working Pi gateway.
This document says **what the Pi 4 (4 GB, Ubuntu 24.04 aarch64) can realistically carry**, and in what order to add it.

## Feasibility verdict

| Capability | On the Pi 4 alone | Notes |
|---|:-:|---|
| ROS 2 Jazzy `ros-base` + bridge node + TF + EKF | ✅ comfortable | Jazzy targets Ubuntu 24.04; arm64 packages are available via apt |
| 2D LiDAR + `slam_toolbox` (small indoor map) | ✅ good | The standard first SLAM for a Pi-class robot |
| Nav2 on a known map | ⚠️ workable | Keep costmaps small, lower update rates |
| Visual odometry / visual SLAM, low resolution (≈ 640×480, 10–15 fps) | ⚠️ marginal | Possible, but it will consume most CPU; expect little headroom |
| Dense/GPU-based visual SLAM, deep-learning perception | ❌ | No CUDA GPU; run on a laptop |
| RViz2 on the Pi | ❌ | Run RViz on your laptop over the network |

**Strategy:** keep **sensing, TF and control** on the Pi; run **RViz and any heavy visual front-end on a laptop**
on the same network, using ROS 2's built-in DDS discovery. This is how most small robots are developed.

> Before committing, check the current Jazzy documentation and package availability for arm64. Package sets and
> recommended RMW settings change between releases.

## Target architecture

```mermaid
flowchart LR
    subgraph MCU[UNO + FreeRTOS]
      IMU[IMU 100 Hz]
      ENC[Encoders + PID]
    end
    subgraph PI[Raspberry Pi 4 : ROS 2 Jazzy]
      BR[pulsert_bridge_node]
      FILT[imu_filter_madgwick]
      EKF[robot_localization EKF]
      LID[LiDAR driver]
      SLAM[slam_toolbox]
      NAV[Nav2]
      WS[WebSocket gateway - kept]
    end
    subgraph LAP[Laptop]
      RVIZ[RViz2]
      VSLAM[Visual SLAM / heavy nodes]
    end
    IMU --> BR
    ENC --> BR
    BR -- /imu/data_raw --> FILT --> EKF
    BR -- /odom --> EKF
    EKF -- /odometry/filtered, TF --> SLAM
    LID -- /scan --> SLAM
    SLAM -- /map --> NAV
    NAV -- /cmd_vel --> BR
    BR --> WS
    PI <-. DDS over Wi-Fi/Ethernet .-> LAP
```

The WebSocket dashboard **stays**: it remains your RTOS-health view while ROS 2 handles robotics.
Do not let ROS 2 replace the MCU watchdog: `/cmd_vel` is just another *intent* source.

## Stage plan

### Stage A: ROS 2 base (2–3 weeks)

- [ ] Install `ros-jazzy-ros-base` plus `ros-dev-tools`; create a `colcon` workspace in `~/ros2_ws`
- [ ] Package `pulsert_bridge`: Python node reusing `bridge/protocol.py`
  - Publishes `sensor_msgs/Imu` on `/imu/data_raw` (SI units, covariance filled), `sensor_msgs/MagneticField` on `/imu/mag`
  - Subscribes `geometry_msgs/Twist` on `/cmd_vel` → `VEL_CMD` (or MOTOR) frames with the same rate limit and clamp as the dashboard path
  - Diagnostics: publish VITALS as `diagnostic_msgs/DiagnosticArray` (stack HWM, jitter, link loss). **Your RTOS observability becomes ROS-native.**
- [ ] URDF of the tracked robot (`base_link`, `imu_link`, `laser`), `robot_state_publisher`
- [ ] Follow REP-103 (x forward, y left, z up) and REP-105 (`map → odom → base_link`)
- [ ] `imu_filter_madgwick` → `/imu/data`
- [ ] Gate: `ros2 topic hz /imu/data_raw` ≈ 100 Hz; `ros2 topic echo /diagnostics` shows live stack HWM; teleop from `teleop_twist_keyboard` drives the tracks and the MCU watchdog still stops them when the node is killed

### Stage B: Odometry and localization (2–3 weeks)

- [ ] MCU publishes encoder counts (Phase 10 `ODOM` frame); node integrates differential-drive odometry with a **slip-corrected yaw** (blend gyro yaw)
- [ ] `robot_localization` EKF fusing wheel odometry (x, y velocity) and IMU (yaw rate, optionally absolute yaw)
- [ ] Tune covariances on real floor runs: drive a 2 m square, measure closure error
- [ ] Gate: closed-loop square returns within ~10 % of the path length before SLAM

Tracked robots slip a lot when turning. Treat wheel odometry as **a hint** and let the EKF weigh the gyro more heavily in yaw.

### Stage C: 2D LiDAR SLAM (3–4 weeks)

- [ ] Add a 2D LiDAR on a rigid mount, driver node publishing `/scan`
- [ ] `slam_toolbox` in `online_async` mode for mapping (save maps with `map_saver_cli`)
- [ ] Check CPU: `htop` should stay below ~70 % overall; reduce scan rate/resolution if not
- [ ] Optional: Nav2 with the saved map; start with tiny, slow goals
- [ ] Gate: build a room map, drive back to the start, loop closure visible in RViz on the laptop

### Stage D: Visual SLAM / VO (open-ended)

Choose **one** path and measure CPU before expanding:

| Path | Hardware | Where it runs | Comment |
|---|---|---|---|
| Visual odometry feeding the EKF | USB camera (global-shutter preferred) | Pi, low res | Easiest; use as an extra odometry source |
| RGB-D SLAM (RTAB-Map style) | Depth camera (USB 3 on the Pi's blue ports) | Pi at reduced rate, or laptop | Good maps; CPU-hungry |
| Monocular/stereo ORB-style SLAM | One/two cameras | Laptop (stream images over DDS) | Pi only publishes images |

Practical tips:

- Compress image topics, lower resolution/FPS first, and use `ros2 topic bw` to watch Wi-Fi load.
- Use a **wired Ethernet** link to the laptop during mapping if Wi-Fi drops frames.
- Time sync matters: run `chrony` on the Pi (already in the GUIDE's package list) and on the laptop.
- Camera on Ubuntu Pi: USB UVC cameras are the least painful; the CSI camera stack on Ubuntu may need extra work.

## What to keep from the RTOS work

| PulseRT piece | Reused as |
|---|---|
| `bridge/protocol.py` + tests | The driver layer inside `pulsert_bridge` |
| Vitals telemetry | `/diagnostics` and a ROS-health RViz panel |
| MCU watchdog and safety layers | Unchanged; still the last line of defence for `/cmd_vel` |
| Measurement discipline | Measure topic latency/jitter the same way; compare `rclpy` vs MCU timing |

## Pi 4 resource budget (plan, then measure)

| Component | CPU target | RAM target |
|---|---|---|
| Bridge node + WebSocket | < 10 % | < 150 MB |
| EKF + TF + filter | < 10 % | < 100 MB |
| LiDAR driver | < 5 % | < 50 MB |
| `slam_toolbox` | 20–40 % | 300–600 MB |
| Visual stage (if on Pi) | the remainder | < 1 GB |
| OS + services | ~ 5 % | ~ 400 MB |

Watch `free -h`: with no swap you will hit the OOM killer instead of slowing down. Keep zram enabled.

## Learning goals

ROS 2 graph model, QoS and DDS discovery, TF2 and frame conventions, sensor fusion (EKF), SLAM front-end vs back-end,
loop closure, costmaps and planning. See [`learning/06`](learning/README.md#module-6--ros-2-and-slam-primer) for the primer and exercises.
