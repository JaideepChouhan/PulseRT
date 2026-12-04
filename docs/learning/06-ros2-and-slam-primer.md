# Module 6 — ROS 2 and SLAM Primer

**Goal:** understand enough ROS 2, TF, state estimation and SLAM to plug PulseRT into them and to debug what goes wrong.
**Pairs with:** GUIDE Phase 12 and [FUTURE_ROS2_SLAM.md](../FUTURE_ROS2_SLAM.md). **Time:** 2–3 weeks.

## Contents
1. [ROS 2 in one page](#1-ros-2-in-one-page)
2. [Communication: topics, services, actions, QoS](#2-communication-topics-services-actions-qos)
3. [Frames and TF2](#3-frames-and-tf2)
4. [Sensor fusion and the EKF](#4-sensor-fusion-and-the-ekf)
5. [SLAM concepts](#5-slam-concepts)
6. [Navigation stack overview](#6-navigation-stack-overview)
7. [Running it on a Pi 4](#7-running-it-on-a-pi-4)
8. [Debugging toolbox](#8-debugging-toolbox)
9. [Exercises](#9-exercises)

---

## 1. ROS 2 in one page

ROS 2 is **middleware plus tools**: processes ("nodes") exchange typed messages over a publish/subscribe graph (DDS underneath).
It is *not* a real-time OS. It gives you drivers, message types, visualization and algorithms, so you stop rewriting plumbing.

| Concept | Meaning | PulseRT example |
|---|---|---|
| **Node** | A process doing one job | `pulsert_bridge`, `ekf_node`, `slam_toolbox` |
| **Topic** | Named, typed stream | `/imu/data_raw` (`sensor_msgs/Imu`) |
| **Message** | Typed data | `geometry_msgs/Twist` |
| **Service** | Request/response | "calibrate IMU" |
| **Action** | Long-running goal with feedback | "navigate to pose" |
| **Parameter** | Runtime config of a node | EKF covariances |
| **Launch file** | Starts a set of nodes | `bringup.launch.py` |
| **Package / workspace** | Build unit / `colcon` workspace | `~/ros2_ws/src/pulsert_bridge` |

**Jazzy Jalisco** is a long-term-support release targeting **Ubuntu 24.04**, which is what your Pi runs.

Minimal Python publisher:

```python
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class ImuPub(Node):
    def __init__(self):
        super().__init__("pulsert_imu")
        self.pub = self.create_publisher(Imu, "imu/data_raw", 50)
        self.create_timer(0.01, self.tick)
    def tick(self):
        m = Imu(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = "imu_link"
        # fill orientation_covariance, angular_velocity, linear_acceleration ...
        self.pub.publish(m)

rclpy.init(); rclpy.spin(ImuPub())
```

## 2. Communication: topics, services, actions, QoS

**QoS** (quality of service) must be *compatible* between publisher and subscriber or no data flows. Common profiles:

| Profile | Reliability | Durability | Use |
|---|---|---|---|
| Sensor data | Best effort | Volatile | IMU, LiDAR, camera (drops are fine, latency matters) |
| Default | Reliable | Volatile | Commands, most things |
| Map-like | Reliable | Transient local | `/map` so late subscribers still get it |

"I publish but nothing receives" → check QoS with `ros2 topic info -v /topic`.

**DDS discovery** over Wi-Fi uses multicast; if your laptop and Pi can't see each other, check `ROS_DOMAIN_ID`, firewalls, and
multicast support on the AP. Set `ROS_LOCALHOST_ONLY` appropriately and consider a fixed DDS peer configuration.

## 3. Frames and TF2

TF is a **tree** of coordinate frames, with a transform (translation + rotation) on each edge, changing over time.

```text
map ──(SLAM)──▶ odom ──(EKF/odometry)──▶ base_link ──▶ imu_link
                                                  ├──▶ laser
                                                  └──▶ camera_link
```

| Frame | Meaning | Property |
|---|---|---|
| `map` | World frame | Globally consistent; can **jump** when SLAM corrects |
| `odom` | Local frame from odometry | **Smooth** but drifts forever |
| `base_link` | Robot body centre | Rigidly attached to the robot |
| `imu_link`, `laser` | Sensor frames | Fixed transforms from the URDF (measure them!) |

Conventions: **REP-103** (units SI, x forward, y left, z up, right-handed) and **REP-105** (the frame tree above). Violating
them is the #1 source of "the map is mirrored/rotated" bugs.

If an IMU is not mounted at `base_link`'s origin, give the **static transform** in the URDF/launch; do not "fix" values in code.

## 4. Sensor fusion and the EKF

No single sensor is trustworthy: wheels slip, gyros drift, magnetometers are corrupted, LiDAR is sparse. Fusion weighs each
by its uncertainty.

**Kalman filter idea:** maintain a **state estimate** `x` and **covariance** `P` (uncertainty).

```text
Predict:  x ← f(x, u)         P ← F P Fᵀ + Q     (Q = process noise: how much we distrust the model)
Update:   K = P Hᵀ (H P Hᵀ + R)⁻¹               (R = measurement noise: how much we distrust the sensor)
          x ← x + K (z − h(x))   P ← (I − K H) P
```

- Large **R** → sensor ignored more. Large **Q** → model trusted less.
- **EKF** linearizes nonlinear `f`, `h` each step; `robot_localization` implements this for mobile robots.

PulseRT fusion plan:

| Input | Use | Trust |
|---|---|---|
| Wheel odometry | `vx`, `vy`≈0 velocities | Good for speed, poor for yaw on tracks |
| IMU gyro z | Yaw rate | Good short-term |
| IMU accel | Usually *not* fused for position (double integration explodes) | — |
| Magnetometer | Optional absolute yaw | Often distrusted near motors |

Fill **covariances honestly**: estimate IMU noise from a still recording (variance of each axis) and wheel odometry from a
repeated square-path test. Wrong covariances are the usual reason an EKF "does something weird".

## 5. SLAM concepts

SLAM: build a map while localizing in it, with neither given in advance. Two intertwined problems:

| Part | Job |
|---|---|
| **Front-end** | Process sensor data into constraints: scan matching (LiDAR) or feature tracking (camera) → relative motion |
| **Back-end** | Optimize all poses/landmarks to be globally consistent (pose-graph optimization, bundle adjustment) |
| **Loop closure** | Recognize a place visited before; add a constraint; the whole map snaps into consistency |

| Flavour | Sensor | Output | Pi 4 fit |
|---|---|---|---|
| 2D LiDAR SLAM (`slam_toolbox`) | 2D laser | Occupancy grid | Good |
| Visual odometry | Camera | Relative motion only | Marginal |
| Visual SLAM (ORB-style, RGB-D/RTAB-Map style) | Camera / depth | Sparse or dense map | Heavy; offload |

Why SLAM fails (know these):

- **Feature-poor** environment (long corridor for LiDAR, blank wall for cameras)
- **Fast rotation** (motion blur, scan skew): tracked robots spin abruptly; slow your turns
- **Wrong timestamps/TF** between sensor and robot
- **Dynamic objects** (people)
- **Scale** (monocular camera has no metric scale without help; fuse the IMU/odometry)
- **CPU starvation** → dropped frames → tracking lost

## 6. Navigation stack overview

Nav2 stitches together: **map server** → **localization (AMCL)** or SLAM → **global planner** (path on the map) → **controller** (follows the path, outputs `/cmd_vel`) → **costmaps** (inflate obstacles) → **behavior tree** (recovery behaviors).

For PulseRT: Nav2 outputs `/cmd_vel`; your bridge node converts it into MCU frames. The MCU watchdog still stops the robot if Nav2 or the Pi dies. Start with tiny goals and a person at the kill switch.

## 7. Running it on a Pi 4

- Use `ros-base` (no GUI). Run RViz on the laptop.
- Lower rates: 100 Hz IMU is fine; LiDAR 5–10 Hz; camera 10–15 fps at ≤ 640×480.
- Prefer **best-effort** QoS for sensor topics.
- Monitor: `htop`, `ros2 topic hz`, `ros2 topic bw`; CPU < 70 % total leaves headroom.
- Enable zram swap; the OOM killer is merciless without swap.
- Keep the WebSocket dashboard running: it shows MCU health regardless of ROS state.

## 8. Debugging toolbox

| Command | Use |
|---|---|
| `ros2 node list` / `ros2 topic list -t` | What exists, with types |
| `ros2 topic hz /imu/data_raw` | Actual rate |
| `ros2 topic echo /imu/data_raw --once` | Inspect a message |
| `ros2 topic info -v /scan` | QoS of publishers and subscribers |
| `ros2 run tf2_tools view_frames` | PDF of the TF tree |
| `ros2 run tf2_ros tf2_echo map base_link` | Live transform between two frames |
| `ros2 bag record -a` / `ros2 bag play` | Record and replay data: **develop SLAM offline from bags** |
| `rqt_graph` | Visual node/topic graph |
| `ros2 doctor` | Environment sanity check |

Workflow tip: record a bag of a drive, then tune the EKF and SLAM parameters by replaying it repeatedly. This is faster and safer than driving every time.

## 9. Exercises

**E1.** Write the `pulsert_bridge` node: `/imu/data_raw` at 100 Hz. Verify with `ros2 topic hz`.

**E2.** Create a URDF with `base_link`, `imu_link`, `laser`. Show the TF tree. Intentionally rotate `imu_link` 90° and watch the orientation in RViz go wrong, then fix it with the transform.

**E3.** Record a still bag, compute IMU noise variances, put them in the covariance fields.

**E4.** Fuse wheel odometry + gyro in `robot_localization`. Drive a 2 m square 5 times; plot raw odometry vs EKF output.

**E5.** Break QoS compatibility on purpose (reliable subscriber vs best-effort publisher) and diagnose with `ros2 topic info -v`.

**E6.** Run `slam_toolbox`; build a map of one room; close a loop; save the map. Then drive faster and spin quickly to provoke failure and explain it.

**E7.** Publish the MCU VITALS as `diagnostic_msgs/DiagnosticArray`; display stack HWM in `rqt_robot_monitor`.

**E8.** Measure CPU and RAM per node (`top -H`, `ros2 topic bw`); fill the resource budget table in FUTURE_ROS2_SLAM.md.

### Checkpoint questions
1. Why does `odom → base_link` have to be smooth while `map → odom` may jump?
2. What happens to an EKF if you set the measurement covariance too small?
3. Why can't you fuse accelerometer data into position naively?
4. What does loop closure do, and what ruins it?
5. Why keep the MCU watchdog active even when Nav2 is "in control"?
