<div align="center">

# m20_ros2

**ROS 2 Foxy packages for the DEEP Robotics Lynx M20 wheel-legged quadruped (the older M20, not
the M20 S): a driver over the robot's plain TCP/UDP JSON protocol and its `/NAV_CMD` topic for
speed commands, odometry, IMU, joints, battery, charging and the stand, sit, gait and
emergency-stop commands, a URDF with the documented sensor frames, and one bringup launch.**

[![CI](https://github.com/DarmawanRobotics/m20_ros2/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/m20_ros2/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Foxy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/foxy/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-20.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/20.04/)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Robot](https://img.shields.io/badge/robot-DEEP%20Robotics%20Lynx%20M20-1F9E93)
[![Dharma](https://img.shields.io/badge/runs-Dharma-4FD1C5)](https://github.com/DarmawanRobotics/Dharma)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Features](#features) · [System](#system) · [Install](#install) · [Usage](#usage) ·
[Interfaces](#interfaces) · [Dharma](#dharma) · [Safety](#safety) ·
[Verify on the robot](#verify-on-the-robot) · [Develop](#develop)

</div>

---

The packages follow the Dharma robot driver contract v1: an application stack such as
[Dharma](https://github.com/DarmawanRobotics/Dharma) drives the M20 exactly as it drives any other
robot, through `cmd_vel`, `odom`, `imu`, `battery`, `diagnostics`, `charge_state` and one
`std_srvs/Trigger` service per robot command. The vendor's navigation, remote and app are not
used: the robot's motion host runs locomotion (and the vendor's auto-charge), the robot's user
computer runs this driver and Dharma.

Written from DEEP Robotics' Software Development Guide V1.3.1-0 (robot system V1.2.0.1) and
Hardware Parameters V1.0.4-0 of the Lynx M20, without a robot at hand: everything only the robot
can confirm is in [Verify on the robot](#verify-on-the-robot).

## Features

**Driver** (`m20_driver`)
- Talks the M20's "Inspection Communication Protocol" to the motion host: 16-byte frames
  (`EB 91 EB 90`, length, message ID, JSON, 7 reserved bytes), JSON `PatrolDevice` messages with
  the M20's decimal codes, over plain TCP (port 30001, the default) or UDP (port 30000). The M20
  has no encryption.
- Heartbeat (`100`/`100`) at 2 Hz; the robot's status reports (basic 2 Hz, motion 10 Hz, device
  2 Hz, abnormal 2 Hz) become `odom`, `joint_states`, `battery`, `charge_state` and
  `diagnostics`. `/IMU` is republished as `imu` in `imu_link`.
- `cmd_vel` → the robot's `/NAV_CMD` topic at 10 Hz (`drdds/msg/NavCmd`, m/s and rad/s, the
  M20's only real-unit velocity input; Navigation usage mode), clamped to `max_vx`, `max_vy`,
  `max_wz` (the guide gives no range: 1.0 m/s, 0.5 m/s, 1.0 rad/s by default); zero after
  `cmd_timeout`. Optionally the protocol's axis command instead (`velocity_via: axis`,
  normalized by the measured full-stick speeds, Regular usage mode).
- `stand_up` does every vendor step (usage mode, stand, RL control, flat agile gait `0x3002`);
  `sit_down`, `emergency_stop` (MotionParam 2, the M20's settable soft emergency stop),
  `control_right`, `dock` and `undock` (the vendor's auto-charge), `flat_gait` and `stairs_gait`.
  The M20 answers no control request: the driver checks each step in the status reports.
- Starts without the robot, reconnects by itself, sends zero and closes on shutdown.
- The protocol (framing, JSON, state, TCP/UDP/TLS transport, client, velocity and odometry logic)
  is a ROS-free C++ library (`deep_protocol`) with gtests: frames, the guide's JSON, and a fake
  robot over TCP, UDP and TLS.

**Description** (`m20_description`)
- xacro URDF: DEEP Robotics' M20 body, 16 joints (HipX, HipY, Knee, Wheel per leg) and meshes
  from [deep_robotics_model](https://github.com/DeepRoboticsLab/deep_robotics_model) (`M20/urdf`,
  BSD 3-Clause), with the IMU, both LiDARs and the cameras at the positions of the Hardware
  Parameters.

**Bringup** (`m20_bringup`)
- One launch: the driver and `robot_state_publisher`. The LiDAR and IMU are the robot's own
  topics (`/LIDAR/POINTS`, `/IMU`); no sensor driver is started here.

## System

| Part | Address |
|---|---|
| Motion host (AOS): the protocol server | `10.21.31.103` (USB network); UDP `30000`, TCP `30001`. Also `10.21.33.103`, `10.21.32.103` |
| Navigation host (NOS): the vendor navigation, turned off | `10.21.31.106` (also `10.21.33.106`); SSH `user` |
| General host (GOS), M20 Pro only | `10.21.31.104` (also `10.21.34.104`); SSH `user` |
| User computer: these packages and Dharma | on `10.21.31.0/24`: the GOS on the M20 Pro; on the M20 (no GOS) the NOS with its vendor navigation off, or an external computer on the payload Ethernet port. Ubuntu 20.04, ROS 2 Foxy |
| Front and rear LiDAR | `10.21.33.201`, `10.21.33.202`; one cloud `/LIDAR/POINTS` from the robot |
| DCU | `10.21.32.121` |
| Wi-Fi | `10.21.41.1/24` (SSID `CA9B_NO.<serial>_5G`) |

The driver needs the motion host's protocol port and the robot's ROS 2 graph (`/NAV_CMD`,
`/IMU`). The guide sources `/opt/robot/scripts/setup_ros2.sh` before using the robot's topics and
takes root (`su`) for them; `/LIDAR/POINTS` needs `multicast-relay.service` and reaches other
hosts only through DEEP Robotics support.

## Packages

| Package | Holds |
|---|---|
| [`m20_driver`](m20_driver) | `m20_driver_node`, the `deep_protocol` library and its tests, `config/m20_driver.yaml` |
| [`m20_description`](m20_description) | xacro URDF (DEEP Robotics' M20 body and meshes, the sensor frames), RViz view |
| [`m20_bringup`](m20_bringup) | `bringup.launch.py`: driver + `robot_state_publisher` |
| [`drdds`](drdds) | the robot's `drdds/msg/NavCmd` (and its parts) as the guide prints them, for `velocity_via: topic` |

`include/deep_protocol`, `src/deep_protocol`, `src/driver_node.cpp` and `test/` of the driver
are shared with [s10_ros2](https://github.com/DarmawanRobotics/s10_ros2) and
[m20s_ros2](https://github.com/DarmawanRobotics/m20s_ros2) (`deep_protocol`), adapted for Foxy
(Ubuntu 20.04: GCC 9, OpenSSL 1.1, nlohmann-json 3.7, rclcpp Foxy) and for the M20's older
protocol dialect: the model table (`model: m20`) picks the codes, the framing, the transport and
the velocity path; the `s10` and `m20s` entries are kept.

## Install

On the robot's user computer: Ubuntu 20.04 with ROS 2 Foxy.

```bash
sudo apt install libssl-dev nlohmann-json3-dev ros-foxy-xacro ros-foxy-robot-state-publisher
mkdir -p ~/vendor_ws/src && cd ~/vendor_ws/src
git clone https://github.com/DarmawanRobotics/m20_ros2.git
cd .. && source /opt/ros/foxy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to m20_bringup
```

`drdds` builds by default (`velocity_via: topic`). Where the robot's own `drdds` is installed
(the NOS: `ros2 interface show drdds/msg/NavCmd` after `source /opt/robot/scripts/setup_ros2.sh`),
use that one and leave this package out (`--packages-skip drdds`): two `drdds` in one
environment shadow each other. Without any `drdds` (`velocity_via: axis` only):

```bash
DEEP_WITHOUT_DRDDS=1 colcon build --packages-up-to m20_bringup --packages-skip drdds \
  --cmake-args -DWITH_DRDDS=OFF
```

## Usage

```bash
source /opt/robot/scripts/setup_ros2.sh   # on a robot host: the robot's ROS 2 environment
source ~/vendor_ws/install/setup.bash
ros2 launch m20_bringup bringup.launch.py                       # namespace m20, TCP 30001
ros2 launch m20_bringup bringup.launch.py transport:=udp        # UDP 30000
ros2 launch m20_driver m20_driver.launch.py namespace:=m20       # the driver only
ros2 launch m20_description display.launch.py                   # the URDF in RViz, no robot
```

Try it in an open area, a hand on the remote's emergency stop:

```bash
ros2 service call /m20/stand_up std_srvs/srv/Trigger
ros2 topic pub -r 10 /m20/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"   # Ctrl-C: stops
ros2 service call /m20/sit_down std_srvs/srv/Trigger
```

| `bringup.launch.py` argument | Default | |
|---|---|---|
| `namespace` | `m20` | the driver's topics and services, and `robot_state_publisher` |
| `robot_ip` | `10.21.31.103` | motion host |
| `transport` | `tcp` | `tcp` or `udp` |
| `params_file` | `m20_driver/config/m20_driver.yaml` | driver parameters |
| `use_driver`, `use_description` | `true` | start the driver, `robot_state_publisher` |
| `xacro_args` | | e.g. `imu_rpy:="1.57 1.57 0"` |

## Interfaces

**Dharma robot driver contract v1.** Relative to the namespace (default `m20`):

| Name | Type | Notes |
|---|---|---|
| `cmd_vel` (sub) | `geometry_msgs/Twist` | body frame; clamped to `max_vx`, `max_vy`, `max_wz`; zero after `cmd_timeout`, then nothing; ignored while control is not held |
| `odom` | `nav_msgs/Odometry` | 50 Hz; `odom` → `base_link`; twist from the motion report (`LinearX`, `LinearY`, `OmegaZ`), pose integrated (heading from the IMU); covariances set; no TF unless `publish_tf` |
| `imu` | `sensor_msgs/Imu` | `/IMU` (200 Hz) republished in `imu_link` |
| `battery` | `sensor_msgs/BatteryState` | 1 Hz; voltage, percentage, temperature (mean of the two batteries); CHARGING while charging; `present` false without the link |
| `joint_states` | `sensor_msgs/JointState` | 10 Hz, names as in the URDF; HipX, HipY, Knee angles; the wheels: the reported speed as `velocity`, the angle integrated from it |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz, status `m20/driver`: `connected`, `control`, `mode`, `faults`, `model`, `firmware` (and `transport`, `velocity_via`, `direction`, `charge`, `messages_received`) |
| `charge_state` | `std_msgs/String` | latched; `idle`, `docking`, `charging`, `undocking`, `error` |
| `stand_up` (srv) | `std_srvs/Trigger` | Navigation usage mode, stand, RL control (sent when the robot stays in "stand" for 4 s), flat agile gait `0x3002` |
| `sit_down` (srv) | | zero, then sit |
| `emergency_stop` (srv) | | zero, then MotionParam `2` (Soft Emergency Stop); always accepted; without the link `success: false`: use the hardware stop |
| `control_right` (srv) | | the protocol has no control arbitration: sets the usage mode, message `no arbitration ...` |
| `dock`, `undock` (srv) | | the vendor's auto-charge: start (`Charge` 1), stop (`Charge` 0) |
| `flat_gait`, `stairs_gait` (srv) | | gaits `0x3002`, `0x3003` (axis path: `0x1001`, `0x1003`); refused while the robot moves (the guide: switch only when stopped, and before the stairs) |

**Control.** `/NAV_CMD` acts only in the robot's Navigation usage mode (the axis command only in
Regular mode), so the driver holds control while it has the link, the robot reports the usage
mode of the velocity path, and the robot's forward direction is the default (`Direction` 0:
"Back", set on the remote or app, makes the e-stop side forward and turns `cmd_vel` around).
`stand_up` and `control_right` set the usage mode. Without control `cmd_vel` is dropped,
`diagnostics` is WARN, and the gait services refuse. A vendor remote or app that switches the
mode takes control away.

**No answers.** The M20 answers no control request (the M20 S does, with an `ErrorCode`). Each
service step is sent and then checked in the 2 Hz basic status: the usage mode, the motion state,
the gait or the charge state must show it within `request_timeout` (3 s), or the service answers
`success: false` with `not confirmed by the robot's status report`.

**Behaviour.**
- Starts without the robot: logs once (`waiting for the robot`), `diagnostics` ERROR with
  `connected: false`, retries every `reconnect_period`.
- Link lost (no status report for `link_timeout`, 1 s): the command is dropped, `diagnostics`
  ERROR, reconnects by itself; no stale command is sent after the reconnect.
- The driver never moves the robot on its own; only `cmd_vel` and the services move it.
- SIGINT / SIGTERM: one zero velocity, then the connection closes (Foxy: the node handles the
  signals itself, so the zero goes out while ROS is still up).
- One control connection: run one driver per robot, and no other protocol client or `/NAV_CMD`
  publisher (the vendor `planner`) that commands.

<details>
<summary><b>m20_driver_node: parameters</b> (<a href="m20_driver/config/m20_driver.yaml">m20_driver.yaml</a>)</summary>

| Parameter | Default | Meaning |
|---|---|---|
| `model` | `m20` | `m20`, `m20s` or `s10`: protocol dialect, codes, ports, limits, joint names |
| `robot_ip`, `port` | `10.21.31.103`, `0` | motion host; `0`: the model's port (TCP 30001, UDP 30000) |
| `transport` | `tcp` | `tcp` or `udp` (`tls` for the S10 and M20 S) |
| `tls_verify`, `tls_ca_file` | `false`, empty | `tls` only |
| `heartbeat_rate` | `2.0` | Hz, at least 1 |
| `link_timeout`, `reconnect_period`, `connect_timeout` | `1.0`, `1.0`, `2.0` | s |
| `request_timeout`, `stand_timeout` | `3.0`, `15.0` | s: a command shown in the status report; standing |
| `velocity_via`, `nav_cmd_topic` | `topic`, `/NAV_CMD` | `topic` or `axis` (`protocol` for the S10 and M20 S) |
| `axis_full_scale_vx`, `_vy`, `_wz` | `0.0` | `axis` only: the robot's speed at full stick (m/s, m/s, rad/s), measured; `0`: `axis` refuses to start |
| `control_frequency` | `20.0` | Hz, axis commands (`topic`: 10 Hz) |
| `cmd_timeout`, `zero_hold` | `0.5`, `1.0` | s without `cmd_vel` before zero; s of zeros before the driver stops sending |
| `max_vx`, `max_vy`, `max_wz` | `1.0`, `0.5`, `1.0` | the clamp (conservative: the guide gives no range) |
| `odom_frame`, `base_frame`, `publish_tf`, `odom_rate` | `odom`, `base_link`, `false`, `50.0` | |
| `odom_yaw_source` | `imu` | `imu`: heading from the IMU orientation; `integrate`: from the yaw rate |
| `imu_source`, `imu_input_topic`, `imu_frame` | `topic`, `/IMU`, `imu_link` | `protocol`: 10 Hz orientation and yaw rate from the motion report (no acceleration on the M20), where `/IMU` is not visible; `none` |
| `joint_names` | 16 names | MotorStatus order: LF, RF, LB, RB × HipX, HipY, Knee, Wheel |

</details>

<details>
<summary><b>What the driver sends</b></summary>

| Request | Type | Command | Items |
|---|---|---|---|
| heartbeat | `100` | `100` | |
| usage mode | `1101` | `5` | `Mode`: 1 Navigation (`axis`: 0 Regular) |
| motion state | `2` | `22` | `MotionParam`: 1 stand, 17 RL control, 4 sit, 2 soft emergency stop |
| gait | `2` | `23` | `GaitParam`: `0x3002` flat, `0x3003` stairs (agile; `axis`: `0x1001`, `0x1003`) |
| axis command (`axis` only) | `2` | `21` | `X`, `Y`, `Yaw` in -1..1 of the full-stick speed; `Z`, `Roll`, `Pitch` 0 |
| autonomous charging | `2` | `24` | `Charge`: 1 start, 0 stop (2, the forced reset, is never sent) |
| `/NAV_CMD` (`topic`, ROS 2) | `drdds/msg/NavCmd` | | `data.x_vel`, `data.y_vel` (m/s), `data.yaw_vel` (rad/s), 10 Hz |

The robot pushes: basic status `1002`/`6`, motion status `1002`/`4`, device status `1002`/`5`,
abnormal status `1002`/`3` (`errorCode`, `component`; the driver names the guide's 0x8xxx codes).

</details>

**The robot's own topics.** `/LIDAR/POINTS` (`sensor_msgs/PointCloud2`, 10 Hz; one topic for
the front and rear LiDAR, so presumably merged) stays as the robot publishes it: Dharma's robot
folder points at it. `/IMU` (`sensor_msgs/Imu`, 200 Hz) is republished as `imu`. `/MOTION_INFO`,
`/MOTION_STATE`, `/GAIT` and `/CHARGE_STATUS` are not used (the protocol reports and sets the
same).

**Vendor navigation off.** The guide's appendix 2, "Robot Service Status Inquiry and Management
Method": `sudo systemctl stop <name>.service` stops a service now, `sudo systemctl disable
<name>.service` keeps it off at boot, and every OTA update resets the auto-start settings to the
factory defaults (disable again after each update). For this driver:
- `planner` (the built-in planner) publishes on `/NAV_CMD` too: stop and disable it.
- `localization` (and the other vendor navigation services, M20 Pro) may be stopped to save
  resources; the vendor navigation is then gone.
- Keep `basic_server` (`/NAV_CMD` needs it), `rl_deploy` (motion), `multicast-relay`
  (`/LIDAR/POINTS`) and `charge_manager` (the auto-charge behind `dock`; the guide: do not publish
  `/NAV_CMD` while it docks, which the driver does not: `dock` stops the command first).

## Dharma

The robot's config folder is [`dharma_robots/m20`](https://github.com/DarmawanRobotics/dharma_robots/tree/main/m20):
namespace `m20`, the footprint from the guide and conservative limits (the braking values still
to measure), the LiDAR `/LIDAR/POINTS` (`pointcloud2`), the IMU `/m20/imu`, and the driver's
`odom` as odometry (`method: external`, `mode: topic`: Dharma's localization turns it into
`odom → base_link`, so the driver keeps `publish_tf: false`).

```bash
# this workspace first, then Dharma's
VENDOR_SETUP=$HOME/vendor_ws/install/setup.bash
source $VENDOR_SETUP && source ~/dharma/install/setup.bash
ros2 launch dharma_bringup robot.launch.py config:=$HOME/dharma_robots/m20 robot_driver:=m20_bringup
```

`robot_driver:=m20_bringup` starts this bringup with `namespace:=m20`; leave it out when the
bringup runs as its own service. At boot, `~/dharma/scripts/setup.sh install service` with
`DHARMA_ROBOT_CONFIG=$HOME/dharma_robots/m20` and `VENDOR_SETUP` as above (the
[dharma_robots README](https://github.com/DarmawanRobotics/dharma_robots#start-at-boot)).
Check the running driver with `scripts/check_driver.py --namespace m20` in Dharma.

## Safety

- The robot's hardware emergency stop and the vendor remote stay in reach: the driver's
  `emergency_stop` is a soft stop sent over the network.
- Before the first run with Dharma, verify the command timeout on the robot: stand it up, send
  `cmd_vel` for a second, stop sending, and watch it stop within `cmd_timeout` (0.5 s). Repeat
  with the link pulled (Ethernet unplugged, and with the driver killed): the robot must stop on
  its own when `/NAV_CMD` goes silent (the guide does not say after how long: measure it).
- Switch gaits only when the robot stands still, and to `stairs_gait` before the stairs, never
  on them (the guide's rule; the driver refuses while it moves).
- `Charge` 2 (forced charging reset) cuts the charging current; the driver never sends it.
- `velocity_via: axis` scales by `axis_full_scale_*`: a value below the robot's real full-stick
  speed makes the robot faster than commanded. Measure first; the driver does not start the axis
  path without them.

## Verify on the robot

Written from the guides only. On the first robot, check and note:

- [ ] Which computer runs the packages: the GOS `10.21.31.104` (M20 Pro), the NOS
      `10.21.31.106`, or an external computer; Ubuntu 20.04 and ROS 2 Foxy there.
- [ ] The robot's ROS 2 environment (`/opt/robot/scripts/setup_ros2.sh`: RMW, domain ID, DDS
      profile) and whether `su` is needed: `/IMU`, `/NAV_CMD` and `/LIDAR/POINTS` visible on the
      user computer as the user that runs the driver.
- [ ] TCP `10.21.31.103:30001` connects; status reports arrive on the connection that sends the
      heartbeat; `transport: udp` (`30000`) works the same.
- [ ] Frames: 7 reserved header bytes accepted; long reports (device status) in one frame; the
      `Time` field without milliseconds accepted.
- [ ] The codes: usage mode `1101/5`, motion state `2/22`, gait `2/23`, charge `2/24` take effect
      (seen in the basic status within 3 s); whether the robot answers any of them.
- [ ] `stand_up`: Stand (1), then whether RL control (17) comes by itself or needs the driver's
      request after 4 s; then the gait `0x3002` in Navigation mode.
- [ ] `/NAV_CMD`: the robot's `drdds/msg/NavCmd` layout matches this package's (`ros2 interface
      show drdds/msg/NavCmd` on the robot), the robot moves on it at 10 Hz in Navigation mode,
      +x forward, +y left, +yaw counter-clockwise, m/s and rad/s, and stops on zero.
- [ ] How long the robot keeps moving when `/NAV_CMD` stops (driver killed, link pulled).
- [ ] With `planner` stopped, nothing else publishes `/NAV_CMD` (`ros2 topic info /NAV_CMD`).
- [ ] Motion report `LinearX`, `LinearY`, `OmegaZ`: body frame, units, signs (`odom` follows a
      measured 2 m straight run and a 90° turn).
- [ ] `/IMU` orientation holds a yaw (`odom_yaw_source: imu`), counter-clockwise positive;
      else `integrate`.
- [ ] IMU mounting: the manual gives no rotation (`imu_rpy` 0 0 0) and DEEP Robotics' URDF has
      no IMU frame. Compare `/IMU` gravity and yaw rate with the robot standing level.
- [ ] `/LIDAR/POINTS` header `frame_id` (`ros2 topic echo /LIDAR/POINTS` and read
      `header.frame_id`): add it to the URDF if it is not one of its frames, and write it in the
      Dharma robot folder (`sensors.lidar.main.frame`).
- [ ] LiDAR mounting: the manual gives positions only; the frames are parallel to `base_link`.
      Check against the cloud, and that `/LIDAR/POINTS` holds both LiDARs.
- [ ] Joint report: HipX, HipY, Knee in radians in the order of the manual; the wheels as speed
      in rad/s (the guide), not angle.
- [ ] `BatteryLevel` in % (0..100); `charge` per battery; `BatteryList[0]` rear, `[1]` front.
- [ ] `Charge` 5 is "on the dock, no current" (mapped to `error`); `undock` (Charge 0) makes the
      robot leave the dock (`undocking`).
- [ ] The velocity limits of the M20 (not in the guide): raise `max_vx`, `max_vy`, `max_wz` only
      to what the robot accepts.
- [ ] Abnormal report: `errorCode` and `component` as in the guide; the list empties when the
      fault clears.
- [ ] Soft emergency stop (MotionParam `2`): what the robot does, and standing again with
      `stand_up`.
- [ ] `Direction` in the basic status (0 front): the driver refuses `cmd_vel` while it is 1.
- [ ] The robot accepts commands from the driver while the vendor remote is on, and whether the
      remote takes over (no arbitration is documented).
- [ ] Sleep: the robot does not fall asleep while the driver sends the heartbeat.
- [ ] With the vendor navigation services stopped, `dock` still docks.
- [ ] `velocity_via: axis` only: the full-stick speeds per axis, and that the axis command moves
      the robot in Regular mode with the agile or basic gait.

## Develop

CI ([ci.yml](.github/workflows/ci.yml)) runs on every push and pull request, in the
`ros:foxy-ros-base-focal` container: build, `colcon test` (the `deep_protocol` gtests and the
ament linters, Foxy's uncrustify), the build without `drdds`, the URDF through `check_urdf`, the
launch files parsed, and the driver started without a robot.

```bash
colcon build && colcon test && colcon test-result --verbose
ament_uncrustify --reformat m20_driver   # C++ format (Foxy's uncrustify 0.69)
```

Commits follow [Conventional Commits](https://www.conventionalcommits.org):
`feat(m20_driver): ...`, `fix(m20_description): ...`.

## License

[Apache License 2.0](LICENSE). The meshes and the body of the URDF come from DEEP Robotics'
[deep_robotics_model](https://github.com/DeepRoboticsLab/deep_robotics_model) (`M20/urdf`), BSD
3-Clause License, Copyright (c) 2024, DeepRoboticsLab ([m20_description/meshes/LICENSE](m20_description/meshes/LICENSE)).
