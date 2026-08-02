# AGENTS.md — JetHexa Hexapod Robot

## Project Identity

JetHexa is a Hiwonder hexapod robot with **18 bus servos** (3 DOF/leg × 6 legs: coxa, femur, tibia) and **2 PWM head servos** (pan/tilt), powered by a Jetson board. The active codebase is a **ROS 2 Humble** workspace at `2_ROS2_ws/` with **Docker-only development**. The `1. Source Code/` directory is a broader source dump containing original ROS 1 (catkin) packages and 20+ third-party libraries not yet migrated to ROS 2 (navigation, SLAM, multi-robot, offline voice recognition, 80+ tutorial launch files).

---

## Environment & Getting Started

### Docker (ONLY supported development environment)

```bash
# Build image (once):
cd 2_ROS2_ws && docker compose build
# OR: docker build -t jethexa-ros2:humble .

# Interactive shell:
make dev   # or: scripts/run_sim.sh dev
# OR:
docker run -it --rm --network host -v $(pwd):/ws jethexa-ros2:humble bash
```

**Image**: `jethexa-ros2:humble` — extends `osrf/ros:humble-desktop-full`, installs ros2-control, ign-ros2-control, gazebo-ros2-control, rviz2, python3-scipy/serial, smbus2.

**Entrypoint** (`scripts/entrypoint.sh`): auto-sources `/opt/ros/humble/setup.bash` and `/ws/install/setup.bash`.

### Absolute Rules for Docker Commands

- `--network host` — ROS 2 discovery requires it
- `--symlink-install` — required for Python package changes to take effect without rebuild
- `-e ROS_DOMAIN_ID=<unique>` — prevents stale Ignition Gazebo state from previous runs leaking via ROS discovery
- **Kill leftover containers before launching**: `docker rm -f $(docker ps -aq --filter ancestor=jethexa-ros2:humble)` — leftover `ign gazebo` processes eat CPU indefinitely and starve the new sim's clock (see Known Issues)

---

## Build & Run Commands

### Build inside container

```bash
cd /ws && colcon build --symlink-install
# Single package:
colcon build --symlink-install --packages-select jethexa_controller
```

### Launch simulation (headless — the default)

```bash
# Preferred (named container for docker exec access):
docker run --rm --name jethexa-sim --network host \
  -v $(pwd):/ws -e ROS_DOMAIN_ID=42 \
  jethexa-ros2:humble \
  bash -c "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && \
    ros2 launch jethexa_gazebo sim_bringup.launch.py headless:=true"

# With RViz2 (requires X11 forwarding):
xhost +local:docker
docker run --rm --name jethexa-sim --network host \
  -v $(pwd):/ws -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
  -e DISPLAY=${DISPLAY} -e LIBGL_ALWAYS_SOFTWARE=1 -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID=42 \
  jethexa-ros2:humble \
  bash -c "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && \
    ros2 launch jethexa_gazebo sim_bringup.launch.py headless:=true rviz:=true"

# Convenience wrappers (from host in 2_ROS2_ws/):
make sim       # headless via docker compose
make rviz      # headless + RViz2 via docker compose
make sim-gui   # Ignition GUI + RViz2 via docker compose
```

### Send walking commands (terminal 2, while sim is running)

```bash
docker exec -it jethexa-sim bash -c \
  "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && \
   ros2 topic pub /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.05}}' -r 10"
```

---

## Package Map (11 colcon packages in `2_ROS2_ws/src/`)

| Package | Build | Role |
|---------|-------|------|
| `jethexa_controller` | ament_python | **Core** — gait planner, IK, kinematics, 50Hz control loop, sim bridge |
| `jethexa_controller_interfaces` | ament_cmake | 11 `.msg` + 7 `.srv` ROS2 interfaces for controller |
| `jethexa_description` | ament_cmake | URDF/xacro, meshes (18 simplified + 8 original STLs), controller YAML, RViz config |
| `jethexa_gazebo` | ament_cmake | Simulation: launch files (`sim_bringup.launch.py`, `spawn_jethexa.launch.py`), `empty.world` SDF |
| `jethexa_sdk` | ament_python | Low-level hardware: LOBOT bus servo protocol, PWM servo, PID, IMU sensor fusion, buzzer |
| `jethexa_bringup` | ament_cmake | Real-robot launch files (`base.launch.py`, `group_control.launch.py`, `app_bringup.launch.py`) |
| `jethexa_interfaces` | ament_cmake | 2 `.srv` — `SetTargetColor`, `SetTargetAprilTag` |
| `jethexa_peripherals` | ament_python | Joystick, OLED display, RGB ring, battery alarm |
| `lab_config` | ament_python | Color calibration manager (LAB color space) |
| `lab_config_interfaces` | ament_cmake | 4 `.srv` for color calibration |
| `vision_utils` | ament_python | TensorRT, MTCNN, OpenCV helpers |

---

## Controller Architecture

### The 50Hz Control Loop (`jethexa.py:JetHexa.loop()`)

A daemon thread runs at `CONTROL_LOOP_PERIOD = 0.02` (50Hz). Each iteration processes these generators in priority order:

1. **Action Set Runner** — plays SQLite `.d6a` animation files frame-by-frame
2. **Pose Setter** — sets a static body pose (e.g. DEFAULT_POSE on startup)
3. **Pose Transformer** — smoothly interpolates body transform (translation + Euler rotation)
4. **Moving Generator** — produces walking foot positions from `cmd_vel` or `set_step_mode`

The five generator-type variables follow a `cur_` / `new_` pattern: the main loop promotes `new_X` → `cur_X`, then iterates `cur_X` until exhausted. ROS subscribers set `new_X`; the loop is thread-safe via `threading.RLock`.

### Gaits (⚠ inverted names)

```
TRIPOD_GAIT = 1  -- actually a RIPPLE gait (one leg swings at a time)
RIPPLE_GAIT = 2  -- actually a TRIPOD gait (three legs alternate)
```

Gait 11/12/13 switches to continuous `cmd_vel` mode with underlying gait 1/2/3.

### Walking Call Chain

```
cmd_vel(Twist) → JetHexa.cmd_vel() → CmdVelGenerator(CmdVelParams)
  → cmd_vel_basic_data(vx, vy, az, period) → AEP offsets
  → cmd_vel_aep_pep(cur_pose, offsets) → AEP/PEP per leg
  → cmd_vel_new_point(gait, height, phase, aep, pep) → foot positions (swing: sine height profile, stance: PEP)
  → set_pose_base(foot_positions) → kinematics.set_leg_position() × 6
  → x_joint_control.set_multi_joints(joints_data) → servo commands
```

### Kinematics (`kinematics.py`)

- **Leg dimensions**: coxa 45.05032mm, femur 77.03mm, tibia 123.0mm
- **`set_leg_position(leg_id, position)`**: inverse kinematics using law of cosines for the 2-link planar solver. Returns `(coxa_angle, femur_angle, tibia_angle)`.
- The IK produces femur angles of **−126° to −138°** for the standing DEFAULT_POSE — this exceeds the original `max_radians=240°` (±120°) servo limit.

### Startup Sequence

1. `JetHexa.__init__()` sets `pose = DEFAULT_POSE`, starts daemon loop thread
2. After `startup_delay` (2.0s real, 3.0s sim): `_on_start()` calls `set_build_in_pose('DEFAULT_POSE', 2)`
3. Loop's Pose Setter applies DEFAULT_POSE over 2 seconds via IK → servos
4. Robot stands idle, listening for `cmd_vel` or step-mode commands

---

## Simulation Architecture

### Critical Gotchas (ALL verified — skipping any breaks the sim)

1. **ros2_control plugin must be model-level**: Defined in the URDF xacro `<gazebo>` tag (`jethexa.ros2_control.xacro`). Putting it in the world SDF file causes `[default] is not a model` errors. The SDF world file does NOT include any ros2_control plugin — Ignition loads defaults.

2. **Hardware plugin class**: `gz_ros2_control/GazeboSimSystem` (NOT `ign_ros2_control/IgnitionROS2ControlSystem`). Requires the `ros-humble-gazebo-ros2-control` apt package; without it, the `type="system"` attribute triggers ancient Classic Gazebo fallback.

3. **System plugin path**: `IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib` — contains `libign_ros2_control-system.so` (the `IgnitionROS2ControlPlugin` that loads controller_manager).

4. **Mesh resources**: `IGN_GAZEBO_RESOURCE_PATH` must include `/ws/install/*/share` and `/ws/src/*/meshes` for URDF `model://jethexa_description/...` mesh URIs to resolve.

5. **`model://sun` and `model://ground_plane` don't work** in Docker (no Ignition Fuel cache). These are inlined directly in `empty.world` as `<light>` and `<model>` elements.

6. **Physics**: ODE engine at `max_step_size 0.002` (500Hz). DART is installed but ODE more stable.

7. **Controller YAML** (`jethexa_controllers.yaml`): `controller_manager` at 100Hz, `joint_state_broadcaster` + `joint_trajectory_controller` with 18 joints (position command, position+velocity state), `allow_partial_joints_goal: true`, `open_loop_control: true`.

8. **Launch timing**: Spawn robot t+6s, joint_state_broadcaster t+12s, joint_trajectory_controller t+20s, controller_node t+24s, rviz t+28s.

### Ignition Gazebo Environment Variables (set by `_ign_env()` in launch)

```
IGN_GAZEBO_RESOURCE_PATH = /ws/install/*/share:/ws/src/*/meshes:~/.ignition/fuel/...:/usr/share/ignition/ignition-gazebo6
IGN_GAZEBO_SYSTEM_PLUGIN_PATH = /opt/ros/humble/lib
LD_LIBRARY_PATH = ...:/opt/ros/humble/lib
```

### URDF Structure (`jethexa_description`)

- 6 legs instantiated via `leg` xacro macro: body → leg_center (fixed) → coxa (revolute, z-axis) → femur (revolute) → tibia (revolute) → end (fixed, sphere collision)
- Joint limits: `lower="-3.14" upper="3.14" effort="6.0" velocity="0.524"` damping="0.7"
- Gazebo contact properties: coxa uses `Gazebo/Grass mu=0.2`, tibia uses `Gazebo/Grass mu=0.4`
- Meshes: `simplify/` (18 STLs for Gazebo), `original/` (10 STLs)

---

## Sim Bridge (How Joint Commands Reach Gazebo)

The real robot talks to servos via UART serial. In simulation, this layer is monkey-patched:

1. `controller_node.py:_setup_simulation()` (line 98) sets `config.SIMULATE = True` and replaces `x_joint_control.serial_servo` with `sim_servo_bridge`.

2. `sim_servo_bridge.py` maps bus servo IDs (1–18) → joint names + direction multipliers. A 50Hz `flush()` timer publishes `JointTrajectory` messages to `/joint_trajectory_controller/joint_trajectory`.

3. **Fix applied**: The original code funneled ALL joint angles through `_servo_config_to_ticks()` (radians → servo ticks), which validated against `max_radians=240°` (±120°). The IK produces femur angles of −126° to −138° for the standing pose, so validation rejected them with `MOVING_POSE Invalid radians -2.1984`.

   The fix adds a `SIMULATE` fast-path in `set_joint()` and `set_multi_joints()` (in `x_joint_control.py`): when `SIMULATE=True`, the functions call `serial_servo.set_sim_radians(joint_id, radians)` directly, storing raw IK radians in the sim bridge with zero tick conversion or validation. The real hardware path (`if not SIMULATE`) is completely untouched.

4. `max_radians` was also increased from 240° to 300° in `config.py:_make_leg_servo()` to cover the actual IK joint range on real hardware.

---

## Real Hardware Architecture

- **Bus servos**: UART `/dev/ttyTHS1` at 115200 baud, half-duplex single-wire, **LOBOT protocol**: `[0x55, 0x55, ID, LEN, CMD, DATA..., CHKSUM]` where CHKSUM = `~(sum(bytes[2:]) - 0x55 - 0x55) & 0xFF`
- **GPIO direction control**: GPIO 17 (read enable, output), GPIO 27 (write enable, output) — toggled for half-duplex switching
- Servo tick range: 0–1000, center=500
- **Head PWM servos**: GPIO 12 & 13, range 500–2500µs, smooth ramp via background thread at 50Hz
- **Buzzer**: GPIO 18
- 22 command IDs for position, ID, offset, limits, temperature, voltage, LED, mode control

---

## ROS2 Interface Catalog

### Subscriptions (controller_node, main mode)

| Topic | Type | Callback |
|-------|------|----------|
| `~/cmd_vel`, `cmd_vel` | Twist | `JetHexa.cmd_vel()` |
| `~/traveling` | Traveling | `_set_traveling_cb` → step-mode walking |
| `~/pose_transform_euler` | TransformEuler | `_pose_transform_euler_cb` |
| `~/set_pose_euler` | Pose | `_set_pose_euler_cb` |
| `~/set_leg_absolute` | LegPosition | Absolute single-leg position |
| `~/set_leg_relatively` | LegPosition | Relative leg offset |
| `~/set_head_absolute` | TransformEuler | Head pan/tilt absolute |
| `~/set_head_relatively` | TransformEuler | Head relative offset |
| `~/run_actionset` | RunActionSet | Play `.d6a` animation file |
| `odom/filtered` | Odometry | External odometry (for yaw fusion) |

### Services

| Service | Type | Action |
|---------|------|--------|
| `~/set_pose_1` | SetPose1 | Set built-in pose by name |
| `~/set_pose_2` | SetPose2 | Set custom pose via point array |
| `~/pose_transform` | PoseTransform | Transform body via quaternion |

### Publishers

| Topic | Rate | Type |
|-------|------|------|
| `joint_states` | 20Hz | JointState (18 leg + 2 head joints) |
| `voltage` | 1Hz | Float32 (battery voltage) |
| `odom/raw`* | 50Hz | Odometry |
| `twist_raw`* | 50Hz | TwistWithCovarianceStamped |
| `~/middle_tf`* | 50Hz | TransformStamped (odom→base_link) |

\* Only when `odom_enable: True`

### Mode-based Topic Prefixes

| Mode | Prefix | cmd_vel topic(s) |
|------|--------|-----------------|
| `main` | `~/` | `~/cmd_vel`, `cmd_vel` |
| `group` | `/jethexa_controller/` | `/jethexa_controller/cmd_vel` |
| `ros_app` | `~/` | `/cmd_vel` |

---

## Configuration Inventory

| File | Purpose |
|------|---------|
| `jethexa_description/config/jethexa_controllers.yaml` | ros2_control: 100Hz update_rate, JSB + JTC with 18 joints |
| `jethexa_description/rviz/jethexa.rviz` | RViz layout — ⚠ uses RViz1 class names (see Known Issues) |
| `jethexa_gazebo/worlds/empty.world` | SDF world: inlined sun + ground_plane, ODE 500Hz |
| `jethexa_controller/.../build_in_pose.py` | Pre-defined poses: DEFAULT_POSE (z=-70), DEFAULT_POSE_M (z=-95), RELAX_POSE, SIDE_SHIFT_POSE |
| `jethexa_controller/.../config.py` | SERVOS dict per joint (center/ticks/direction/max_radians/offset), SIMULATE flag |
| `jethexa_controller/.../constants.py` | `CONTROL_LOOP_PERIOD = 0.02` |

---

## Python Import Guards (DO NOT REMOVE)

Six files conditionally import Jetson-specific libraries — these guards are intentional for dual real/sim operation:

| File | Guarded imports | Fallback |
|------|----------------|----------|
| `controller_node.py` | `jethexa_sdk.buzzer` | `_DummyBuzzer` class |
| `x_joint_control.py` | `pwm_servo`, `serial_servo` | `None` |
| `pwm_servo.py` | `smbus2`, `Jetson.GPIO` | `None` |
| `buzzer.py` | `Jetson.GPIO` | `None` |
| `serial_servo_io.py` | `serial`, `Jetson.GPIO` | `None` |
| `jethexa.py` | (uses `pwm_servo.pwm_servo1 is not None` guard) | — |

DO NOT "fix" these imports or remove the guards.

---

## Known Issues

- **No test infrastructure**. Verify changes by launching sim and checking for `MOVING_POSE` errors in logs.
- **RViz config** (`jethexa_description/rviz/jethexa.rviz`): Uses RViz1 plugin class names (`rviz/Grid`, `rviz/Orbit`, `rviz/RobotModel`, etc.). For RViz2/Humble, displays/tools/views need `rviz_default_plugins/` prefix; panels need `rviz_common/` prefix. RViz boots but fails to load displays from this config.
- **Controller activation fails / `Switch controller timed out`**: Controller activation executes in `controller_manager::update()`, which the Ignition plugin only calls when sim time advances past the control period (10 ms sim at `update_rate: 100`). The spawner waits with a wall-clock timeout (default 5 s, now set to 9 s via `--switch-timeout 9`, kept below the client-side 10 s service-call timeout so the CM response beats the client giving up). If the sim clock crawls (thermally throttled CPU, CPU contention, a leftover `ign gazebo` container), the update loop never ticks in the window and activation times out. **Fix**: (a) kill all leftover `jethexa-ros2:humble` containers before launching — `docker rm -f $(docker ps -aq --filter ancestor=jethexa-ros2:humble)`; (b) both launch files use `--switch-timeout 9`. A sim that ran fine before but now takes seconds per gated update is almost always a throttled/overheated host — let the machine cool and retry. This also resolves the related `Controller already loaded` / `Failed loading controller` symptoms when multiple sims compete on the same ROS domain.
- **`rcl_shutdown already called`** on Ctrl-C: Known rclpy context shutdown bug, non-fatal.
- **Buzzer PIN undefined**: `buzzer.py:on()` uses variable `PIN` (not defined); should be literal `18`.

---

## Key File Inventory

### jethexa_controller (17 files)
- `controller_node.py` — ROS2 node entrypoint, subscriptions/services/publishers, simulation setup
- `jethexa.py` — Core `JetHexa` class, 50Hz control loop, all gait/pose/transform methods
- `kinematics.py` — Inverse kinematics (law of cosines), step-mode generator, cmd_vel planner
- `kinematics_api.py` — Forward pose transformation (Euler + quaternion)
- `moving_controller.py` — `MovingGenerator` + `CmdVelGenerator` coroutines
- `pose_transformer.py` — `PoseTransformer` coroutine for smooth body transforms
- `x_joint_control.py` — `set_joint`, `set_multi_joints`, `_servo_config_to_ticks`, sim fast-path
- `sim_servo_bridge.py` — Drop-in serial_servo replacement, publishes JointTrajectory at 50Hz
- `build_in_pose.py` — Predefined standing/relax/shift poses with transforms
- `config.py` — Servo configurations, SIMULATE flag, servo type enum
- `run_actionset.py` — `.d6a` SQLite action set loader + frame executor
- `constants.py` — `CONTROL_LOOP_PERIOD = 0.02`
- `z_voltage_publisher.py` — Publishes battery voltage
- `z_joint_states_publisher.py` — Publishes `/joint_states` at 20Hz
- `client.py` — Convenience class for programmatic control

### jethexa_description
- `urdf/jethexa.urdf.xacro` — Top-level URDF includes
- `urdf/jethexa_description.urdf.xacro` — Full robot macro with leg kinematics
- `gazebo/jethexa.ros2_control.xacro` — Model-level ros2_control plugin
- `gazebo/jethexa.gazebo.xacro` — Surface contact properties
- `config/jethexa_controllers.yaml` — Controller configuration
- `rviz/jethexa.rviz` — RViz layout (RViz1-era class names)

### jethexa_gazebo
- `launch/sim_bringup.launch.py` — Full simulation orchestrator with environment variables and timers
- `launch/spawn_jethexa.launch.py` — Robot spawn + controllers only (no controller node)
- `worlds/empty.world` — Inlined sun + ground_plane, ODE 1000Hz

### jethexa_sdk (11 files)
- `serial_servo.py` — High-level LOBOT bus servo API (set_position, set_multi_position, read_pos, read_vin, etc.)
- `serial_servo_io.py` — Low-level UART protocol, GPIO half-duplex control
- `pwm_servo.py` — `PWMServo` class for head PWM control
- `buzzer.py` — GPIO 18 buzzer (toot with `on()`, `off()`, `beep()`)
- `pid.py` — Standard PID controller
- `fusion.py` — Madgwick AHRS 6/9-DOF sensor fusion

### Docker (2_ROS2_ws/)
- `Dockerfile` — `osrf/ros:humble-desktop-full` base, all ROS2 deps
- `docker-compose.yml` — 4 profiles: dev, sim, sim-gui, rviz
- `Makefile` — Convenience targets: build, sim, sim-gui, rviz, dev, shell, clean
- `scripts/entrypoint.sh` — Sources ROS2 + workspace setup
- `scripts/run_sim.sh` — Wrapper for build/dev/sim/sim-gui/rviz/shell modes

---

## `1. Source Code/` — Extra Packages (Not Yet Migrated to ROS 2)

These ROS 1 (catkin) packages exist but are NOT in the active `2_ROS2_ws/src/`:

| Package | Purpose |
|---------|---------|
| `jethexa_navigation` | Full nav stack: move_base, AMCL, TEB local planner, GlobalPlanner |
| `jethexa_slam` | Multi-method SLAM: gmapping, cartographer, karto, hector, rtabmap + EKF |
| `jethexa_multi` | Multi-robot formation + navigation |
| `jethexa_tutorial` | 80+ launch files: basic control, IK, vision, deep learning, AI creative, ASR |
| `xf_mic_asr_offline` | Offline Chinese speech recognition (iFLYTEK Xunfei mic array) |
| `ActionSets/` | 28 `.d6a` SQLite animation databases (stand, walk, kick, wave, attack, etc.) |
| `third_party/` | 20+ libraries: cartographer, ydldar, rplidar, hector_slam, robot_localization, opencv, depthimage_to_laserscan, rf2o_laser_odometry, apriltag, ros_astra_camera |
