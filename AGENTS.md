```markdown
# AGENTS.md — JetHexa Hexapod Robot

## Project Identity

JetHexa is a Hiwonder hexapod robot with **18 bus servos** (3 DOF/leg × 6 legs: coxa, femur, tibia) and **2 PWM head servos** (pan/tilt), powered by a Jetson board. The active codebase is a **ROS 2 Humble** workspace at `2_ROS2_ws/` with **Docker-only development**. The `1. Source Code/` directory is a broader source dump containing original ROS 1 (catkin) packages and 20+ third-party libraries not yet migrated to ROS 2.

**Primary AI Development Directive:** All dynamic locomotion (walking, stair climbing) MUST be computed in **Cartesian Task Space (X,Y,Z)**. Do NOT attempt to calculate manual Forward Kinematics (FK) or reverse-engineer servo ticks from `.d6a` files. Pass Cartesian coordinates directly to the existing `kinematics.py` Inverse Kinematics (IK) solver.

---

## Environment & Getting Started

### Docker (ONLY supported development environment)

```bash
# Build image (once):
cd 2_ROS2_ws && docker compose build

# Interactive shell:
make dev   # or: scripts/run_sim.sh dev
Image: jethexa-ros2:humble — extends osrf/ros:humble-desktop-full.
Entrypoint (scripts/entrypoint.sh): auto-sources /opt/ros/humble/setup.bash and /ws/install/setup.bash.

Absolute Rules for Docker Commands
--network host — ROS 2 discovery requires it

--symlink-install — required for Python package changes to take effect

-e ROS_DOMAIN_ID=<unique> — prevents stale Ignition Gazebo state leaks

Kill leftover containers before launching: docker rm -f $(docker ps -aq --filter ancestor=jethexa-ros2:humble)

Build & Run Commands
Build inside container
Bash
cd /ws && colcon build --symlink-install
Launch simulation (headless — the default)
Bash
# Convenience wrappers (from host in 2_ROS2_ws/):
make sim       # headless via docker compose
make rviz      # headless + RViz2 via docker compose
make sim-gui   # Ignition GUI + RViz2 via docker compose
Controller Architecture
The 50Hz Control Loop (jethexa.py:JetHexa.loop())
A daemon thread runs at CONTROL_LOOP_PERIOD = 0.02 (50Hz). Each iteration processes these generators in priority order:

Action Set Runner — plays SQLite .d6a animations (DO NOT use for dynamic control).

Pose Setter — sets a static body pose.

Pose Transformer — smoothly interpolates body transform (translation + Euler rotation).

Moving Generator — produces walking foot positions from cmd_vel.

Kinematics (kinematics.py)
Leg dimensions: coxa 45.05032mm, femur 77.03mm, tibia 123.0mm

set_leg_position(leg_id, position): Inverse kinematics (2-link planar solver). Takes (x, y, z) and returns (coxa, femur, tibia) in radians.

Cartesian Support Polygon: The verified stable footprint (LF, LM, LR, RR, RM, RF) is: [(163.6, 150.8), (0.0, 193.5), (-163.6, 150.8), (-163.6, -150.8), (0.0, -193.5), (163.6, -150.8)].

Phase 1: Simulation Physics Initialization (sim_stand_up.py) [IMPLEMENTED]
Problem: Gazebo spawns the URDF with 0.0 default joint states. This contorts the legs, causing the physics engine to violently collapse the robot.
Solution Paradigm:

The robot is spawned flat on the floor (-z 0.03 in sim_bringup.launch.py and spawn_jethexa.launch.py).

A standalone ROS 2 node (sim_stand_up.py in jethexa_controller) runs on startup. It self-patches the sim bridge (config.set_simulate(True), init_sim, serial_servo monkey-patch, 50Hz flush timer — mirrors controller_node._setup_simulation()).

The node polls /controller_manager/list_controllers async until joint_trajectory_controller state == 'active', then starts the interpolation (preventing the "snap to collapsed pose then stand" double-transient).

It interpolates Cartesian Z from Z_SQUAT=0.0mm to Z_STAND=-80.0mm at 50Hz (-1mm/tick, 1.6s ramp) using the verified BASE_FOOTPRINT (X,Y) targets, solved via kinematics.set_leg_position(), published through x_joint_control.set_multi_joints()'s SIMULATE fast-path.

After settling for settle_time (2s default), the node EXITS (param exit_after_stand:=false to hold). The JTC's open_loop_control holds the last commanded (stand) pose until controller_node takes over.

Entry point: sim_stand_up = jethexa_controller.sim_stand_up:main in setup.py.

Simulation Architecture
Critical Gotchas (ALL verified — skipping any breaks the sim)
ros2_control plugin must be model-level: Defined in the URDF xacro <gazebo> tag (jethexa.ros2_control.xacro).

Hardware plugin class: gz_ros2_control/GazeboSimSystem.

System plugin path: IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib.

Physics: ODE engine at max_step_size 0.002 (500Hz).

Launch timing: Spawn robot t+6s, joint_state_broadcaster t+12s, joint_trajectory_controller t+20s, sim_stand_up t+22s, controller_node t+30s, rviz t+34s.

Sim Bridge (How Joint Commands Reach Gazebo)
controller_node.py:_setup_simulation() sets config.SIMULATE = True and replaces x_joint_control.serial_servo with sim_servo_bridge.

sim_servo_bridge.py maps bus servo IDs (1–18) → joint names + direction multipliers.

The SIMULATE Fast-Path: When SIMULATE=True, set_multi_joints() bypasses tick conversion entirely. It sends raw IK radians directly to the simulation bridge to prevent MOVING_POSE limit rejections.

Real Hardware Architecture
Bus servos: UART /dev/ttyTHS1 at 115200 baud, LOBOT protocol.

GPIO direction control: GPIO 17, GPIO 27 — toggled for half-duplex switching.

Servo tick range: 0–1000, center=500.

Known Issues
Gazebo Spawn Offset Height: Set -z 0.03 in both sim_bringup.launch.py and spawn_jethexa.launch.py so the robot chassis rests on the ground safely while sim_stand_up.py spins up [DONE].

No test infrastructure. Verify changes by launching sim and checking logs.

Controller activation fails: If the sim clock crawls (throttled host), CM activation times out. Let the machine cool, kill stray containers, and retry.


---

*Note: Be sure you update your `2_ROS2_ws/src/jethexa_gazebo/launch/spawn_jethexa.launch.py` to set the `-z` spawn height coordinate slightly above the floor (e.g. `0.03`) as outlined in Step 1 so it rests perfectly on its belly!*
