---
name: jethexa-sim-verify
description: Use when verifying the JetHexa Gazebo simulation (Phase 1 stand-up), when using or interpreting the `sim_verify` tool, when checking sim boot markers (spawn t+6, joint_state_broadcaster t+12, joint_trajectory_controller t+20, stand-up z=-80.0mm t+22, controller t+30), or when diagnosing sim launch failures (MOVING_POSE, ik_singularity, switch timeout, controller activation). Trigger keywords: sim_verify, simulation verification, sim boot, stand-up, joint_trajectory_controller, Bridge flush.
---

# JetHexa Sim Verification

Standard, repeatable procedure to verify the Phase 1 Gazebo simulation after any
workspace change. Run this identically every session so results are comparable.

## 1. Preconditions

- Docker daemon running, image `jethexa-ros2:humble` present
  (`docker images jethexa-ros2:humble`).
- Host machine not thermal-throttling — a crawling sim clock causes
  controller-manager activation timeouts (known issue).
- Rebuild the image if the Dockerfile changed: `docker compose build`
  (from `2_ROS2_ws/`).

## 2. Launch timeline (t = seconds after `ros2 launch` starts)

| t   | Event |
|-----|-------|
| 0   | Ignition Gazebo 6 headless (`sim_bringup.launch.py`), rosbridge :9090, robot_state_publisher, clock bridge |
| 6   | Spawn robot (`ros_gz_sim create -z 0.03`) |
| 12  | `joint_state_broadcaster` spawn |
| 20  | `joint_trajectory_controller` spawn |
| 22  | `sim_stand_up` node (interpolates z 0.0 → -80.0 mm at 50 Hz) |
| 30  | `jethexa_controller` node (SIMULATE fast-path, sim_servo_bridge) |
| 34  | RViz2 (only when `rviz:=true`) |

## 3. Verification procedure

Preferred: call the `sim_verify` tool (kills stray containers, launches
headless sim, tails logs, returns a structured verdict).

Manual fallback (from `2_ROS2_ws/`):

```bash
# 1. Kill leftover containers first (stale Ignition state corrupts discovery)
docker rm -f $(docker ps -aq --filter ancestor=jethexa-ros2:humble)

# 2. Launch headless sim
make sim        # headless; make sim-gui for GUI + RViz

# 3. Watch logs
docker logs -f <container>   # or: docker compose logs -f sim
```

## 4. Pass / fail criteria

PASS — all of:
- robot spawned with no physics collapse (chassis rests on floor at -z 0.03)
- `joint_state_broadcaster` started (t+12)
- `joint_trajectory_controller` "successfully activated" (t+20)
- stand-up completes: body height settles at **z = -80.0 mm** (t+22)
- `controller_node` runs with sim bridge active (`Bridge flush OK`)

FAIL signatures (grep the logs for these):
- `MOVING_POSE` — pose-setter limit rejections (SIMULATE fast-path should
  bypass tick conversion; if it reappears, the sim bridge mapping is broken)
- `ik_singularity` — Cartesian target out of reach for the 2-link IK solver
- `switch timeout` / `Controller manager timeout` — activation timed out
  (usually sim clock crawling on a hot host: cool the machine, kill stray
  containers, retry)
- `Traceback` in controller logs — fix before proceeding

## 5. After verification

- Confirm `ros2 topic echo /joint_states` (or rosbridge `ws://localhost:9090`
  via the `ros` MCP) shows the 18 bus-servo joints near the stand-up pose.
- Note the verdict in the session summary so the next session can compare
  (Phase 1 baseline is deterministic).

## 6. Tips

- Headless is the default (`make sim`); use `sim-gui` only when a visual is
  genuinely needed (GUI mode is heavier and slower).
- `ROS_DOMAIN_ID` must match between the sim container and any host-side
  tooling (ros-mcp connects over rosbridge, so it is domain-agnostic).
- Every container must be killed before relaunching (`docker rm -f`), or
  Ignition state can leak across runs.
