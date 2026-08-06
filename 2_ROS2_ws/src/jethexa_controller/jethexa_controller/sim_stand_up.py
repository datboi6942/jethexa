#!/usr/bin/env python3
"""Phase 1 — simulation stand-up initializer.

Gazebo spawns the JetHexa URDF with all joints at 0.0 rad, so the physics
engine collapses it into a "crushed bug". This node drives the robot from a
stable Cartesian squat (chassis resting on the floor, feet at Z_SQUAT) into
the standing pose by ramping the foot Z coordinate down to Z_STAND at 50Hz.
All motion is computed in Cartesian task space and solved by
kinematics.set_leg_position() (IK) — no FK, no servo ticks.

The node owns /joint_trajectory_controller/joint_trajectory while it runs,
then EXITS so controller_node can take over without two 50Hz publishers
fighting (the JTC holds the last commanded pose).
"""

import itertools

import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import ListControllers

from jethexa_controller import config, kinematics, sim_servo_bridge, x_joint_control
from jethexa_controller.constants import CONTROL_LOOP_PERIOD

BASE_FOOTPRINT = [
    (163.6, 150.8),    # LF (leg_id 1)
    (0.0, 193.5),      # LM (leg_id 2)
    (-163.6, 150.8),   # LR (leg_id 3)
    (-163.6, -150.8),  # RR (leg_id 4)
    (0.0, -193.5),     # RM (leg_id 5)
    (163.6, -150.8),   # RF (leg_id 6)
]

Z_SQUAT = 0.0
Z_STAND = -80.0
Z_STEP = -1.0


class SimStandUp(Node):
    """Cartesian squat->stand interpolator for a freshly spawned sim robot."""

    def __init__(self):
        super().__init__('sim_stand_up')

        self.declare_parameter('z_squat', Z_SQUAT)
        self.declare_parameter('z_stand', Z_STAND)
        self.declare_parameter('z_step', Z_STEP)
        self.declare_parameter('start_delay', 0.5)
        self.declare_parameter('settle_time', 2.0)
        self.declare_parameter('exit_after_stand', True)
        self.declare_parameter('activation_timeout', 120.0)

        self._z_stand = float(self.get_parameter('z_stand').value)
        self._z_step = float(self.get_parameter('z_step').value)
        self._start_delay = float(self.get_parameter('start_delay').value)
        self._settle_time = float(self.get_parameter('settle_time').value)
        self._exit_after_stand = bool(self.get_parameter('exit_after_stand').value)
        self._activation_timeout = float(self.get_parameter('activation_timeout').value)

        # The ramp moves the foot Z from z_squat down to z_stand (both mm,
        # more negative = lower). A non-negative step never converges and would
        # publish at 50 Hz indefinitely; a target at or above the squat pose
        # would "finish" without performing any stand-up motion.
        self._current_z = float(self.get_parameter('z_squat').value)
        if self._z_step >= 0:
            self.get_logger().fatal(
                f'z_step must be negative (got {self._z_step}); ramp cannot move toward z_stand')
            raise ValueError('z_step must be < 0')
        if self._z_stand >= self._current_z:
            self.get_logger().fatal(
                f'z_stand ({self._z_stand}) must be below z_squat ({self._current_z}) '
                'for a real stand-up ramp')
            raise ValueError('z_stand must be < z_squat')

        self._current_z = float(self.get_parameter('z_squat').value)
        if self._z_step >= 0:
            self.get_logger().fatal(
                f'z_step must be negative (got {self._z_step}); ramp cannot move toward z_stand')
            raise ValueError('z_step must be < 0')
        if self._z_stand >= self._current_z:
            self.get_logger().fatal(
                f'z_stand ({self._z_stand}) must be below z_squat ({self._current_z}) '
                'for a real stand-up ramp')
            raise ValueError('z_stand must be < z_squat')

        config.set_simulate(True)
        sim_servo_bridge.init_sim(self)
        x_joint_control.serial_servo = sim_servo_bridge

        self._state = 'wait_jtc'
        self._state_ticks = 0
        self._wait_elapsed = 0.0
        self.done = False

        self._list_cli = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self._list_future = None

        self.create_timer(CONTROL_LOOP_PERIOD, self._tick)
        self.create_timer(CONTROL_LOOP_PERIOD, sim_servo_bridge.flush)
        self.create_timer(0.5, self._poll_jtc)

        self.get_logger().info(
            f'sim_stand_up ready: squat z={self._current_z:.1f}mm, target '
            f'z={self._z_stand:.1f}mm at {abs(self._z_step):.1f}mm/tick (50Hz). '
            'Holding squat until joint_trajectory_controller is active...')

    def _poll_jtc(self):
        if self._state != 'wait_jtc':
            return
        self._wait_elapsed += 0.5
        if self._wait_elapsed > self._activation_timeout:
            self.get_logger().error('Timed out waiting for JTC — starting ramp anyway')
            self._state = 'delay'
            return
        if self._list_future is not None:
            if not self._list_future.done():
                return
            try:
                active = any(c.name == 'joint_trajectory_controller' and c.state == 'active'
                             for c in self._list_future.result().controller)
            except Exception as e:
                self.get_logger().warn(f'list_controllers call failed: {e}')
                active = False
            self._list_future = None
            if active:
                self.get_logger().info('joint_trajectory_controller active — stand-up starting')
                self._state = 'delay'
            return
        if self._list_cli.service_is_ready():
            self._list_future = self._list_cli.call_async(ListControllers.Request())

    def _tick(self):
        if self._state == 'delay':
            self._state_ticks += 1
            if self._state_ticks * CONTROL_LOOP_PERIOD >= self._start_delay:
                self._state = 'ramp'
        elif self._state == 'ramp':
            self._current_z = max(self._current_z + self._z_step, self._z_stand)
            if int(-self._current_z) % 20 == 0:
                self.get_logger().info(f'Standing up... z={self._current_z:.1f}mm')
            if self._current_z <= self._z_stand:
                self._state = 'settle'
                self._state_ticks = 0
                self.get_logger().info(f'Stand pose reached (z={self._z_stand:.1f}mm) — settling')
        elif self._state == 'settle':
            self._state_ticks += 1
            if self._state_ticks * CONTROL_LOOP_PERIOD >= self._settle_time:
                if self._exit_after_stand:
                    self.get_logger().info('Stand-up complete — exiting (JTC holds stand pose)')
                    self.done = True
                    return
                self._state = 'hold'

        self._publish_pose()

    def _publish_pose(self):
        joints = [kinematics.set_leg_position(leg_id, (x, y, self._current_z))
                  for leg_id, (x, y) in enumerate(BASE_FOOTPRINT, start=1)]
        flat = itertools.chain.from_iterable(joints[::-1])
        joints_data = [[joint_id, radians, CONTROL_LOOP_PERIOD]
                       for joint_id, radians in zip(range(1, 19), flat)]
        x_joint_control.set_multi_joints(joints_data)


def main():
    rclpy.init()
    node = SimStandUp()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
