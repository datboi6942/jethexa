# jethexa.py completes the underlying logic of the motion control of the robot

import sys
import os
import time
from . import kinematics
import math
import threading
import itertools
from scipy.spatial.transform import Rotation as R
from jethexa_controller import config, x_joint_control, kinematics_api, build_in_pose, constants
from .run_actionset import do_action, actionset_runner
from jethexa_controller_interfaces.msg import Pose
from jethexa_sdk import pwm_servo, serial_servo
from .moving_controller import MovingGenerator, MovingParams, CmdVelGenerator, CmdVelParams
from .pose_transformer import PoseTransformer, PoseTransformerParams
import geometry_msgs.msg


class JetHexa:
    TRIPOD_GAIT = 1
    RIPPLE_GAIT = 2
    
    def __init__(self, node, pwm=True):
        self.node = node
        self.node.get_logger().info("JetHexa controller initializing — starting daemon loop thread at 50Hz")
        if pwm and pwm_servo.pwm_servo1 is not None:
            pwm_servo.pwm_servo1.start()
            pwm_servo.pwm_servo2.start()
        self.joints_state = {}

        for value in config.SERVOS.values():
            self.joints_state[value['name']] = 0.0

        self.lock = threading.RLock()

        self.cur_moving_generator = None
        self.new_moving_generator = None
        self.cur_pose_transformer = None
        self.new_pose_transformer = None
        self.cur_actionset_runner = None
        self.new_actionset_runner = None
        self.cur_pose_setter = None
        self.new_pose_setter = None

        self.pose = build_in_pose.DEFAULT_POSE
        self.org_transform = ((0.0, 0.0, 120.0), (0.0, 0.0, 0.0))
        self.transform = ((0.0, 0.0, 120.0), (0.0, 0.0, 0.0)) #xyz translation mm, xyz Euler angle rad

        self.pose_yaw = 0.0 # Raw integral yaw angle
        self.real_pose_yaw = None  # Yaw angle after multi-sensor fusion
        self.position = (0.0, 0.0, 0.0)
        self.angular_z = 0.0 # Angular velocity on the z-axis
        self.voltage = 0.0
        self.linear_x, self.linear_y, self.linear_z = 0.0, 0.0, 0.0 # Linear velocity on three axes 
        self.stopped = threading.Event()  # a sign that the running action is stopped 
        self.stopping = False  # a sign that the current running task is stopped

        self.cmd_gait = 1
        self.cmd_height = 20
        self.cmd_period = 1.0

        self.voltage_timer = time.time()
        self._init_pose = True
        self._loop_count = 0
        self._was_idle = False
        self.loop_thread = threading.Thread(target=self.loop, daemon=True)
        self.loop_enable = True
        self.loop_thread.start()


    def reset_all_new_gen(self):
        self.new_pose_setter = None
        self.new_actionset_runner = None
        self.new_pose_transformer = None
        self.new_moving_generator = None

    def reset_all_cur_gen(self):
        self.cur_pose_setter = None
        self.cur_actionset_runner = None
        self.cur_pose_transformer = None
        self.cur_moving_generator = None

    def loop(self):
        while self.loop_enable:
            try:
                self._loop_count += 1
                if self._loop_count % 50 == 0:
                    self.node.get_logger().debug(
                        f"Loop heartbeat #{self._loop_count}: pos=({self.position[0]:.3f}, {self.position[1]:.3f}), "
                        f"yaw={self.pose_yaw:.3f}, cmd_gait={self.cmd_gait}")
                if self._init_pose:
                    self.set_pose_base(self.pose, 0.0, update_pose=True)
                    self._init_pose = False
                if self.new_actionset_runner is not None:
                    self.node.get_logger().debug("ACTION — action set runner promoted")
                    self.cur_actionset_runner = self.new_actionset_runner
                    self.new_actionset_runner = None
                if self.cur_actionset_runner is not None:
                    while not self.stopping:
                        act = next(self.cur_actionset_runner)
                        duration = act[0] / 1000.0
                        t = time.perf_counter() + duration
                        do_action(act)
                        time.sleep(max(duration - 0.01, 0.01))
                        remaining = t - time.perf_counter()
                        if remaining > 0:
                            self.stopping.wait(remaining)
                    self.cur_actionset_runner = None
            except Exception as e:
                self.node.get_logger().error("RUN ACTION " + str(e))
                self.cur_actionset_runner = None
                continue

            try:
                if self.new_pose_setter is not None:
                    self.node.get_logger().debug("POSE SETTER — new pose setter promoted")
                    self.cur_pose_setter = self.new_pose_setter
                    self.new_pose_setter = None
                if self.cur_pose_setter is not None:
                    pose, transform, duration = self.cur_pose_setter
                    if pose is None or transform is None:
                        self.set_pose_base(self.pose, duration, update_pose=True)
                    else:
                        self.set_pose_base(pose, duration, update_pose=True)
                        self.transform = transform
                    self.reset_all_cur_gen()
                    self.reset_all_new_gen()
            except Exception as e:
                self.node.get_logger().error("SET POSE " + str(e))
                self.reset_all_cur_gen()
                self.reset_all_new_gen()
                continue
            pose = self.pose
            transform = self.transform
            moving_pose = None

            try:
                if self.new_pose_transformer is not None:
                    self.node.get_logger().debug("TRANSFORM — pose transformer promoted")
                    self.cur_pose_transformer = self.new_pose_transformer
                    self.new_pose_transformer = None

                if self.cur_pose_transformer is not None:
                    pose, transform, last_part = self.cur_pose_transformer.send((pose, transform))
                    if last_part:
                        self.cur_pose_transformer = None
            except Exception as e:
                self.node.get_logger().error("TRANSFORM " + str(e))
                self.cur_pose_transformer = None

            params = None
            try:
                if self.cur_moving_generator is None:
                    if self.new_moving_generator is not None:
                        self.node.get_logger().debug("MOVING — gait generator promoted")
                        self.cur_moving_generator = self.new_moving_generator

                if self.cur_moving_generator is not None:
                    moving_pose, last_part, params = self.cur_moving_generator.send(pose)
                    if last_part:
                        if self.cur_moving_generator is not self.new_moving_generator:
                            self.cur_moving_generator = self.new_moving_generator
                        if self.cur_moving_generator is None:
                            self.linear_x, self.linear_y, self.angular_z = 0.0, 0.0, 0.0
                else:
                    self.linear_x, self.linear_y, self.angular_z = 0.0, 0.0, 0.0
                        
            except Exception as e:
                self.node.get_logger().error("MOVING GENERATOR " + str(e))
                self.cur_moving_generator = None

            if pose is not self.pose:
                try:
                    self.set_pose_base(pose, constants.CONTROL_LOOP_PERIOD, pseudo=(moving_pose is not None), update_pose=True)
                    self.transform = transform
                except Exception as e:
                    self.node.get_logger().error("POSE " + str(e))
                    self.cur_pose_transformer = None

            if moving_pose is not None:
                try:
                    self.set_pose_base(moving_pose, constants.CONTROL_LOOP_PERIOD, pseudo=False, update_pose=False)
                    self.transform = transform
                    if isinstance(params, CmdVelParams):
                        self.linear_x = params.velocity_x / 1000.0
                        self.linear_y = params.velocity_y / 1000.0
                        self.angular_z = params.angular_z
                        yaw = self.real_pose_yaw if self.real_pose_yaw else self.pose_yaw
                        x = math.cos(yaw) * (self.linear_x) * constants.CONTROL_LOOP_PERIOD - math.sin(yaw) * self.linear_y * constants.CONTROL_LOOP_PERIOD;
                        y = math.sin(yaw) * (self.linear_x) * constants.CONTROL_LOOP_PERIOD + math.cos(yaw) * self.linear_y * constants.CONTROL_LOOP_PERIOD;
                        self.position = self.position[0] + x, self.position[1] + y, self.position[2]
                        self.pose_yaw += self.angular_z * constants.CONTROL_LOOP_PERIOD
                except Exception as e:
                    self.node.get_logger().error("MOVING_POSE " + str(e))
                    self.cur_moving_generator = None
                    self.linear_x, self.linear_y, self.angular_z = 0.0, 0.0, 0.0
            else:
                self.linear_x, self.linear_y, self.angular_z = 0.0, 0.0, 0.0
                
            now_idle = (self.cur_moving_generator is None and self.cur_pose_setter is None
                        and self.cur_pose_transformer is None and self.cur_actionset_runner is None)
            if now_idle:
                self.stopping = False
                self.stopped.set()
                if not self._was_idle:
                    self.node.get_logger().debug("All generators complete — robot idle")
            self._was_idle = now_idle

            if time.time() - self.voltage_timer > 0:
                voltage = serial_servo.read_vin(1, 1)
                if voltage:
                    self.voltage = voltage / 1000.0
                    self.voltage_timer = time.time() + 30.0
                else:
                    self.voltage_timer = time.time() + 5.0
                    self.voltage = 0
            time.sleep(constants.CONTROL_LOOP_PERIOD)


    def stop_running(self, timeout=0, callback=None):
        with self.lock:
            self.reset_all_new_gen()
            self.stopping = True
            self.stopped.clear()
            if timeout is None:
                self.stopped.wait()
            elif timeout > 0:
                self.stopped.wait(timeout)
        if callable(callback):
            callback()

    def set_leg_position(self, leg_id, position, duration, pseudo=False, update_pose=False):
        joints = kinematics.set_leg_position(leg_id, position)
        joints_id_radians = zip([(6 - leg_id) * 3 + i + 1 for i, s in enumerate(joints)], joints)
        if not pseudo:
            for joint_id, rad in joints_id_radians:
                new_joints_state = x_joint_control.set_joint(joint_id, rad, duration, self.joints_state)
                self.joints_state = new_joints_state
        if update_pose:
            pose = list(self.pose)
            pose[leg_id - 1] = tuple(position)
            self.pose = tuple(pose)
        return joints

    def set_joint(self, joint_id, radians, duration):
        new_joints_state = x_joint_control.set_joint(joint_id, radians, duration, self.joints_state)
        self.joints_state = new_joints_state

    def set_leg_relatively(self, leg_id, offset, duration):
        cur_pos = list(self.pose[leg_id - 1])
        new_pos = cur_pos[0] + offset[0], cur_pos[1] + offset[1], cur_pos[2] + offset[2]
        self.set_leg_position(leg_id, new_pos, duration)

    def set_pose_base(self, new_pose, duration, pseudo=False, update_pose=False):
        joints = [kinematics.set_leg_position(i + 1, position) for i, position in enumerate(new_pose)]
        joints = list(itertools.chain.from_iterable(joints[::-1]))
        joints_data = [[j, r, duration] for j, r in zip(list(range(1, 19)), joints)]
        if not pseudo:
            self.joints_state = x_joint_control.set_multi_joints(joints_data, self.joints_state)
        if update_pose:
            self.pose = tuple(map(tuple, new_pose))
        

    def set_pose(self, pose, transform, duration, interrupt=True):
        with self.lock:
            if self.pose is None:
                self.new_pose_setter = (None, None, duration)
            else:
                self.new_pose_setter = (pose, transform, duration)

    
    def set_build_in_pose(self, pose_name, duration, interrupt=True):
        self.node.get_logger().info(f"Loading built-in pose: {pose_name} (duration={duration}s)")
        with self.lock:
            pose =  getattr(build_in_pose, pose_name)
            transform = getattr(build_in_pose, pose_name + '_TRANSFORM')
            self.new_pose_setter = (pose, transform, duration)



    def transform_pose(self, translate, quaternion, duration):
        self.set_pose_base(kinematics_api.transform_quat(self.pose, translate, quaternion), duration) 
    

    def transform_absolutely(self, translate, euler, duration):
        generator = PoseTransformer(PoseTransformerParams(translation=translate, rotation=euler, absolutely=True, duration=duration))
        if generator:
            with self.lock:
                generator.send(None)
                self.new_pose_transformer = generator

    def transform_pose_2(self, translate, axis, euler, duration, degrees=True):
        rotate = R.from_euler(axis, euler, degrees=degrees)
        r = rotate.as_euler('xyz', degrees=False)
        generator = PoseTransformer(PoseTransformerParams(translation=translate, rotation=r, duration=duration))

        if generator:
            with self.lock:
                generator.send(None)
                self.new_pose_transformer = generator
    
    def cmd_vel(self, twist: geometry_msgs.msg.Twist):
        linear_x = twist.linear.x * 1000
        linear_y = twist.linear.y * 1000
        angular_z = twist.angular.z
        self._loop_count += 0  # ensure attribute exists
        if getattr(self, '_cmdvel_log_count', 0) % 50 == 0:
            self.node.get_logger().debug(
                f"cmd_vel: vx={linear_x:.1f}mm/s, vy={linear_y:.1f}mm/s, az={angular_z:.3f}rad/s "
                f"(gait={self.cmd_gait}, height={self.cmd_height}mm, period={self.cmd_period}s)")
        if not hasattr(self, '_cmdvel_log_count'):
            self._cmdvel_log_count = 0
        self._cmdvel_log_count += 1
        generator = CmdVelGenerator(CmdVelParams(
            gait =  self.cmd_gait,
            velocity_x = linear_x,
            velocity_y = linear_y,
            angular_z = angular_z,
            height = self.cmd_height,
            relative_h = False,
            period = self.cmd_period,
            linear_factor = 1.0,
            rotate_factor = 1.0
        ))
        if generator:
            with self.lock:
                generator.send(None)
                self.new_moving_generator = generator

    def set_step_mode(self,
                      gait,
                      amplitude,
                      height,
                      direction,
                      rotation,
                      duration,
                      repeat=1,
                      relative_height=False,
                      rectify=True,
                      integral=True,
                      interrupt=True,
                      feedback_cb=None):
        if gait == 11 or gait == 12 or gait == 13:
            self.node.get_logger().info(
                f"Step mode: switching to continuous cmd_vel (gait={gait}, height={height}mm, period={duration}s)")
            self.cmd_period = duration
            self.cmd_gait = gait - 10
            self.cmd_height = height
        else:
            self.set_step_mode_base(gait, amplitude, height, direction, rotation, duration, repeat, relative_height, rectify, integral, feedback_cb)


    def set_step_mode_base(self,
                      gait,
                      amplitude,
                      height,
                      direction,
                      rotation,
                      duration,
                      repeat=1,
                      relative_height=False,
                      rectify=True,
                      integral=True,
                      interrupt = True,
                      feedback_cb=None):
        generator = MovingGenerator(MovingParams(
                gait=gait,
                stride = amplitude,
                height = height,
                direction = direction,
                rotation = rotation,
                period = duration,
                repeat = repeat,
                forever = True if repeat == 0 else False,
                relative_h = relative_height,
                ))
        if generator:
            with self.lock:
                generator.send(None)
                self.new_moving_generator = generator


    def run_action_set(self, file, repeat=1, interrupt=True):
        runner = actionset_runner(self, file, repeat)
        if runner:
            with self.lock:
                self.new_actionset_runner = runner
