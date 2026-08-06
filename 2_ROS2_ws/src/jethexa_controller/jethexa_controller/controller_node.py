#!/usr/bin/env python3

import time
import math
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import Quaternion, Point, Vector3, TransformStamped, TwistWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController

from jethexa_controller_interfaces.msg import (
    Traveling, TransformEuler, LegPosition, RunActionSet, Pose as JetPose
)
from jethexa_controller_interfaces.srv import (
    SetPose1, SetPose2, PoseTransform
)

try:
    import jethexa_sdk.buzzer as buzzer
except ImportError:
    class _DummyBuzzer:
        @staticmethod
        def on(): pass
        @staticmethod
        def off(): pass
    buzzer = _DummyBuzzer()
from jethexa_controller import jethexa, build_in_pose, config
from jethexa_controller.z_voltage_publisher import VoltagePublisher
from jethexa_controller.z_joint_states_publisher import JointStatesPublisher


class JetHexaController(Node):

    def __init__(self):
        super().__init__('jethexa_controller')

        self.declare_parameter('mode', 'main')
        self.declare_parameter('odom_enable', False)
        self.declare_parameter('tf_prefix', '')
        self.declare_parameter('action_sets_path', '/home/hiwonder/ActionSets')
        self.declare_parameter('startup_delay', 2.0)
        self.declare_parameter('velocity_scale_enabled', False)
        self.declare_parameter('simulation', False)

        mode = self.get_parameter('mode').value
        self._odom_enable = self.get_parameter('odom_enable').value
        self._tf_prefix = self.get_parameter('tf_prefix').value
        self._action_sets_path = self.get_parameter('action_sets_path').value
        startup_delay = self.get_parameter('startup_delay').value
        velocity_scale = self.get_parameter('velocity_scale_enabled').value
        simulation = self.get_parameter('simulation').value

        self.get_logger().info(
            f"Controller node starting: mode={mode}, simulation={simulation}, "
            f"odom_enable={self._odom_enable}, velocity_scale={velocity_scale}, "
            f"startup_delay={startup_delay}s, tf_prefix='{self._tf_prefix}', "
            f"action_sets_path='{self._action_sets_path}'")

        if self._tf_prefix and not self._tf_prefix.endswith('/'):
            self._tf_prefix += '/'

        if simulation:
            self._setup_simulation()

        self.controller = jethexa.JetHexa(self)
        self.voltage_publisher = VoltagePublisher(self, rate=1)
        self.joint_states_publisher = JointStatesPublisher(self, rate=20)

        topic_prefix, cmd_vel_topics = self._resolve_topics(mode)
        self.get_logger().info(f"Topic prefix='{topic_prefix}', cmd_vel topics={cmd_vel_topics}")

        self.set_pose1_srv = self.create_service(SetPose1, f'{topic_prefix}set_pose_1', self._set_pose1_cb)
        self.set_pose2_srv = self.create_service(SetPose2, f'{topic_prefix}set_pose_2', self._set_pose2_cb)
        self.pose_transform_srv = self.create_service(PoseTransform, f'{topic_prefix}pose_transform', self._pose_transform_cb)

        self.create_subscription(TransformEuler, f'{topic_prefix}pose_transform_euler', self._pose_transform_euler_cb, 10)
        self.create_subscription(JetPose, f'{topic_prefix}set_pose_euler', self._set_pose_euler_cb, 10)
        self.create_subscription(LegPosition, f'{topic_prefix}set_leg_absolute', self._set_leg_absolute_cb, 10)
        self.create_subscription(LegPosition, f'{topic_prefix}set_leg_relatively', self._set_leg_relatively_cb, 10)
        self.create_subscription(TransformEuler, f'{topic_prefix}set_head_absolute', self._head_absolute_cb, 10)
        self.create_subscription(TransformEuler, f'{topic_prefix}set_head_relatively', self._head_relatively_cb, 10)
        self.create_subscription(Traveling, f'{topic_prefix}traveling', self._set_traveling_cb, 10)
        self.create_subscription(RunActionSet, f'{topic_prefix}run_actionset', self._run_action_set_cb, 10)
        self.create_subscription(Odometry, 'odom/filtered', self._odom_callback, 10)

        for topic in cmd_vel_topics:
            if velocity_scale:
                self.create_subscription(Twist, topic, self._cmd_vel_scaled_cb, 10)
            else:
                self.create_subscription(Twist, topic, self.controller.cmd_vel, 10)

        if self._odom_enable:
            self._last_time_odometry = time.time()
            self._odom_trans_pub = self.create_publisher(TransformStamped, '~/middle_tf', 10)
            self._odometry_pub = self.create_publisher(Odometry, 'odom/raw', 10)
            self._twist_pub = self.create_publisher(TwistWithCovarianceStamped, 'twist_raw', 10)
            self._odom_timer = self.create_timer(0.02, self._odometry_publish)
            self.get_logger().info("Odometry publishing enabled (odom/raw, twist_raw, middle_tf at 50Hz)")

        if startup_delay > 0:
            self._startup_timer = self.create_timer(startup_delay, self._on_start)
        else:
            self._on_start_immediate()

        self.get_logger().info("Controller node initialization complete")

    def _setup_simulation(self):
        from jethexa_controller import sim_servo_bridge, x_joint_control
        from jethexa_controller import jethexa as jethexa_mod

        self.get_logger().info("SIMULATION MODE: enabling sim bridge and monkey-patching serial_servo")
        config.SIMULATE = True
        sim_servo_bridge.init_sim(self)
        x_joint_control.serial_servo = sim_servo_bridge
        jethexa_mod.serial_servo = sim_servo_bridge
        self._sim_flush_timer = self.create_timer(0.02, sim_servo_bridge.flush)
        self.get_logger().info("Simulation setup complete — sim bridge active at 50Hz flush")
        self._activation_timer = self.create_timer(10.0, self._activate_controllers)

    def _activate_controllers(self):
        self.get_logger().info("Controller activation: starting non-blocking state machine")
        self.destroy_timer(self._activation_timer)
        self._ctrl_sequence = ['joint_state_broadcaster', 'joint_trajectory_controller']
        self._ctrl_state = 127
        self._ctrl_future = None
        self._ctrl_polls = 0
        self._ctrl_list_cli = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self._ctrl_load_cli = self.create_client(LoadController, '/controller_manager/load_controller')
        self._ctrl_cfg_cli = self.create_client(ConfigureController, '/controller_manager/configure_controller')
        self._ctrl_switch_cli = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self._activation_timer = self.create_timer(0.5, self._activation_poll)

    def _activation_poll(self):
        self._ctrl_polls += 1
        if self._ctrl_polls > 240:
            self.get_logger().error(f"Controller activation timed out after 120s (state={self._ctrl_state})")
            self.destroy_timer(self._activation_timer)
            return

        # States: 127=pre-check, 128=list result, 0=load JSB, 1=load JTC, 2=configure JSB,
        #         3=configure JTC, 4=activate, 5=done
        if self._ctrl_state == 127:
            if not self._ctrl_list_cli.service_is_ready():
                if self._ctrl_polls % 10 == 1:
                    self.get_logger().info("Waiting for list_controllers service...", throttle_duration_sec=5)
                return
            self._ctrl_state = 128
            self._ctrl_future = self._ctrl_list_cli.call_async(ListControllers.Request())
            return

        if self._ctrl_state == 128:
            if not self._ctrl_future.done():
                return
            try:
                result = self._ctrl_future.result()
                active = {c.name for c in result.controller if c.state == 'active'}
            except Exception as e:
                self.get_logger().warn(f"list_controllers failed: {e}")
                active = set()
            self._ctrl_future = None
            needed = set(self._ctrl_sequence)
            if needed <= active:
                self.get_logger().info(f"Controllers already active: {sorted(needed)} — skipping")
                self._ctrl_state = 5
                return
            # Only load/configure/activate the controllers that are missing.
            # Re-loading an already-active controller fails and would destroy
            # the activation timer, leaving the missing one never activated.
            missing = [c for c in self._ctrl_sequence if c not in active]
            self.get_logger().info(
                f"Activating missing controller(s): {missing} "
                f"(already active: {sorted(needed & active)})"
            )
            self._ctrl_sequence = missing
            self._ctrl_state = 0

        if self._ctrl_state == 0:
            if not self._ctrl_load_cli.service_is_ready():
                if self._ctrl_polls % 10 == 1:
                    self.get_logger().info("Waiting for load_controller service...", throttle_duration_sec=5)
                return
            self._ctrl_state = 1
            req = LoadController.Request()
            req.name = self._ctrl_sequence[0]
            self.get_logger().info(f"Loading controller: {req.name}")
            self._ctrl_future = self._ctrl_load_cli.call_async(req)
            return

        if self._ctrl_state == 1:
            if not self._ctrl_future.done():
                return
            result = self._ctrl_future.result()
            if result is None or not result.ok:
                self.get_logger().error(f"Load failed for {self._ctrl_sequence[0]}")
                self.destroy_timer(self._activation_timer)
                return
            self.get_logger().info(f"Loaded: {self._ctrl_sequence[0]}")
            if len(self._ctrl_sequence) > 1:
                self._ctrl_state = 2
                req = LoadController.Request()
                req.name = self._ctrl_sequence[1]
                self.get_logger().info(f"Loading controller: {req.name}")
                self._ctrl_future = self._ctrl_load_cli.call_async(req)
                return
            self._ctrl_state = 3
            if not self._ctrl_cfg_cli.service_is_ready():
                self.get_logger().info("Waiting for configure_controller service...", throttle_duration_sec=5)
                return
            req = ConfigureController.Request()
            req.name = self._ctrl_sequence[0]
            self.get_logger().info(f"Configuring controller: {req.name}")
            self._ctrl_future = self._ctrl_cfg_cli.call_async(req)
            return

        if self._ctrl_state == 2:
            if not self._ctrl_future.done():
                return
            result = self._ctrl_future.result()
            if result is None or not result.ok:
                self.get_logger().error(f"Load failed for {self._ctrl_sequence[1]}")
                self.destroy_timer(self._activation_timer)
                return
            self.get_logger().info(f"Loaded: {self._ctrl_sequence[1]}")
            self._ctrl_state = 3
            if not self._ctrl_cfg_cli.service_is_ready():
                self.get_logger().info("Waiting for configure_controller service...", throttle_duration_sec=5)
                return
            req = ConfigureController.Request()
            req.name = self._ctrl_sequence[0]
            self.get_logger().info(f"Configuring controller: {req.name}")
            self._ctrl_future = self._ctrl_cfg_cli.call_async(req)
            return

        if self._ctrl_state == 3:
            if not self._ctrl_future.done():
                return
            result = self._ctrl_future.result()
            if result is None or not result.ok:
                self.get_logger().error(f"Configure failed for {self._ctrl_sequence[0]}")
                self.destroy_timer(self._activation_timer)
                return
            self.get_logger().info(f"Configured: {self._ctrl_sequence[0]}")
            if len(self._ctrl_sequence) > 1:
                self._ctrl_state = 4
                req = ConfigureController.Request()
                req.name = self._ctrl_sequence[1]
                self.get_logger().info(f"Configuring controller: {req.name}")
                self._ctrl_future = self._ctrl_cfg_cli.call_async(req)
                return
            self._ctrl_state = 5
            if not self._ctrl_switch_cli.service_is_ready():
                self.get_logger().info("Waiting for switch_controller service...", throttle_duration_sec=5)
                return
            req = SwitchController.Request()
            req.activate_controllers = self._ctrl_sequence
            req.strictness = SwitchController.Request.BEST_EFFORT
            req.timeout = Duration(sec=60)
            self.get_logger().info(f"Activating: {self._ctrl_sequence} (timeout=60s)")
            self._ctrl_future = self._ctrl_switch_cli.call_async(req)
            return

        if self._ctrl_state == 4:
            if not self._ctrl_future.done():
                return
            result = self._ctrl_future.result()
            if result is None or not result.ok:
                self.get_logger().error(f"Configure failed for {self._ctrl_sequence[1]}")
                self.destroy_timer(self._activation_timer)
                return
            self.get_logger().info(f"Configured: {self._ctrl_sequence[1]}")
            self._ctrl_state = 5
            if not self._ctrl_switch_cli.service_is_ready():
                self.get_logger().info("Waiting for switch_controller service...", throttle_duration_sec=5)
                return
            req = SwitchController.Request()
            req.activate_controllers = self._ctrl_sequence
            req.strictness = SwitchController.Request.BEST_EFFORT
            req.timeout = Duration(sec=60)
            self.get_logger().info(f"Activating: {self._ctrl_sequence} (timeout=60s)")
            self._ctrl_future = self._ctrl_switch_cli.call_async(req)
            return

        if self._ctrl_state == 5:
            if self._ctrl_future is None:
                self.get_logger().info("Controllers pre-validated — activation complete")
                self._ctrl_state = -1
                self.destroy_timer(self._activation_timer)
                return
            if not self._ctrl_future.done():
                if self._ctrl_polls % 20 == 1:
                    self.get_logger().info(f"Waiting for switch_controller (t+{self._ctrl_polls * 0.5:.0f}s)...")
                return
            result = self._ctrl_future.result()
            if result is not None and result.ok:
                self.get_logger().info("All controllers activated successfully")
            else:
                self.get_logger().warn(f"Switch returned: {result}")
            self._ctrl_state = 6
            self.destroy_timer(self._activation_timer)
            return

    def _resolve_topics(self, mode):
        if mode == 'group':
            return '/jethexa_controller/', ['/jethexa_controller/cmd_vel']
        elif mode == 'ros_app':
            return '~/', ['/cmd_vel']
        else:
            return '~/', ['~/cmd_vel', 'cmd_vel']

    def _on_start(self):
        self.get_logger().info("Startup sequence: loading DEFAULT_POSE...")
        self.controller.set_build_in_pose('DEFAULT_POSE', 2)
        try:
            buzzer.on()
            time.sleep(0.1)
            buzzer.off()
        except Exception as e:
            self.get_logger().debug(f"Buzzer unavailable during startup: {e}")
        self.destroy_timer(self._startup_timer)

    def _on_start_immediate(self):
        self.get_logger().info("Startup sequence (immediate): loading DEFAULT_POSE...")
        self.controller.set_build_in_pose('DEFAULT_POSE', 2)
        try:
            buzzer.on()
            time.sleep(0.1)
            buzzer.off()
        except Exception as e:
            self.get_logger().debug(f"Buzzer unavailable during startup: {e}")

    def _cmd_vel_scaled_cb(self, msg: Twist):
        lx = msg.linear.x * 0.1
        ly = msg.linear.y * 0.1
        az = max(min(msg.angular.z, 0.25), -0.25)
        self.get_logger().debug(
            f"Scaled cmd_vel: ({msg.linear.x:.3f},{msg.linear.y:.3f},{msg.angular.z:.3f}) "
            f"-> ({lx:.3f},{ly:.3f},{az:.3f})")
        msg.linear.x = lx
        msg.linear.y = ly
        msg.angular.z = az
        self.controller.cmd_vel(msg)

    def _odom_callback(self, msg: Odometry):
        o = msg.pose.pose.orientation
        r = R.from_quat([o.x, o.y, o.z, o.w])
        yaw = r.as_euler('xyz', degrees=False)
        self.controller.real_pose_yaw = yaw[-1]

    def _head_absolute_cb(self, msg: TransformEuler):
        yaw = msg.rotation.z
        pitch = msg.rotation.y
        self.get_logger().info(f"Set head absolutly pitch:{pitch} yaw:{yaw}")
        try:
            self.controller.set_joint(19, yaw, msg.duration)
            self.controller.set_joint(20, pitch, msg.duration)
        except Exception as e:
            self.get_logger().error(str(e))

    def _head_relatively_cb(self, msg: TransformEuler):
        yaw = msg.rotation.z
        pitch = msg.rotation.y
        old_yaw = self.controller.joints_state['head_pan_joint']
        old_pitch = self.controller.joints_state['head_tilt_joint']
        new_yaw = old_yaw + yaw
        new_pitch = old_pitch + pitch
        if new_pitch < -0.35:
            self.get_logger().warn(f"Head pitch rejected — {new_pitch:.3f} below -0.35 minimum limit")
            return
        try:
            self.controller.set_joint(19, new_yaw, msg.duration)
            self.controller.set_joint(20, new_pitch, msg.duration)
        except Exception as e:
            self.get_logger().error(str(e))

    def _set_traveling_cb(self, msg: Traveling):
        gait = msg.gait
        height = msg.height
        stride = msg.stride
        direction = msg.direction
        rotation = msg.rotation
        steps = msg.steps
        period = msg.time
        interrupt = msg.interrupt
        relative_height = msg.relative_height
        try:
            if gait > 0:
                self.get_logger().debug(
                    f"Traveling: gait={gait}, stride={stride}mm, height={height}mm, "
                    f"direction={direction:.2f}rad, rotation={rotation:.2f}, steps={steps}")
                self.controller.set_step_mode(
                    gait, stride, height, direction, rotation,
                    period, steps, interrupt=interrupt, relative_height=relative_height)
            else:
                if gait == 0:
                    self.get_logger().debug("Traveling: stop+pose (gait=0)")
                    self.controller.stop_running(timeout=None, callback=lambda: self.controller.set_pose(None, None, period))
                elif gait == -1:
                    self.get_logger().debug("Traveling: stop only (gait=-1)")
                    self.controller.stop_running()
                elif gait == -2:
                    self.get_logger().debug("Traveling: reset to DEFAULT_POSE (gait=-2)")
                    self.controller.set_build_in_pose('DEFAULT_POSE', period)
        except Exception as e:
            self.get_logger().error(str(e))

    def _set_leg_absolute_cb(self, msg: LegPosition):
        try:
            self.controller.set_leg_position(
                msg.leg_id,
                (msg.position.x, msg.position.y, msg.position.z),
                msg.duration)
        except Exception as e:
            self.get_logger().error(f"set_leg_absolute failed: {e}")

    def _set_leg_relatively_cb(self, msg: LegPosition):
        try:
            offset = msg.position.x, msg.position.y, msg.position.z
            cur_pos = list(self.controller.pose[msg.leg_id - 1])
            new_pos = cur_pos[0] + offset[0], cur_pos[1] + offset[1], cur_pos[2] + offset[2]
            self.controller.set_leg_position(msg.leg_id, new_pos, msg.duration)
        except Exception as e:
            self.get_logger().error(f"set_leg_relatively failed: {e}")

    def _odometry_publish(self):
        from rclpy.time import Time
        cur_time = self.get_clock().now().to_msg()
        cur_quat = R.from_euler('xyz', [
            -self.controller.transform[1][0],
            -self.controller.transform[1][1],
            self.controller.pose_yaw
        ], False).as_quat()
        cur_position = self.controller.position

        odom_trans = TransformStamped()
        odom_trans.header.stamp = cur_time
        odom_trans.header.frame_id = f"{self._tf_prefix}odom"
        odom_trans.child_frame_id = f"{self._tf_prefix}base_link"
        translation = Vector3()
        rotation = Quaternion()
        translation.x, translation.y, translation.z = [float(v) for v in cur_position]
        rotation.x, rotation.y, rotation.z, rotation.w = [float(v) for v in cur_quat]
        odom_trans.transform.translation = translation
        odom_trans.transform.rotation = rotation
        self._odom_trans_pub.publish(odom_trans)

        odom = Odometry()
        odom.header.stamp = cur_time
        odom.header.frame_id = f"{self._tf_prefix}odom"
        odom.child_frame_id = f"{self._tf_prefix}base_link"
        position = Point()
        orientation = Quaternion()
        position.x, position.y, position.z = [float(v) for v in cur_position]
        orientation.x, orientation.y, orientation.z, orientation.w = [float(v) for v in cur_quat]
        odom.pose.pose.position = position
        odom.pose.pose.orientation = orientation
        odom.pose.covariance[0] = 0.001
        odom.pose.covariance[7] = 0.001
        odom.pose.covariance[14] = 1000000.0
        odom.pose.covariance[21] = 1000000.0
        odom.pose.covariance[28] = 1000000.0
        odom.pose.covariance[35] = 1000.0
        odom.twist.twist.linear.x = float(self.controller.linear_x)
        odom.twist.twist.linear.y = float(self.controller.linear_y)
        odom.twist.twist.angular.z = float(self.controller.angular_z)
        odom.twist.covariance = odom.pose.covariance

        twist = TwistWithCovarianceStamped()
        twist.header.frame_id = 'odom'
        twist.header.stamp = cur_time
        twist.twist.twist.linear.x = float(self.controller.linear_x)
        twist.twist.twist.linear.y = float(self.controller.linear_y)
        twist.twist.twist.angular.z = float(self.controller.angular_z)
        twist.twist.covariance = odom.pose.covariance
        self._odometry_pub.publish(odom)
        self._twist_pub.publish(twist)

    def _set_pose1_cb(self, request, response):
        self.get_logger().info("set_pose_1 called")
        try:
            self.controller.set_build_in_pose(request.pose, request.duration)
            response.result = 0
            response.message = 'ok'
        except Exception as e:
            self.get_logger().error(str(e))
            response.result = -1
            response.message = str(e)
        return response

    def _set_pose2_cb(self, request, response):
        self.get_logger().info("set_pose_2 called")
        try:
            pose = [(p.x, p.y, p.z) for p in request.pose]
            self.controller.set_pose(pose, ((0.0, 0.0, 120.0), (0.0, 0.0, 0.0)), request.duration, interrupt=request.interrupt)
            response.result = 0
            response.message = 'ok'
        except Exception as e:
            self.get_logger().error(str(e))
            response.result = -1
            response.message = str(e)
        return response

    def _set_pose_euler_cb(self, msg: JetPose):
        try:
            self.controller.transform_absolutely(
                (msg.position.x, msg.position.y, msg.position.z),
                (msg.orientation.roll, msg.orientation.pitch, msg.orientation.yaw), 0.4)
        except Exception as e:
            self.get_logger().error(f"set_pose_euler failed: {e}")

    def _pose_transform_cb(self, request, response):
        try:
            t = request.transform
            translate = (t.translation.x, t.translation.y, t.translation.z)
            quaternion = (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
            self.controller.transform_pose(translate, quaternion, request.duration)
            response.result = 0
            response.message = 'ok'
        except Exception as e:
            self.get_logger().error(str(e))
            response.result = -1
            response.message = str(e)
        return response

    def _pose_transform_euler_cb(self, msg: TransformEuler):
        translation = msg.translation.x, msg.translation.y, msg.translation.z
        rotation = msg.rotation.x, msg.rotation.y, msg.rotation.z
        try:
            self.controller.transform_pose_2(translation, "xyz", rotation, msg.duration, degrees=False)
        except Exception as e:
            self.get_logger().error(str(e))

    def _run_action_set_cb(self, msg: RunActionSet):
        self.get_logger().info(f"{msg.action_path}, {msg.repeat}")
        file_path = self._action_sets_path + '/' + msg.action_path if msg.default_path else msg.action_path
        self.controller.run_action_set(file_path, msg.repeat)


def main():
    rclpy.init()
    node = JetHexaController()
    node.get_logger().info("Controller node started — entering spin...")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt received")
    finally:
        node.get_logger().info("Controller node shutting down...")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
