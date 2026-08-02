import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class JointStatesPublisher:
    def __init__(self, node: Node, rate: float = 20.0):
        self.node = node
        self.pub = node.create_publisher(JointState, 'joint_states', 10)
        self.timer = node.create_timer(1.0 / rate, self._callback)

    def _callback(self):
        controller = self.node.controller
        if controller is None:
            return
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = [
            'coxa_joint_LF', 'femur_joint_LF', 'tibia_joint_LF',
            'coxa_joint_LM', 'femur_joint_LM', 'tibia_joint_LM',
            'coxa_joint_LR', 'femur_joint_LR', 'tibia_joint_LR',
            'coxa_joint_RF', 'femur_joint_RF', 'tibia_joint_RF',
            'coxa_joint_RM', 'femur_joint_RM', 'tibia_joint_RM',
            'coxa_joint_RR', 'femur_joint_RR', 'tibia_joint_RR',
            'head_pan_joint', 'head_tilt_joint',
        ]
        msg.position = [
            float(controller.joints_state.get(n, 0.0))
            for n in msg.name
        ]
        self.pub.publish(msg)
