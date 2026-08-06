import rospy
from sensor_msgs.msg import JointState


class JointStatesPublisher:

    def __init__(self, node, rate=10):
        self._node = node
        self.publisher = rospy.Publisher('joint_states', JointState, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / rate), self.callback)

    def callback(self, timer_event):
        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        joints_state = self._node.controller.joints_state
        msg.name = list(joints_state.keys())
        msg.position = list(joints_state.values())
        self.publisher.publish(msg)
