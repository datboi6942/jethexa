import rospy
import std_msgs.msg


class VoltagePublisher:

    def __init__(self, node, rate=1):
        self._node = node
        self.publisher = rospy.Publisher('voltage', std_msgs.msg.Float32, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / rate), self.callback)

    def callback(self, timer_event):
        if self._node.controller.voltage != 0:
            msg = std_msgs.msg.Float32()
            msg.data = self._node.controller.voltage
            self.publisher.publish(msg)
