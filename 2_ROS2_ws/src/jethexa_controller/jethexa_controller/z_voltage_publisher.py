from rclpy.node import Node
from std_msgs.msg import Float32


class VoltagePublisher:
    def __init__(self, node: Node, rate: float = 1.0):
        self.node = node
        self.pub = node.create_publisher(Float32, 'voltage', 10)
        self.timer = node.create_timer(1.0 / rate, self._callback)

    def _callback(self):
        controller = self.node.controller
        if controller is None:
            return
        try:
            voltage = controller.vin
            msg = Float32(data=float(voltage))
            self.pub.publish(msg)
        except Exception:
            pass
