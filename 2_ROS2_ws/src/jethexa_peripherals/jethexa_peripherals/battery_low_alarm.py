#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node
import std_msgs.msg
from jethexa_sdk import buzzer


class BatteryLowAlarmNode(Node):
    def __init__(self):
        super().__init__('battery_low_alarm_node')
        self.beep = False
        self.beep_on = False
        self._timer = None
        self.voltage_sub = self.create_subscription(
            std_msgs.msg.Float32, 'voltage', self.voltage_update, 10)

    def voltage_update(self, msg: std_msgs.msg.Float32):
        voltage = msg.data
        if voltage > 5.0 and voltage < 9.8:
            if not self.beep:
                self.beep = True
                self._timer_callback()

    def _timer_callback(self):
        if self.beep:
            if self.beep_on:
                self.beep_on = False
                buzzer.off()
            else:
                self.beep_on = True
                buzzer.on()
            self._timer = self.create_timer(0.5, self._timer_callback)
        else:
            buzzer.off()
            if self._timer:
                self.destroy_timer(self._timer)
                self._timer = None

    def destroy_node(self):
        self.beep = False
        if self._timer:
            self.destroy_timer(self._timer)
        buzzer.off()
        super().destroy_node()


def main():
    rclpy.init()
    node = BatteryLowAlarmNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
