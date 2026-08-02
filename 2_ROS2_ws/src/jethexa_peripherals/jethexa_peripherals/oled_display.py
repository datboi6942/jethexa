#!/usr/bin/env python3

import sys
import os
import signal
import subprocess
import threading
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
import std_msgs.msg
import std_srvs.srv
import numpy as np
import queue
import psutil

from PIL import Image, ImageDraw, ImageFont

import time
import Adafruit_SSD1306
from vision_utils import fps
from wireless_utils import dev_state
from std_srvs.srv import SetBool
from std_msgs.msg import Float32
import Jetson.GPIO as GPIO
from button_helper import ButtonHelper


class Cutscens:
    def __init__(self, direction, increment, new_gram_name):
        self.direction = direction
        self.increment = increment
        self.new_gram_name = new_gram_name
        self.now_gram = None
        self.pixel_index = 0


class OledDisplayNode(Node):
    def __init__(self):
        super().__init__('oled_display_node')

        self.declare_parameter('wifi_iface', 'wlan0')
        self.declare_parameter('logo', '')

        GPIO.setmode(GPIO.BCM)
        GPIO.setup(4, GPIO.IN)
        self.btn = ButtonHelper(read_button=lambda: GPIO.input(4), clicked_cb=self.clicked_callback)

        self.voltage = 0.0
        self.voltage_sub = self.create_subscription(Float32, '/voltage', self.voltage_update, 10)

        self.screen = Adafruit_SSD1306.SSD1306_128_32(rst=None, i2c_bus=1, gpio=1, i2c_address=0x3C)
        self.screen.begin()
        self.fps = fps.FPS()

        self.lock = threading.RLock()
        self.on_off = True
        self.refresh_enable = True

        self.last_gram = None
        self.current_gram_name = "clear"
        self.current_cutscenes = None
        self.cutscenes = queue.Queue(maxsize=1)
        self.font = ImageFont.load_default()

        self.invert = False
        self.invert_interval = 30
        self.invert_timestamp = time.time()

        self.grams = {"clear": np.zeros((32, 128), dtype=np.uint8),
                      "full": np.full((32, 128), 255, dtype=np.uint8)}
        self.load_logo()
        self.sys_states_update()
        self.wifi_iface = self.get_parameter('wifi_iface').value
        self.wireless_states_update()

        self.cutscenes.put(Cutscens('bt', 1, 'logo'))
        self._logo_timer = self.create_timer(3.5, lambda: self._show_sys_cutscene())

        self._btn_timer = self.create_timer(0.05, lambda: self.btn.update_button())

        self.set_refresh_enable_srv = self.create_service(SetBool, 'set_refresh_enable', self.set_refresh_enable_srv_callback)
        self.set_on_off_srv = self.create_service(SetBool, 'on_off', self.set_on_off_srv_callback)
        self.timestamp = time.time()

        self._sys_timer = self.create_timer(1.0, self.sys_states_update)
        self._wifi_timer = self.create_timer(2.0, self.wireless_states_update)
        self._refresh_timer = self.create_timer(0.06666, self.refresh)

    def _show_sys_cutscene(self):
        self.cutscenes.put(Cutscens('bt', 4, 'sys'))
        self.destroy_timer(self._logo_timer)

    def clicked_callback(self, _):
        if self.timestamp > time.time():
            return
        self.timestamp = time.time() + 0.5
        if self.current_gram_name == 'sys':
            self.cutscenes.put_nowait(Cutscens('bt', 5, 'wireless'))
        if self.current_gram_name == 'wireless':
            self.cutscenes.put_nowait(Cutscens('bt', 5, 'sys'))

    def voltage_update(self, msg: Float32):
        self.voltage = msg.data

    def set_on_off_srv_callback(self, request, response):
        with self.lock:
            self.on_off = request.data
            if not self.on_off:
                self.screen.image(Image.fromarray(self.grams['clear']).convert('1'))
                self.screen.display()
            else:
                try:
                    self.screen.image(Image.fromarray(self.last_gram).convert('1'))
                    self.screen.display()
                    self.last_gram = None
                except Exception as e:
                    self.get_logger().error(str(e))
        response.success = True
        return response

    def display_off(self):
        self.screen.image(Image.fromarray(self.grams['clear']).convert('1'))
        self.screen.display()

    def destroy_node(self):
        self.display_off()
        super().destroy_node()

    def set_refresh_enable_srv_callback(self, request, response):
        self.refresh_enable = request.data
        response.success = True
        return response

    def load_logo(self):
        logo_param = self.get_parameter('logo').value
        if logo_param:
            logo = logo_param
        else:
            logo = os.path.join(get_package_share_directory('jethexa_peripherals'), 'resources/hiwonder_logo.png')
        gray_logo = Image.open(logo).resize((120, 14)).convert('L')
        logo_gram = np.array(gray_logo, dtype=np.uint8) // 128 * 255
        bg_gram = np.zeros((32, 128), dtype=np.uint8)
        bg_gram[9:9 + logo_gram.shape[0], 4: 4 + logo_gram.shape[1]] = logo_gram
        self.grams['logo'] = bg_gram

    def sys_states_update(self, timer_event=None):
        img = Image.new('1', (self.screen.width, self.screen.height))
        draw = ImageDraw.Draw(img)
        draw.rectangle((0, -1, self.screen.width, self.screen.height + 1), outline=0, fill=0)
        mem = psutil.virtual_memory()
        cpu = psutil.cpu_percent()
        disk = psutil.disk_usage('/')
        draw.rectangle((0, 0, self.screen.width - 1, 11), outline=0, fill=255)
        draw.text((27, 0), "SYSTEM STATE", font=self.font, fill=0)
        draw.text((4, 11), "CPU:{}%".format(cpu), font=self.font, fill=255)
        draw.text((66, 11), "MEM:{:0.1f}%".format(mem.used / mem.total * 100.0), font=self.font, fill=255)
        draw.text((4, 21), "DISK:{}%".format(int(disk.percent)), font=self.font, fill=255)
        draw.text((66, 21), "BAT:{:.2f}v".format(self.voltage), font=self.font, fill=255)
        self.grams['sys'] = np.array(img, dtype=np.uint8) * 255

    def wireless_states_update(self, timer_event=None):
        img = Image.new('1', (self.screen.width, self.screen.height))
        draw = ImageDraw.Draw(img)
        draw.rectangle((0, -1, self.screen.width, self.screen.height + 1), outline=0, fill=0)
        draw.rectangle((0, 0, self.screen.width - 1, 11), outline=0, fill=255)
        wlan_ip = psutil.net_if_addrs()[self.wifi_iface][0].address
        wlan_state = dev_state('wlan0')
        draw.text((40, 0), "WIRELESS", font=self.font, fill=0)
        draw.text((4, 11), wlan_state['mode'] + ' SSID:' + wlan_state['ssid'], font=self.font, fill=255)
        draw.text((4, 21), "IP:" + wlan_ip, font=self.font, fill=255)
        self.grams['wireless'] = np.array(img, dtype=np.uint8) * 255

    def refresh(self, timer_event=None):
        self.fps.update()
        if not self.on_off or not self.refresh_enable:
            return

        final_gram = None
        if self.current_cutscenes is None:
            try:
                self.current_cutscenes = self.cutscenes.get(block=False)
            except Exception:
                pass
            if self.current_cutscenes is not None:
                self.current_cutscenes.now_gram = self.grams[self.current_gram_name]
                self.current_cutscenes.new_gram = self.grams[self.current_cutscenes.new_gram_name]

        if self.current_cutscenes is not None:
            if self.current_cutscenes.direction == 'lr':
                self.current_cutscenes.pixel_index += self.current_cutscenes.increment
                if self.current_cutscenes.pixel_index <= 128:
                    now = self.current_cutscenes.now_gram[:, :-self.current_cutscenes.pixel_index]
                    new = self.current_cutscenes.new_gram[:, -self.current_cutscenes.pixel_index:]
                    final_gram = np.hstack((new, now))
                else:
                    self.current_gram_name = self.current_cutscenes.new_gram_name
                    self.current_cutscenes = None
            elif self.current_cutscenes.direction == 'rl':
                self.current_cutscenes.pixel_index += self.current_cutscenes.increment
                if self.current_cutscenes.pixel_index <= 128:
                    now = self.current_cutscenes.now_gram[:, self.current_cutscenes.pixel_index:]
                    new = self.current_cutscenes.new_gram[:, :self.current_cutscenes.pixel_index]
                    final_gram = np.hstack((now, new))
                else:
                    self.current_gram_name = self.current_cutscenes.new_gram_name
                    self.current_cutscenes = None
            elif self.current_cutscenes.direction == 'tb':
                self.current_cutscenes.pixel_index += self.current_cutscenes.increment
                if self.current_cutscenes.pixel_index <= 32:
                    now = self.current_cutscenes.now_gram[:-self.current_cutscenes.pixel_index, :]
                    new = self.current_cutscenes.new_gram[-self.current_cutscenes.pixel_index:, :]
                    final_gram = np.vstack((new, now))
                else:
                    self.current_gram_name = self.current_cutscenes.new_gram_name
                    self.current_cutscenes = None
            elif self.current_cutscenes.direction == 'bt':
                self.current_cutscenes.pixel_index += self.current_cutscenes.increment
                if self.current_cutscenes.pixel_index <= 32:
                    now = self.current_cutscenes.now_gram[self.current_cutscenes.pixel_index:, :]
                    new = self.current_cutscenes.new_gram[:self.current_cutscenes.pixel_index, :]
                    final_gram = np.vstack((now, new))
                else:
                    self.current_gram_name = self.current_cutscenes.new_gram_name
                    self.current_cutscenes = None
            else:
                final_gram = self.current_cutscenes.new_gram
                self.current_gram_name = self.current_cutscenes.new_gram_name
                self.current_cutscenes = None

        if final_gram is None:
            if self.current_gram_name in self.grams and self.last_gram is not self.grams[self.current_gram_name]:
                final_gram = self.grams[self.current_gram_name]

        if final_gram is not None:
            if self.invert_interval > 0 and time.time() - self.invert_timestamp > self.invert_interval:
                self.invert_timestamp = time.time()
                self.invert = not self.invert
            r_final_gram = final_gram
            if self.invert:
                r_final_gram = (final_gram + 1) * 255
            self.screen.image(Image.fromarray(r_final_gram).convert('1'))
            try:
                self.screen.display()
                self.last_gram = r_final_gram
            except Exception:
                pass


def main():
    rclpy.init()
    node = OledDisplayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
