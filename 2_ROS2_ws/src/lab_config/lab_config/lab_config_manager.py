#!/usr/bin/env python3

import os
import sys
import cv2
import rclpy
from rclpy.node import Node
import yaml
import numpy as np
from threading import RLock
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger, SetBool
from lab_config_interfaces.srv import StashRange, GetRange, ChangeRange, GetAllColorName


class LabConfigManagerNode(Node):
    def __init__(self):
        super().__init__('lab_config_manager')

        self.declare_parameter('config_file_path', os.path.join(sys.path[0], '../config/lab_config.yaml'))
        self.declare_parameter('color_range_list', '{}')
        self.declare_parameter('kernel_erode', 3)
        self.declare_parameter('kernel_dilate', 3)

        self.config_file_path = self.get_parameter('config_file_path').value
        self.kernel_erode = self.get_parameter('kernel_erode').value
        self.kernel_dilate = self.get_parameter('kernel_dilate').value

        color_list_str = self.get_parameter('color_range_list').value
        self.color_ranges = yaml.safe_load(color_list_str) if isinstance(color_list_str, str) else color_list_str

        self.current_range = {'min': [0, 0, 0], 'max': [100, 100, 100]}
        if 'red' in self.color_ranges:
            self.current_range = self.color_ranges['red']

        self.image_sub = None
        self.result_image_pub = self.create_publisher(Image, '~/image_result', 10)

        self.enter_srv = self.create_service(Trigger, '~/enter', self.enter_srv_callback)
        self.exit_srv = self.create_service(Trigger, '~/exit', self.exit_srv_callback)
        self.running_srv = self.create_service(SetBool, '~/set_running', self.set_running_srv_callback)
        self.save_to_disk_srv = self.create_service(Trigger, '~/save_to_disk', self.save_to_disk_srv_callback)
        self.get_color_range_srv = self.create_service(GetRange, '~/get_range', self.get_range_srv_callback)
        self.change_range_srv = self.create_service(ChangeRange, '~/change_range', self.change_range_srv_callback)
        self.stash_range_srv = self.create_service(StashRange, '~/stash_range', self.stash_range_srv_callback)
        self.get_all_color_name_srv = self.create_service(GetAllColorName, '~/get_all_color_name', self.get_all_color_name_srv_callback)

        self.heartbeat_timer = None
        self.heartbeat_srv = self.create_service(SetBool, 'heartbeat', self.heartbeat_srv_callback)

        self.declare_parameter('camera_rgb_prefix', 'camera/rgb')

    def image_callback(self, ros_image: Image):
        range_ = self.current_range
        image = np.ndarray(shape=(ros_image.height, ros_image.width, 3), dtype=np.uint8, buffer=ros_image.data)
        image_resize = cv2.resize(image, (320, 180), interpolation=cv2.INTER_NEAREST)
        frame_result = cv2.cvtColor(image_resize, cv2.COLOR_RGB2LAB)
        frame_result = cv2.GaussianBlur(frame_result, (3, 3), 3)
        mask = cv2.inRange(frame_result, tuple(range_['min']), tuple(range_['max']))
        eroded = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (self.kernel_erode, self.kernel_erode)))
        dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (self.kernel_dilate, self.kernel_dilate)))
        dilated = cv2.resize(dilated, (640, 360))
        rgb_image = cv2.cvtColor(dilated, cv2.COLOR_GRAY2RGB).tostring()
        ros_image.data = rgb_image
        ros_image.height = 360
        ros_image.width = 640
        ros_image.step = ros_image.width * 3
        self.result_image_pub.publish(ros_image)

    def enter_srv_callback(self, request, response):
        self.get_logger().info('enter')
        try:
            if self.image_sub:
                self.destroy_subscription(self.image_sub)
        except Exception as e:
            self.get_logger().error(str(e))
        camera_rgb_prefix = self.get_parameter('camera_rgb_prefix').value
        self.image_sub = self.create_subscription(Image, camera_rgb_prefix + '/image_raw', self.image_callback, 10)
        response.success = True
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('exit')
        try:
            if self.image_sub:
                self.destroy_subscription(self.image_sub)
                self.image_sub = None
        except Exception as e:
            self.get_logger().error(str(e))
        try:
            if self.heartbeat_timer:
                self.destroy_timer(self.heartbeat_timer)
                self.heartbeat_timer = None
        except Exception as e:
            self.get_logger().error(str(e))
        response.success = True
        return response

    def set_running_srv_callback(self, request, response):
        self.get_logger().info("set running called")
        response.success = True
        response.message = 'set_running'
        return response

    def save_to_disk_srv_callback(self, request, response):
        self.get_logger().info("saving thresholds to disk")
        cf = {"color_range_list": self.color_ranges}
        self.get_logger().info(str(cf))
        with open(self.config_file_path, 'w') as f:
            f.write(yaml.dump(cf, default_flow_style=False))
        response.success = True
        return response

    def get_range_srv_callback(self, request, response):
        self.get_logger().info(str(request))
        ranges = self.get_parameter('color_range_list').value
        color_ranges = yaml.safe_load(ranges) if isinstance(ranges, str) else ranges
        if request.color_name in color_ranges:
            response.success = True
            response.min = color_ranges[request.color_name]['min']
            response.max = color_ranges[request.color_name]['max']
        else:
            response.success = False
        return response

    def change_range_srv_callback(self, request, response):
        self.get_logger().info(str(request))
        self.current_range = dict(min=list(request.min), max=list(request.max))
        response.success = True
        return response

    def stash_range_srv_callback(self, request, response):
        self.get_logger().info(str(request))
        ranges_param = self.get_parameter('color_range_list').value
        ranges = yaml.safe_load(ranges_param) if isinstance(ranges_param, str) else ranges_param
        ranges[request.color_name] = self.current_range
        self.set_parameters([rclpy.parameter.Parameter('color_range_list', value=yaml.dump(ranges))])
        self.color_ranges = ranges
        response.success = True
        return response

    def get_all_color_name_srv_callback(self, request, response):
        self.get_logger().info(str(request))
        ranges_param = self.get_parameter('color_range_list').value
        ranges = yaml.safe_load(ranges_param) if isinstance(ranges_param, str) else ranges_param
        response.color_names = list(ranges.keys())
        return response

    def heartbeat_timeout_callback(self):
        self.get_logger().info("heartbeat timeout. exiting...")
        self.exit_srv_callback(Trigger.Request(), Trigger.Response())

    def heartbeat_srv_callback(self, request, response):
        try:
            if self.heartbeat_timer:
                self.destroy_timer(self.heartbeat_timer)
                self.heartbeat_timer = None
        except Exception as e:
            self.get_logger().error(str(e))
        self.get_logger().debug("Heartbeat, " + str(request))
        if request.data:
            self.heartbeat_timer = self.create_timer(5.0, self.heartbeat_timeout_callback)
        response.success = True
        return response


def main():
    rclpy.init()
    node = LabConfigManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
