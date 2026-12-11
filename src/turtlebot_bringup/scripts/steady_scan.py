#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

BEAMS = 230


class SteadyScan(Node):
    def __init__(self):
        super().__init__("steady_scan")
        self.publisher = self.create_publisher(
            LaserScan, "scan_steady", qos_profile_sensor_data
        )
        self.create_subscription(
            LaserScan, "scan", self.on_scan, qos_profile_sensor_data
        )

    def on_scan(self, scan):
        count = len(scan.ranges)
        scan.ranges = [scan.ranges[i * count // BEAMS] for i in range(BEAMS)]
        scan.intensities = []
        scan.angle_min = 0.0
        scan.angle_increment = 2 * math.pi / BEAMS
        scan.angle_max = scan.angle_increment * (BEAMS - 1)
        self.publisher.publish(scan)


rclpy.init()
rclpy.spin(SteadyScan())
