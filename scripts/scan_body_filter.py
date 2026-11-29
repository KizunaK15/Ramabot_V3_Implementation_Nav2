#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

class ScanBodyFilter(Node):
    def __init__(self):
        super().__init__('scan_body_filter')
        # Setengah dimensi bodi (57 cm x 50 cm) + margin aman 1.5 cm untuk 8 tiang penyangga
        self.declare_parameter('half_x', 0.30)
        self.declare_parameter('half_y', 0.265)
        self.half_x = self.get_parameter('half_x').value
        self.half_y = self.get_parameter('half_y').value

        self.sub = self.create_subscription(
            LaserScan, '/scan_raw', self.scan_cb, qos_profile_sensor_data
        )
        self.pub = self.create_publisher(
            LaserScan, '/scan', qos_profile_sensor_data
        )
        self.get_logger().info(
            f'ScanBodyFilter aktif: menyaring pantulan bodi dalam kotak +/-{self.half_x}m x +/-{self.half_y}m'
        )

    def scan_cb(self, msg: LaserScan):
        filtered = list(msg.ranges)
        angle = msg.angle_min
        for i, r in enumerate(filtered):
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                if abs(x) <= self.half_x and abs(y) <= self.half_y:
                    filtered[i] = float('inf')
            angle += msg.angle_increment

        msg.ranges = filtered
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ScanBodyFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
