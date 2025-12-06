import rclpy
import math
import numpy as np
from functools import partial
import sys
import os

current_dir = os.path.dirname(os.path.abspath(__file__))
parent_dir = os.path.dirname(current_dir)
sys.path.append(parent_dir)

try:
    from ekf_localization.ekf_localization import EkfLocalization
except ImportError:
    try:
        from src.ekf_localization.ekf_localization import EkfLocalization
    except ImportError:
         from prob_rob_labs.src.ekf_localization.ekf_localization import EkfLocalization

from sensor_msgs.msg import CameraInfo
from prob_rob_msgs.msg import Point2DArrayStamped

class EkfMeasurement(EkfLocalization):  
    def __init__(self):
        super().__init__()
        self.get_logger().info("--> Extending with Assignment 2: Measurement Model")

        self.f_x = None
        self.f_y = None
        self.c_x = None
        
        self.declare_parameter('landmark_height', 0.5)
        self.landmark_h = self.get_parameter('landmark_height').get_parameter_value().double_value

        self.create_subscription(CameraInfo, '/camera/camera_info', self.camera_info_cb, 10)

        if self.landmarks:
            for color in self.landmarks.keys():
                topic_name = f'/vision_{color}/corners'
                self.create_subscription(
                    Point2DArrayStamped,
                    topic_name,
                    partial(self.landmark_callback, color=color),
                    10
                )

    def camera_info_cb(self, msg):
        if self.f_x is None:
            self.f_x = msg.k[0]
            self.f_y = msg.k[4]
            self.c_x = msg.k[2]
            self.get_logger().info(f"Camera Params Loaded: fx={self.f_x:.2f}, cx={self.c_x:.2f}")

    def landmark_callback(self, msg, color):
        if self.f_x is None or len(msg.points) < 2:
            return

        x_coords = [p.x for p in msg.points]
        y_coords = [p.y for p in msg.points]
        
        width = max(x_coords) - min(x_coords)
        height = max(y_coords) - min(y_coords)
        
        if width > 120 or width < 5: 
            return 
            
        center_x = min(x_coords) + width / 2.0
        
        bearing_meas = math.atan2(self.c_x - center_x, self.f_x)
        dist_meas = (self.landmark_h * self.f_y) / (height * math.cos(bearing_meas))

        gt_x, gt_y = self.landmarks[color]
        
        self.get_logger().info(
            f"MEASUREMENT [{color}]: Dist={dist_meas:.2f}m, Bear={math.degrees(bearing_meas):.1f}deg || "
            f"Map Pos: ({gt_x}, {gt_y})"
        )

def main(args=None):
    rclpy.init(args=args)
    node = EkfMeasurement()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()