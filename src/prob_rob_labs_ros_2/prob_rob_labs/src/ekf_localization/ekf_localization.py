import rclpy
from rclpy.node import Node
import yaml
import os

class EkfLocalization(Node):
    def __init__(self):
        super().__init__('ekf_localization')
        self.get_logger().info("EKF Localization Node Started (Assignment 1 Base)")

        # --- Assignment 1: 声明参数 ---
        # 允许在启动时通过命令行传入地图路径
        self.declare_parameter('map_file', '')
        
        # 获取参数值
        map_path = self.get_parameter('map_file').get_parameter_value().string_value
        
        self.landmarks = {}
        
        # --- 加载地图逻辑 ---
        if map_path:
            self.get_logger().info(f"Loading map from: {map_path}")
            try:
                with open(map_path, 'r') as f:
                    data = yaml.safe_load(f)
                
                # 解析 YAML 数据到字典 self.landmarks
                if 'landmarks' in data:
                    for color, coords in data['landmarks'].items():
                        self.landmarks[color] = (coords['x'], coords['y'])
                    
                    self.get_logger().info(f"Assignment 1 SUCCESS: Loaded {len(self.landmarks)} landmarks.")
                    self.get_logger().info(f"Map Data: {self.landmarks}")
                else:
                    self.get_logger().error("YAML file format incorrect: 'landmarks' key missing.")
                    
            except Exception as e:
                self.get_logger().error(f"Failed to load map: {e}")
        else:
            self.get_logger().warn("No 'map_file' parameter provided! Use --ros-args -p map_file:=...")

def main(args=None):
    rclpy.init(args=args)
    node = EkfLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()