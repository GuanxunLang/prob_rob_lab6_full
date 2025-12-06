import rclpy
import math
import numpy as np
import sys
import os

# --- Path Configuration ---
current_dir = os.path.dirname(os.path.abspath(__file__))
parent_dir = os.path.dirname(current_dir)
sys.path.append(parent_dir)

try:
    from ekf_measurement.ekf_measurement import EkfMeasurement
except ImportError:
    from src.ekf_measurement.ekf_measurement import EkfMeasurement

from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from std_msgs.msg import Float64
import tf_transformations 

class EkfFilter(EkfMeasurement):
    def __init__(self):
        super().__init__()
        self.get_logger().info("--> EKF Final: Continuous Monitoring Enabled")

        # === EKF State Initialization ===
        self.x = np.zeros(3) 
        self.P = np.eye(3) * 0.1 
        self.Q = np.diag([0.002, 0.002, 0.001]) 
        self.R = np.diag([0.1, 0.1])

        self.last_odom_time = None

        # === Publishers ===
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/ekf_pose', 10)
        self.pub_err_pos = self.create_publisher(Float64, '/ekf/error/position', 10)
        self.pub_err_yaw = self.create_publisher(Float64, '/ekf/error/yaw', 10)
        self.pub_var_x = self.create_publisher(Float64, '/ekf/variance/x', 10)

        # === Subscribers ===
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(PoseStamped, '/tb3/ground_truth/pose', self.gt_callback, 10)

    # =========================================================
    # Helper: Publish PoseWithCovarianceStamped
    # =========================================================
    def publish_est_pose(self, stamp):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = "map" # Change to 'odom' if you want Rviz without TF
        
        msg.pose.pose.position.x = self.x[0]
        msg.pose.pose.position.y = self.x[1]
        
        half_yaw = self.x[2] * 0.5
        msg.pose.pose.orientation.z = math.sin(half_yaw)
        msg.pose.pose.orientation.w = math.cos(half_yaw)

        # Flatten 3x3 P into 6x6 array for ROS message
        cov = np.zeros(36)
        cov[0]  = self.P[0,0]; cov[1]  = self.P[0,1]; cov[5]  = self.P[0,2]
        cov[6]  = self.P[1,0]; cov[7]  = self.P[1,1]; cov[11] = self.P[1,2]
        cov[30] = self.P[2,0]; cov[31] = self.P[2,1]; cov[35] = self.P[2,2]
        msg.pose.covariance = cov.tolist()
        
        self.pose_pub.publish(msg)

    # =========================================================
    # Prediction Step (Assignment 3) + Continuous Logging
    # =========================================================
    def odom_callback(self, msg):
        current_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_odom_time is None:
            self.last_odom_time = current_time
            return
        dt = current_time - self.last_odom_time
        self.last_odom_time = current_time
        if dt <= 0: return

        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z
        theta = self.x[2]

        # Motion Model
        if abs(w) < 1e-5: 
            dx = v * math.cos(theta) * dt
            dy = v * math.sin(theta) * dt
            dtheta = 0.0
            G = np.eye(3)
            G[0, 2] = -v * math.sin(theta) * dt
            G[1, 2] =  v * math.cos(theta) * dt
        else: 
            r = v / w
            dx = -r * math.sin(theta) + r * math.sin(theta + w * dt)
            dy =  r * math.cos(theta) - r * math.cos(theta + w * dt)
            dtheta = w * dt
            G = np.eye(3)
            G[0, 2] = (v/w) * (-math.cos(theta) + math.cos(theta + w*dt))
            G[1, 2] = (v/w) * (-math.sin(theta) + math.sin(theta + w*dt))

        self.x[0] += dx
        self.x[1] += dy
        self.x[2] += dtheta
        self.x[2] = self.normalize_angle(self.x[2]) 

        self.P = G @ self.P @ G.T + self.Q

        self.publish_est_pose(msg.header.stamp)
        self.pub_var_x.publish(Float64(data=self.P[0,0]))

    # =========================================================
    # Correction Step (Assignment 4) + Jump Logging
    # =========================================================
    def landmark_callback(self, msg, color):
        if self.f_x is None or len(msg.points) < 2: return

        x_coords = [p.x for p in msg.points]
        y_coords = [p.y for p in msg.points]
        width = max(x_coords) - min(x_coords)
        height = max(y_coords) - min(y_coords)
        if width > 120 or width < 5: return 
        center_x = min(x_coords) + width / 2.0
        
        bearing_meas = math.atan2(self.c_x - center_x, self.f_x)
        dist_meas = (self.landmark_h * self.f_y) / (height * math.cos(bearing_meas))
        z_meas = np.array([dist_meas, bearing_meas])

        lm_x, lm_y = self.landmarks[color]
        dx = lm_x - self.x[0]
        dy = lm_y - self.x[1]
        q = dx**2 + dy**2
        dist_pred = math.sqrt(q)
        bearing_pred = self.normalize_angle(math.atan2(dy, dx) - self.x[2])
        z_hat = np.array([dist_pred, bearing_pred])

        H = np.array([[-dx/dist_pred, -dy/dist_pred, 0], [dy/q, -dx/q, -1]])
        y = z_meas - z_hat
        y[1] = self.normalize_angle(y[1])

        try:
            S = H @ self.P @ H.T + self.R
            K = self.P @ H.T @ np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return

        x_before = self.x.copy()

        self.x = self.x + K @ y
        self.x[2] = self.normalize_angle(self.x[2])
        self.P = (np.eye(3) - K @ H) @ self.P

        self.publish_est_pose(self.get_clock().now().to_msg())
        
        # --- LOGGING: Correction Event ---
        shift = np.linalg.norm(self.x[:2] - x_before[:2])
        self.get_logger().info(
            f"!!! UPDATE [{color}] !!! Shift={shift:.4f}m | Uncertainty Dropped to: {self.P[0,0]:.4f}"
        )

    # =========================================================
    # Error Calculation + Continuous Status Logging
    # =========================================================
    def gt_callback(self, msg):
        gt_x = msg.pose.position.x
        gt_y = msg.pose.position.y
        q = msg.pose.orientation
        _, _, gt_yaw = tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])

        pos_error = math.sqrt((self.x[0] - gt_x)**2 + (self.x[1] - gt_y)**2)
        yaw_error = abs(self.normalize_angle(self.x[2] - gt_yaw))

        self.pub_err_pos.publish(Float64(data=pos_error))
        self.pub_err_yaw.publish(Float64(data=yaw_error))

        # --- LOGGING: Continuous Status (Every time GT is received) ---
        # print format: [Status] Error: 0.123m | Uncertainty: 0.054
        self.get_logger().info(
            f"[Monitor] Error: {pos_error:.4f}m | Uncertainty(Pxx): {self.P[0,0]:.4f}",
            throttle_duration_sec=0.3
        )

    def normalize_angle(self, angle):
        return (angle + math.pi) % (2 * math.pi) - math.pi

def main(args=None):
    rclpy.init(args=args)
    node = EkfFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()