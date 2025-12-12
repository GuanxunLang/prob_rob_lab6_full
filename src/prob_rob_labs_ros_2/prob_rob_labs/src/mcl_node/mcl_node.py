import math
import random
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from tf2_ros import TransformBroadcaster
from tf2_ros import Buffer, TransformListener

from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import PoseArray, Pose, PoseWithCovarianceStamped, Quaternion

from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a

def yaw_to_quat(yaw):
    q = Quaternion()
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q

def quat_to_yaw(q):
    return math.atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z)

def tf_to_xytheta(t):
    x = t.transform.translation.x
    y = t.transform.translation.y
    yaw = quat_to_yaw(t.transform.rotation)
    return x, y, yaw

def xytheta_to_tf(x, y, yaw, parent, child, stamp):
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x = x
    t.transform.translation.y = y
    t.transform.translation.z = 0.0
    t.transform.rotation = yaw_to_quat(yaw)
    return t

# inverse of 2D transform

def inv_xytheta(x, y, yaw):
    
    cy = math.cos(yaw)
    sy = math.sin(yaw)
    ix = -(cy * x + sy * y)
    iy = -(-sy * x + cy * y)
    iyaw = normalize_angle(-yaw)
    return ix, iy, iyaw

# compose A ⊗ B

def comp_xytheta(ax, ay, ayaw, bx, by, byaw):
    ca = math.cos(ayaw)
    sa = math.sin(ayaw)
    x = ax + ca * bx - sa * by
    y = ay + sa * bx + ca * by
    yaw = normalize_angle(ayaw + byaw)
    return x, y, yaw


class Particle:
    def __init__(self, x, y, theta, w):
        self.x = x
        self.y = y
        self.theta = theta
        self.w = w

class MCLNode(Node):
    def __init__(self):
        super().__init__("mcl_node")

        self.declare_parameter("num_particles", 800)
        self.N = self.get_parameter("num_particles").value

        self.map = None
        self.dist_field = None
        self.last_odom = None
        self.particles = []
        
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            )
        
        self.create_subscription(OccupancyGrid, "/map", self.map_cb, map_qos)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 50)
        self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/mcl_pose", 10)
        self.cloud_pub = self.create_publisher(PoseArray, "/particle_cloud", 10)

        self.get_logger().info("MCL node started")

    # Map 

    def map_cb(self, msg):
        self.get_logger().info("map_cb() got /map ! initializing particles ...")
        if self.map is None:
            self.map = msg
            self.build_distance_field()
            self.init_particles()
            self.get_logger().info("Map received, particles initialized")

    def build_distance_field(self):
        w = self.map.info.width
        h = self.map.info.height
        res = self.map.info.resolution
        data = self.map.data

        INF = 1e9
        dist = [[INF] * w for _ in range(h)]
        q = deque()

        for y in range(h):
            for x in range(w):
                if data[y * w + x] > 50:
                    dist[y][x] = 0
                    q.append((x, y))

        dirs = [(1,0), (-1,0), (0,1), (0,-1)]
        while q:
            x, y = q.popleft()
            for dx, dy in dirs:
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h:
                    if dist[ny][nx] == INF:
                        dist[ny][nx] = dist[y][x] + 1
                        q.append((nx, ny))

        self.dist_field = [[d * res for d in row] for row in dist]

    def init_particles(self):
        w = self.map.info.width
        h = self.map.info.height
        res = self.map.info.resolution
        ox = self.map.info.origin.position.x
        oy = self.map.info.origin.position.y

        free = []
        for y in range(h):
            for x in range(w):
                if self.map.data[y * w + x] == 0:
                    free.append((x, y))

        self.particles = []
        for _ in range(self.N):
            cx, cy = random.choice(free)
            x = ox + (cx + 0.5) * res
            y = oy + (cy + 0.5) * res
            th = random.uniform(-math.pi, math.pi)
            self.particles.append(Particle(x, y, th, 1.0 / self.N))

    #  Motion Model

    def odom_cb(self, msg):
        if self.last_odom is None:
            self.last_odom = msg
            return

        x0 = self.last_odom.pose.pose.position.x
        y0 = self.last_odom.pose.pose.position.y
        t0 = quat_to_yaw(self.last_odom.pose.pose.orientation)

        x1 = msg.pose.pose.position.x
        y1 = msg.pose.pose.position.y
        t1 = quat_to_yaw(msg.pose.pose.orientation)

        dx = x1 - x0
        dy = y1 - y0
        d = math.hypot(dx, dy)

        r1 = normalize_angle(math.atan2(dy, dx) - t0)
        r2 = normalize_angle(t1 - t0 - r1)

        self.last_odom = msg

        for p in self.particles:
            p.x += d * math.cos(p.theta + r1)
            p.y += d * math.sin(p.theta + r1)
            p.theta = normalize_angle(p.theta + r1 + r2)

    # Measurement Model

    def scan_cb(self, scan):
        if not self.particles or self.dist_field is None:
            return

        sigma = 0.2
        total = 0.0

        for p in self.particles:
            w = 0.0
            angle = scan.angle_min
            for i, r in enumerate(scan.ranges):
                if i % 8 != 0:
                    angle += scan.angle_increment
                    continue
                if scan.range_min < r < scan.range_max:
                    hx = p.x + r * math.cos(p.theta + angle)
                    hy = p.y + r * math.sin(p.theta + angle)
                    mx = int((hx - self.map.info.origin.position.x) / self.map.info.resolution)
                    my = int((hy - self.map.info.origin.position.y) / self.map.info.resolution)
                    if 0 <= mx < self.map.info.width and 0 <= my < self.map.info.height:
                        d = self.dist_field[my][mx]
                        w += math.exp(-(d*d)/(2*sigma*sigma))
                angle += scan.angle_increment
            p.w = w + 1e-9
            total += p.w

        for p in self.particles:
            p.w /= total

        self.resample()
        self.publish(scan.header.stamp)

    # Resample 

    def resample(self):
        weights = [p.w for p in self.particles]
        new = []
        step = 1.0 / self.N
        r = random.random() * step
        c = weights[0]
        i = 0
        for m in range(self.N):
            U = r + m * step
            while U > c:
                i += 1
                c += weights[i]
            p = self.particles[i]
            np = Particle(p.x, p.y, p.theta, 1.0 / self.N)

            np.x += random.gauss(0.0, 0.02)   
            np.y += random.gauss(0.0, 0.02)
            np.theta = normalize_angle(np.theta + random.gauss(0.0, 0.05))  

            new.append(np)
        self.particles = new

    # Publish 

    def publish(self, stamp):
        pa = PoseArray()
        pa.header = Header(stamp=stamp, frame_id="map")

        for p in self.particles:
            pose = Pose()
            pose.position.x = p.x
            pose.position.y = p.y
            pose.orientation = yaw_to_quat(p.theta)
            pa.poses.append(pose)

        self.cloud_pub.publish(pa)

        x = sum(p.x for p in self.particles) / self.N
        y = sum(p.y for p in self.particles) / self.N
        th = math.atan2(
            sum(math.sin(p.theta) for p in self.particles),
            sum(math.cos(p.theta) for p in self.particles)
        )

        out = PoseWithCovarianceStamped()
        out.header = Header(stamp=stamp, frame_id="map")
        out.pose.pose.position.x = x
        out.pose.pose.position.y = y
        out.pose.pose.orientation = yaw_to_quat(th)
        self.pose_pub.publish(out)

        map_base_x, map_base_y, map_base_th = x, y, th

        try:
            odom_base = self.tf_buffer.lookup_transform("odom", "base_footprint", rclpy.time.Time())

            obx, oby, obth = tf_to_xytheta(odom_base)
            ibx, iby, ibth = inv_xytheta(obx, oby, obth)
            mox, moy, moth = comp_xytheta(map_base_x, map_base_y, map_base_th, ibx, iby, ibth)

            t = xytheta_to_tf(mox, moy, moth, "map", "odom", stamp)
            self.tf_broadcaster.sendTransform(t)

        except Exception as e:
            self.get_logger().warn(f"TF lookup odom->base_link failed: {e}")




def main(args=None):
    rclpy.init(args=args)
    node = MCLNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
