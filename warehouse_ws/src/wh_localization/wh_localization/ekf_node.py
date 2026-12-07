import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from ament_index_python.packages import get_package_share_directory
from .ekf2d import EKF2D, associate, wrap

LIDAR_X = -0.064   # LiDAR position in the robot base frame (m); use the value you measured in Step 2.3

def extract_clusters(scan, rmax=3.5, gap=0.25, min_pts=3,
                     min_w=0.25, max_w=0.9, pillar_r=0.25):
    # Detect pillar-like clusters in the LiDAR frame.
    # Convert the estimated pillar centres into the robot base frame.

    pts = []

    for i, r in enumerate(scan.ranges):
        if np.isfinite(r) and 0.15 < r < rmax:
            a = scan.angle_min + i * scan.angle_increment

            # Keep points relative to the LiDAR origin.
            pts.append((
                i,
                r * np.cos(a),
                r * np.sin(a)
            ))

    clusters, cur = [], []

    for p in pts:
        if cur and (
            p[0] - cur[-1][0] > 2 or
            np.hypot(
                p[1] - cur[-1][1],
                p[2] - cur[-1][2]
            ) > gap
        ):
            clusters.append(cur)
            cur = []

        cur.append(p)

    if cur:
        clusters.append(cur)

    out = []

    for c in clusters:
        if len(c) < min_pts:
            continue

        xs = np.array([q[1] for q in c])
        ys = np.array([q[2] for q in c])

        width = np.hypot(xs[-1] - xs[0], ys[-1] - ys[0])

        if not (min_w <= width <= max_w):
            continue

        # Estimate the visible surface centroid in the LiDAR frame.
        cx = xs.mean()
        cy = ys.mean()

        d = np.hypot(cx, cy)

        if d < 1e-6:
            continue

        # Estimate the pillar centre by moving outward by its radius.
        cx = cx * (d + pillar_r) / d
        cy = cy * (d + pillar_r) / d

        # Transform the estimated centre into the robot base frame.
        bx = cx + LIDAR_X
        by = cy

        # Return range and bearing relative to base_link.
        out.append((
            np.hypot(bx, by),
            np.arctan2(by, bx)
        ))

    return out

class EkfNode(Node):
    def __init__(self):
        super().__init__('ekf_node')
        for n, v in [('x0', -9.0), ('y0', 0.0), ('yaw0', 0.0), ('use_landmarks', True), ('use_gyro', True),
                     ('q_v', 0.05), ('q_w', 0.02), ('q_b', 0.002), ('r_range', 0.08), ('r_bearing', 0.03)]:
            self.declare_parameter(n, v)
        g = lambda n: self.get_parameter(n).value
        path = get_package_share_directory('wh_localization') + '/config/landmarks.yaml'
        self.lm = np.array(yaml.safe_load(open(path))['landmarks'], float)
        self.ekf = EKF2D([g('x0'), g('y0'), g('yaw0'), 0.0], np.diag([1e-4, 1e-4, 1e-4, 1e-2]),
                         g('q_v'), g('q_w'), g('q_b'), g('r_range'), g('r_bearing'))
        self.dr = np.array([g('x0'), g('y0'), g('yaw0')])    # dead reckoning on noisy odometry only
        self.v, self.w_odom, self.t_last = 0.0, 0.0, None
        self.n_scans = 0
        self.n_clusters = 0
        self.n_unmatched = 0
        self.n_associated = 0
        self.n_acc = 0
        self.n_rej = 0
        self.pub_ekf = self.create_publisher(Odometry, '/ekf/odom', 10)
        self.pub_dr = self.create_publisher(Odometry, '/dr/odom', 10)
        self.create_subscription(Odometry, '/odom_noisy', self.on_odom, 10)
        self.create_subscription(Imu, '/imu_noisy', self.on_imu, 50)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 5)

    def on_odom(self, m):
        self.v, self.w_odom = m.twist.twist.linear.x, m.twist.twist.angular.z

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t_last is None:
            self.t_last = t; return
        dt, self.t_last = t - self.t_last, t
        if dt <= 0 or dt > 0.1:
            return
        w = m.angular_velocity.z if self.get_parameter('use_gyro').value else self.w_odom
        self.ekf.predict(self.v, w, dt)
        x, y, th = self.dr
        self.dr = np.array([x + self.v*np.cos(th)*dt, y + self.v*np.sin(th)*dt, wrap(th + self.w_odom*dt)])
        self.publish(m.header.stamp)

    def on_scan(self, m):
        if not self.get_parameter('use_landmarks').value:
            return

        self.n_scans += 1

        clusters = extract_clusters(m)
        self.n_clusters += len(clusters)

        for z in clusters:
            i = associate(self.ekf, z, self.lm)

            if i is None:
                self.n_unmatched += 1
                continue

            self.n_associated += 1

            ok, d2 = self.ekf.update_landmark(z, self.lm[i])

            if ok:
                self.n_acc += 1
            else:
                self.n_rej += 1

    def publish(self, stamp):
        for pub, p in ((self.pub_ekf, self.ekf.x[:3]), (self.pub_dr, self.dr)):
            o = Odometry()
            o.header.stamp = stamp
            o.header.frame_id = 'map'
            o.pose.pose.position.x = float(p[0])
            o.pose.pose.position.y = float(p[1])
            o.pose.pose.orientation.z = float(np.sin(p[2] / 2))
            o.pose.pose.orientation.w = float(np.cos(p[2] / 2))
            pub.publish(o)


def main():
    rclpy.init()
    n = EkfNode()

    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.get_logger().info(
            f'Landmark diagnostics: '
            f'scans={n.n_scans}, '
            f'clusters_detected={n.n_clusters}, '
            f'unmatched={n.n_unmatched}, '
            f'associations={n.n_associated}, '
            f'accepted={n.n_acc}, '
            f'rejected={n.n_rej}'
        )

        n.get_logger().info(
            f'Estimated gyro bias: {n.ekf.x[3]:.6f} rad/s'
        )

        n.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
