
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from tf2_msgs.msg import TFMessage
from .ekf2d import wrap, yaw_of

ROUTE = [
    (-6, 0),
    (-6, -4.5),
    (6, -4.5),
    (6, 4.5),
    (-6, 4.5),
    (-6, 0)
]


class Driver(Node):
    def __init__(self):
        super().__init__('waypoint_driver')

        for n, v in [
            ('robot_frame', 'waffle'),
            ('laps', 3),
            ('stamped', True)
        ]:
            self.declare_parameter(n, v)

        self.stamped = self.get_parameter('stamped').value

        self.pub = self.create_publisher(
            TwistStamped if self.stamped else Twist,
            '/cmd_vel',
            10
        )

        self.create_subscription(
            TFMessage,
            '/model/waffle/pose',
            self.on_gt,
            10
        )

        self.i, self.lap, self.done = 0, 0, False

    def send(self, v, w):
        if self.stamped:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.twist.linear.x = float(v)
            m.twist.angular.z = float(w)
        else:
            m = Twist()
            m.linear.x = float(v)
            m.angular.z = float(w)

        self.pub.publish(m)

    def on_gt(self, msg):
        for tr in msg.transforms:
            if tr.child_frame_id != self.get_parameter('robot_frame').value:
                continue

            x = tr.transform.translation.x
            y = tr.transform.translation.y
            yaw = yaw_of(tr.transform.rotation)

            if self.lap >= self.get_parameter('laps').value:
                self.send(0.0, 0.0)

                if not self.done:
                    self.done = True
                    self.get_logger().info(
                        'route finished - stop the run with Ctrl+C'
                    )
                return

            gx, gy = ROUTE[self.i]

            if np.hypot(gx - x, gy - y) < 0.3:
                self.i += 1

                if self.i == len(ROUTE):
                    self.i, self.lap = 0, self.lap + 1

                return

            err = wrap(np.arctan2(gy - y, gx - x) - yaw)

            self.send(
                0.0 if abs(err) > 0.5 else 0.4,
                float(np.clip(1.5 * err, -1.0, 1.0))
            )


def main():
    rclpy.init()
    rclpy.spin(Driver())


if __name__ == '__main__':
    main()
