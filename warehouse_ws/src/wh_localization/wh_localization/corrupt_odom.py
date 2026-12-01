
import copy
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class CorruptOdom(Node):
    def __init__(self):
        super().__init__('corrupt_odom')

        for name, value in [
            ('seed', 0),
            ('speed_scale_error', 0.02),
            ('speed_noise_std', 0.03),
            ('yaw_rate_scale_error', 0.05),
            ('yaw_rate_noise_std', 0.05)
        ]:
            self.declare_parameter(name, value)

        self.rng = np.random.default_rng(
            self.get_parameter('seed').value
        )

        self.pub = self.create_publisher(
            Odometry, '/odom_noisy', 10
        )

        self.create_subscription(
            Odometry, '/odom', self.cb, 10
        )

    def cb(self, msg):
        get_param = lambda name: self.get_parameter(name).value

        out = copy.deepcopy(msg)

        out.twist.twist.linear.x = (
            msg.twist.twist.linear.x
            * (1 + get_param('speed_scale_error'))
            + self.rng.normal(0, get_param('speed_noise_std'))
        )

        out.twist.twist.angular.z = (
            msg.twist.twist.angular.z
            * (1 + get_param('yaw_rate_scale_error'))
            + self.rng.normal(0, get_param('yaw_rate_noise_std'))
        )

        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(CorruptOdom())


if __name__ == '__main__':
    main()
