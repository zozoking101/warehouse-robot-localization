
import copy
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class CorruptImu(Node):
    def __init__(self):
        super().__init__('corrupt_imu')

        for name, value in [
            ('seed', 1),
            ('gyro_bias_z', 0.02),
            ('gyro_noise_std', 0.005)
        ]:
            self.declare_parameter(name, value)

        self.rng = np.random.default_rng(
            self.get_parameter('seed').value
        )

        self.pub = self.create_publisher(
            Imu, '/imu_noisy', 10
        )

        self.create_subscription(
            Imu, '/imu', self.cb, 10
        )

    def cb(self, msg):
        get_param = lambda name: self.get_parameter(name).value

        out = copy.deepcopy(msg)

        out.angular_velocity.z = (
            msg.angular_velocity.z
            + get_param('gyro_bias_z')
            + self.rng.normal(0, get_param('gyro_noise_std'))
        )

        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(CorruptImu())


if __name__ == '__main__':
    main()
