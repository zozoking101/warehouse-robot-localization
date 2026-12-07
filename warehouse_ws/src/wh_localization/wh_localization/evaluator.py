
import csv
import os

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

from .ekf2d import yaw_of


class Evaluator(Node):
    def __init__(self):
        super().__init__('evaluator')

        self.declare_parameter('robot_frame', 'waffle')
        self.declare_parameter('out', 'results/run.csv')

        out = self.get_parameter('out').value

        os.makedirs(
            os.path.dirname(os.path.abspath(out)),
            exist_ok=True
        )

        self.f = open(out, 'w', newline='')
        self.w = csv.writer(self.f)

        self.w.writerow([
            't',
            'gt_x', 'gt_y', 'gt_yaw',
            'ekf_x', 'ekf_y', 'ekf_yaw',
            'dr_x', 'dr_y', 'dr_yaw'
        ])

        self.gt = self.ekf = self.dr = None

        self.create_subscription(
            TFMessage,
            '/model/waffle/pose',
            self.on_gt,
            10
        )

        self.create_subscription(
            Odometry,
            '/ekf/odom',
            lambda m: setattr(self, 'ekf', self.pose(m)),
            10
        )

        self.create_subscription(
            Odometry,
            '/dr/odom',
            lambda m: setattr(self, 'dr', self.pose(m)),
            10
        )

        self.create_timer(0.1, self.log)

    @staticmethod
    def pose(m):
        p = m.pose.pose

        return (
            p.position.x,
            p.position.y,
            yaw_of(p.orientation)
        )

    def on_gt(self, msg):
        for tr in msg.transforms:
            if tr.child_frame_id == self.get_parameter('robot_frame').value:
                t = tr.transform

                self.gt = (
                    t.translation.x,
                    t.translation.y,
                    yaw_of(t.rotation)
                )

    def log(self):
        if self.gt is not None and self.ekf is not None and self.dr is not None:
            self.w.writerow([
                self.get_clock().now().nanoseconds * 1e-9,
                *self.gt,
                *self.ekf,
                *self.dr
            ])

            self.f.flush()

    def destroy_node(self):
        self.f.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = Evaluator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
