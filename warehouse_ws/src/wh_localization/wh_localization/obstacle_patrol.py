import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class Patrol(Node):
    """Forward 14 s at 0.5 m/s (7 m), turn in place 180 deg (about 3.9 s), repeat."""
    def __init__(self):
        super().__init__('obstacle_patrol')
        self.pubs = [self.create_publisher(Twist, f'/{n}/cmd_vel', 10) for n in ('obs1', 'obs2')]
        self.t0 = self.get_clock().now()
        self.create_timer(0.1, self.tick)
    def tick(self):
        t = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        phase = t % (14.0 + 3.93)
        m = Twist()
        if phase < 14.0: m.linear.x = 0.5
        else: m.angular.z = 0.8
        for p in self.pubs: p.publish(m)

def main():
    rclpy.init(); rclpy.spin(Patrol())
