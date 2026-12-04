import math, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

class P(Node):
    def __init__(self):
        super().__init__('traj_path')
        self.path, self.last = Path(), None
        self.pub = self.create_publisher(Path, '/r0/path', 10)
        self.create_subscription(Odometry, '/r0/odom', self.cb, 10)
    def cb(self, m):
        p = m.pose.pose.position
        if self.last and math.dist((p.x, p.y), self.last) < 0.3:
            return                      # add a point every 0.3 m only
        self.last = (p.x, p.y)
        ps = PoseStamped(); ps.header = m.header; ps.pose = m.pose.pose
        self.path.header = m.header
        self.path.poses.append(ps)
        self.pub.publish(self.path)

rclpy.init(); rclpy.spin(P())
