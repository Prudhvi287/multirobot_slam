import threading
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import matplotlib.pyplot as plt

class Viz(Node):
    def __init__(self, robots):
        super().__init__('live_viz')
        self.pts = {r: [] for r in robots}
        for r in robots:
            self.create_subscription(Odometry, f'/{r}/odom',
                                     lambda m, r=r: self.cb(r, m), 10)
    def cb(self, r, m):
        p = m.pose.pose.position
        self.pts[r].append((p.x, p.y))

rclpy.init()
node = Viz(['r0', 'r1'])
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
plt.ion()
fig, ax = plt.subplots(figsize=(8, 8))
lines = {r: ax.plot([], [], lw=2, label=r)[0] for r in node.pts}
ax.set_aspect('equal'); ax.grid(True, alpha=0.3); ax.legend()
ax.set_title('Live odometry per robot (each in its own frame)')
while plt.fignum_exists(fig.number):
    for r, l in lines.items():
        pts = list(node.pts[r])
        if pts:
            l.set_data([p[0] for p in pts], [p[1] for p in pts])
    ax.relim(); ax.autoscale_view()
    plt.pause(0.5)
rclpy.shutdown()
