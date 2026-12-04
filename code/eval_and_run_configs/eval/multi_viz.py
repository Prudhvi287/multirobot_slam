#!/usr/bin/env python3
"""Live multi-robot viewer helper for the Swarm-SLAM GRACO replays.

  multi_viz.py rviz      write the RViz config for 3 robots
  multi_viz.py viz       run the viewer node (reads /rN/odom and /rN/pointcloud)
  multi_viz.py selftest  publish 3 fake robots, to test RViz without running SLAM

Each robot is drawn in its own frame (viz_r0, viz_r1, viz_r2) hung under viz_world,
so the robots never fight over the shared odom/velodyne TF frames.
"""
import argparse
import collections
import math

import numpy as np

ROBOTS = ['r0', 'r1', 'r2']
COLORS = {'r0': (255, 70, 70), 'r1': (60, 220, 90), 'r2': (80, 150, 255)}
RVIZ_OUT = '/media/prudhvi/Skyeris/multirobot_slam/results/rviz/three_robots.rviz'
TOL_NS = 60_000_000
LIFT = 80.0  # draw paths/markers this far above the clouds so the clouds can never hide them  # max time difference when pairing a scan with its odometry


def quat_to_rot(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([[1 - yy - zz, xy - wz, xz + wy],
                     [xy + wz, 1 - xx - zz, yz - wx],
                     [xz - wy, yz + wx, 1 - xx - yy]])


def cloud_to_xyz(msg, max_pts, max_range):
    """PointCloud2 -> (N,3) float64 array, thinned. None if x/y/z are not float32."""
    f = {fld.name: fld for fld in msg.fields}
    if not all(k in f and f[k].datatype == 7 for k in 'xyz'):
        return None
    n = msg.width * msg.height
    if n == 0:
        return None
    dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                   'offsets': [f['x'].offset, f['y'].offset, f['z'].offset],
                   'itemsize': msg.point_step})
    a = np.frombuffer(bytes(msg.data), dtype=dt, count=n)
    p = np.stack([a['x'], a['y'], a['z']], axis=1).astype(np.float64)
    p = p[np.isfinite(p).all(axis=1)]
    r = np.linalg.norm(p, axis=1)
    p = p[(r > 1.0) & (r < max_range)]
    if len(p) > max_pts:
        p = p[np.linspace(0, len(p) - 1, max_pts).astype(int)]
    return p


def make_cloud(stamp, frame, pts):
    from sensor_msgs.msg import PointCloud2, PointField
    m = PointCloud2()
    m.header.stamp = stamp
    m.header.frame_id = frame
    m.height = 1
    m.width = len(pts)
    m.fields = [PointField(name=nm, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                for i, nm in enumerate('xyz')]
    m.is_bigendian = False
    m.point_step = 12
    m.row_step = 12 * len(pts)
    m.is_dense = True
    m.data = np.asarray(pts, dtype=np.float32).tobytes()
    return m


def skey(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def nearest(d, key):
    best = None
    for k in d:
        diff = abs(k - key)
        if diff <= TOL_NS and (best is None or diff < abs(best - key)):
            best = k
    return best


def trim(d, keep=20):
    while len(d) > keep:
        d.popitem(last=False)


# --------------------------------------------------------------------------- RViz config
def topic(name):
    return {'Depth': 5, 'Durability Policy': 'Volatile', 'History Policy': 'Keep Last',
            'Reliability Policy': 'Reliable', 'Value': name}


def write_rviz(decay):
    import os
    import yaml
    zero = {'X': 0, 'Y': 0, 'Z': 0}
    displays = [{'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid', 'Enabled': True,
                 'Value': True, 'Alpha': 0.4, 'Cell Size': 50, 'Plane Cell Count': 20,
                 'Normal Cell Count': 0, 'Color': '120; 120; 130', 'Plane': 'XY',
                 'Line Style': {'Line Width': 0.03, 'Value': 'Lines'}, 'Offset': dict(zero),
                 'Reference Frame': '<Fixed Frame>'}]
    for r in ROBOTS:
        col = '; '.join(str(c) for c in COLORS[r])
        dim = '; '.join(str(int(c * 0.5)) for c in COLORS[r])
        displays += [
            {'Class': 'rviz_default_plugins/Path', 'Name': r + ' trajectory', 'Enabled': True,
             'Value': True, 'Alpha': 1, 'Buffer Length': 1, 'Color': col,
             'Line Style': 'Billboards', 'Line Width': 3.0, 'Pose Style': 'None',
             'Offset': dict(zero), 'Topic': topic('/viz/%s/path' % r)},
            {'Class': 'rviz_default_plugins/PointCloud2', 'Name': r + ' lidar', 'Enabled': True,
             'Value': True, 'Alpha': 1, 'Color': dim, 'Color Transformer': 'FlatColor',
             'Position Transformer': 'XYZ', 'Style': 'Points', 'Size (Pixels)': 2,
             'Size (m)': 0.05, 'Decay Time': decay, 'Selectable': True,
             'Use Fixed Frame': True, 'Use rainbow': False,
             'Topic': topic('/viz/%s/cloud' % r)},
            {'Class': 'rviz_default_plugins/Marker', 'Name': r + ' position', 'Enabled': True,
             'Value': True, 'Namespaces': {}, 'Topic': topic('/viz/%s/pos' % r)},
        ]
    cfg = {
        'Panels': [
            {'Class': 'rviz_common/Displays', 'Name': 'Displays',
             'Property Tree Widget': {'Splitter Ratio': 0.5}},
            {'Class': 'rviz_common/Views', 'Name': 'Views', 'Splitter Ratio': 0.5}],
        'Visualization Manager': {
            'Class': '', 'Enabled': True, 'Name': 'root', 'Value': True,
            'Displays': displays,
            'Global Options': {'Background Color': '30; 30; 34', 'Fixed Frame': 'viz_world',
                               'Frame Rate': 30},
            'Tools': [{'Class': 'rviz_default_plugins/MoveCamera'},
                      {'Class': 'rviz_default_plugins/Select'},
                      {'Class': 'rviz_default_plugins/FocusCamera'},
                      {'Class': 'rviz_default_plugins/Measure'}],
            'Transformation': {'Current': {'Class': 'rviz_default_plugins/TF'}},
            'Views': {'Current': {'Class': 'rviz_default_plugins/TopDownOrtho',
                                  'Name': 'Current View', 'Near Clip Distance': 0.01,
                                  'Scale': 2, 'Target Frame': '<Fixed Frame>',
                                  'Value': 'TopDownOrtho (rviz_default_plugins)',
                                  'X': 0, 'Y': 0}},
        },
        'Window Geometry': {'Height': 1000, 'Width': 1600},
    }
    os.makedirs(os.path.dirname(RVIZ_OUT), exist_ok=True)
    with open(RVIZ_OUT, 'w') as fh:
        yaml.safe_dump(cfg, fh, default_flow_style=False, sort_keys=False)
    print('wrote', RVIZ_OUT)


# --------------------------------------------------------------------------- viewer node
def run_viz(args):
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import Odometry, Path
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from tf2_ros import StaticTransformBroadcaster
    from visualization_msgs.msg import Marker

    class Viz(Node):
        def __init__(self):
            super().__init__('multi_viz')
            self.st = {}
            tfs = []
            now = self.get_clock().now().to_msg()
            for i, r in enumerate(ROBOTS):
                t = TransformStamped()
                t.header.stamp = now
                t.header.frame_id = 'viz_world'
                t.child_frame_id = 'viz_' + r
                t.transform.translation.x = i * args.spread
                t.transform.rotation.w = 1.0
                tfs.append(t)
                path = Path()
                path.header.frame_id = 'viz_' + r
                self.st[r] = {
                    'clouds': collections.OrderedDict(), 'odoms': collections.OrderedDict(),
                    'path': path, 'last': None, 'n_odom': 0, 'n_cloud': 0, 'bad': 0,
                    'pub_path': self.create_publisher(Path, '/viz/%s/path' % r, 10),
                    'pub_cloud': self.create_publisher(PointCloud2, '/viz/%s/cloud' % r, 5),
                    'pub_pos': self.create_publisher(Marker, '/viz/%s/pos' % r, 5)}
                self.create_subscription(PointCloud2, '/%s/pointcloud' % r,
                                         lambda m, r=r: self.on_cloud(r, m),
                                         qos_profile_sensor_data)
                self.create_subscription(Odometry, '/%s/odom' % r,
                                         lambda m, r=r: self.on_odom(r, m), 10)
            self.tfb = StaticTransformBroadcaster(self)
            self.tfb.sendTransform(tfs)
            self.create_timer(5.0, self.report)
            self.get_logger().info('multi_viz up: frames viz_world -> viz_r0/r1/r2, waiting for data')

        def emit(self, r, cloud, pose):
            s = self.st[r]
            s['n_cloud'] += 1
            if s['n_cloud'] % args.every:
                return
            p = cloud_to_xyz(cloud, args.max_pts, args.max_range)
            if p is None:
                s['bad'] += 1
                return
            w = p @ quat_to_rot(*pose[3:]).T + np.array(pose[:3])
            s['pub_cloud'].publish(make_cloud(self.get_clock().now().to_msg(), 'viz_' + r, w))

        def track(self, r, pose):
            s = self.st[r]
            now = self.get_clock().now().to_msg()
            x, y, z = pose[:3]
            if s['last'] is None or math.hypot(x - s['last'][0], y - s['last'][1]) >= 0.3:
                ps = PoseStamped()
                ps.header.frame_id = 'viz_' + r
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, LIFT
                (ps.pose.orientation.x, ps.pose.orientation.y,
                 ps.pose.orientation.z, ps.pose.orientation.w) = pose[3:]
                s['path'].poses.append(ps)
                s['last'] = (x, y)
                s['path'].header.stamp = now
                s['pub_path'].publish(s['path'])
            m = Marker()
            m.header.frame_id = 'viz_' + r
            m.header.stamp = now
            m.ns = r
            m.id = 0
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, LIFT + 1
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 12.0
            c = COLORS[r]
            m.color.r, m.color.g, m.color.b, m.color.a = c[0] / 255, c[1] / 255, c[2] / 255, 0.9
            s['pub_pos'].publish(m)
            t = Marker()
            t.header.frame_id = 'viz_' + r
            t.header.stamp = now
            t.ns = r + '_label'
            t.id = 1
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = x, y + 14.0, LIFT + 2
            t.pose.orientation.w = 1.0
            t.scale.z = 16.0
            t.color.r, t.color.g, t.color.b, t.color.a = 1.0, 1.0, 1.0, 1.0
            t.text = r
            s['pub_pos'].publish(t)
            s['xy'] = (x, y)

        def on_cloud(self, r, msg):
            s = self.st[r]
            k = skey(msg.header.stamp)
            ok = nearest(s['odoms'], k)
            if ok is not None:
                self.emit(r, msg, s['odoms'].pop(ok))
            else:
                s['clouds'][k] = msg
                trim(s['clouds'])

        def on_odom(self, r, msg):
            s = self.st[r]
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            pose = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            s['n_odom'] += 1
            self.track(r, pose)
            k = skey(msg.header.stamp)
            ck = nearest(s['clouds'], k)
            if ck is not None:
                self.emit(r, s['clouds'].pop(ck), pose)
            else:
                s['odoms'][k] = pose
                trim(s['odoms'])

        def report(self):
            self.get_logger().info(' | '.join(
                '%s: odom %d, scans %d, pos %s, path pts %d%s' % (r, s['n_odom'], s['n_cloud'],
                                             ('(%.0f,%.0f)' % s['xy']) if s.get('xy') else '-',
                                             len(s['path'].poses),
                                             (', unreadable %d' % s['bad']) if s['bad'] else '')
                for r, s in self.st.items()))

    rclpy.init()
    node = Viz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


# --------------------------------------------------------------------------- fake robots
def run_selftest(args):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import PointCloud2

    ang = np.linspace(0, 2 * np.pi, 360, endpoint=False)
    ground = np.c_[8 * np.cos(ang), 8 * np.sin(ang), -1.8 * np.ones_like(ang)]
    wall = np.c_[15 * np.cos(ang), 15 * np.sin(ang), (np.arange(360) % 5) * 0.8]
    pts = np.vstack([ground, wall]).astype(np.float32)

    class Fake(Node):
        def __init__(self):
            super().__init__('multi_viz_selftest')
            self.t = 0.0
            self.po = {r: self.create_publisher(Odometry, '/%s/odom' % r, 10) for r in ROBOTS}
            self.pc = {r: self.create_publisher(PointCloud2, '/%s/pointcloud' % r, 5)
                       for r in ROBOTS}
            self.create_timer(0.1, self.tick)
            self.get_logger().info('publishing 3 fake robots driving circles (Ctrl+C to stop)')

        def tick(self):
            self.t += 0.1
            stamp = self.get_clock().now().to_msg()
            for i, r in enumerate(ROBOTS):
                radius = 25.0 + 12.0 * i
                a = (0.12 - 0.02 * i) * self.t
                o = Odometry()
                o.header.stamp = stamp
                o.header.frame_id = 'odom'
                o.child_frame_id = 'velodyne'
                o.pose.pose.position.x = radius * math.sin(a)
                o.pose.pose.position.y = radius * (1 - math.cos(a))
                o.pose.pose.orientation.z = math.sin(a / 2)
                o.pose.pose.orientation.w = math.cos(a / 2)
                self.pc[r].publish(make_cloud(stamp, 'velodyne', pts))
                self.po[r].publish(o)

    rclpy.init()
    node = Fake()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['rviz', 'viz', 'selftest'])
    ap.add_argument('--every', type=int, default=2, help='draw every Nth scan')
    ap.add_argument('--max-pts', type=int, default=4000, help='points kept per drawn scan')
    ap.add_argument('--max-range', type=float, default=60.0)
    ap.add_argument('--spread', type=float, default=0.0,
                    help='shift robot i by i*spread metres east, only to pull the views apart')
    ap.add_argument('--decay', type=float, default=8.0,
                    help='seconds a drawn scan stays visible (rviz mode)')
    args = ap.parse_args()
    {'rviz': lambda: write_rviz(args.decay), 'viz': lambda: run_viz(args),
     'selftest': lambda: run_selftest(args)}[args.mode]()


if __name__ == '__main__':
    main()
