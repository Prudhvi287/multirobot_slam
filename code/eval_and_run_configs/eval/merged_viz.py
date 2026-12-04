#!/usr/bin/env python3
"""Show the MERGED result of a Swarm-SLAM run in RViz (all robots in one common frame).

  merged_viz.py rviz                       write the RViz config
  merged_viz.py pub RUN_DIR [--animate]    publish the optimized pose graph of RUN_DIR

RUN_DIR is an '..._experiment_robot_0' folder; the newest snapshot inside it that has an
optimized_global_pose_graph.g2o is used. Robots are drawn in the SAME frame ('map'): where
their paths cross or overlap is exactly where SLAM merged them. Yellow lines = inter-robot loop
closures. --animate replays the trajectories growing over time instead of showing them at once.
"""
import argparse
import glob
import math
import os

COLORS = {0: (255, 70, 70), 1: (60, 220, 90), 2: (80, 150, 255), 3: (255, 200, 40)}
RVIZ_OUT = '/media/prudhvi/Skyeris/multirobot_slam/results/rviz/merged.rviz'
LOW48 = (1 << 48) - 1


def newest_g2o(run_dir):
    c = glob.glob(os.path.join(run_dir, '*', 'optimized_global_pose_graph.g2o'))
    if not c:
        c = glob.glob(os.path.join(run_dir, 'optimized_global_pose_graph.g2o'))
    if not c:
        raise SystemExit('no optimized_global_pose_graph.g2o under ' + run_dir)
    return max(c, key=os.path.getmtime)


def parse_g2o(path):
    """-> (robots, edges). robots: {robot_no: [(vertex_id, x, y, z, qx, qy, qz, qw), ...] sorted},
    edges: [(id1, id2)]. Robot numbers are 0,1,2.. in order of the robot field (vertex_id >> 48)."""
    verts = {}
    edges = []
    with open(path) as fh:
        for line in fh:
            t = line.split()
            if not t:
                continue
            if t[0].startswith('VERTEX_SE3') and len(t) >= 9:
                vid = int(t[1])
                verts[vid] = (vid,) + tuple(float(v) for v in t[2:9])
            elif t[0].startswith('EDGE_SE3') and len(t) >= 3:
                edges.append((int(t[1]), int(t[2])))
    ids = sorted({v >> 48 for v in verts})
    rno = {rid: i for i, rid in enumerate(ids)}
    robots = {i: [] for i in rno.values()}
    for vid, v in verts.items():
        robots[rno[vid >> 48]].append(v)
    for r in robots:
        robots[r].sort(key=lambda v: v[0] & LOW48)
    return robots, edges, rno


def write_rviz():
    import yaml
    zero = {'X': 0, 'Y': 0, 'Z': 0}
    topic = lambda n: {'Depth': 5, 'Durability Policy': 'Transient Local',
                       'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable', 'Value': n}
    displays = [{'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid', 'Enabled': True,
                 'Value': True, 'Alpha': 0.4, 'Cell Size': 100, 'Plane Cell Count': 40,
                 'Normal Cell Count': 0, 'Color': '120; 120; 130', 'Plane': 'XY',
                 'Line Style': {'Line Width': 0.03, 'Value': 'Lines'}, 'Offset': dict(zero),
                 'Reference Frame': '<Fixed Frame>'}]
    for r in range(4):
        col = '; '.join(str(c) for c in COLORS[r])
        displays.append({'Class': 'rviz_default_plugins/Path', 'Name': 'r%d trajectory' % r,
                         'Enabled': True, 'Value': True, 'Alpha': 1, 'Buffer Length': 1,
                         'Color': col, 'Line Style': 'Billboards', 'Line Width': 2.5,
                         'Pose Style': 'None', 'Offset': dict(zero),
                         'Topic': topic('/merged/r%d/path' % r)})
    displays.append({'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'markers',
                     'Enabled': True, 'Value': True, 'Namespaces': {},
                     'Topic': topic('/merged/markers')})
    cfg = {
        'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays',
                    'Property Tree Widget': {'Splitter Ratio': 0.5}},
                   {'Class': 'rviz_common/Views', 'Name': 'Views', 'Splitter Ratio': 0.5}],
        'Visualization Manager': {
            'Class': '', 'Enabled': True, 'Name': 'root', 'Value': True, 'Displays': displays,
            'Global Options': {'Background Color': '30; 30; 34', 'Fixed Frame': 'map',
                               'Frame Rate': 30},
            'Tools': [{'Class': 'rviz_default_plugins/MoveCamera'},
                      {'Class': 'rviz_default_plugins/Select'},
                      {'Class': 'rviz_default_plugins/FocusCamera'},
                      {'Class': 'rviz_default_plugins/Measure'}],
            'Transformation': {'Current': {'Class': 'rviz_default_plugins/TF'}},
            'Views': {'Current': {'Class': 'rviz_default_plugins/TopDownOrtho',
                                  'Name': 'Current View', 'Near Clip Distance': 0.01,
                                  'Scale': 3, 'Target Frame': '<Fixed Frame>',
                                  'Value': 'TopDownOrtho (rviz_default_plugins)',
                                  'X': 0, 'Y': 0}}},
        'Window Geometry': {'Height': 1000, 'Width': 1600}}
    os.makedirs(os.path.dirname(RVIZ_OUT), exist_ok=True)
    with open(RVIZ_OUT, 'w') as fh:
        yaml.safe_dump(cfg, fh, default_flow_style=False, sort_keys=False)
    print('wrote', RVIZ_OUT)


def run_pub(args):
    import rclpy
    from geometry_msgs.msg import Point, PoseStamped
    from nav_msgs.msg import Path
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray

    g2o = newest_g2o(args.run_dir)
    robots, edges, rno = parse_g2o(g2o)
    pos = {v[0]: (v[1], v[2], v[3]) for vs in robots.values() for v in vs}
    owner = {v[0]: r for r, vs in robots.items() for v in vs}
    rank = {v[0]: i for r, vs in robots.items() for i, v in enumerate(vs)}
    inter = [(a, b) for a, b in edges if a in owner and b in owner and owner[a] != owner[b]]
    pairs = {}
    for a, b in inter:
        k = tuple(sorted((owner[a], owner[b])))
        pairs[k] = pairs.get(k, 0) + 1
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)

    class Pub(Node):
        def __init__(self):
            super().__init__('merged_viz')
            self.pp = {r: self.create_publisher(Path, '/merged/r%d/path' % r, qos) for r in robots}
            self.pm = self.create_publisher(MarkerArray, '/merged/markers', qos)
            self.k = {r: 0 for r in robots}
            self.get_logger().info('file: %s' % g2o)
            self.get_logger().info('robots: %s | poses: %s | inter-robot closures: %d %s' % (
                sorted(robots), {r: len(v) for r, v in robots.items()}, len(inter), pairs))
            if args.animate:
                self.create_timer(0.1, self.step)
            else:
                for r in robots:
                    self.k[r] = len(robots[r])
                self.draw()

        def path_of(self, r):
            p = Path()
            p.header.frame_id = 'map'
            p.header.stamp = self.get_clock().now().to_msg()
            for v in robots[r][:self.k[r]]:
                ps = PoseStamped()
                ps.header.frame_id = 'map'
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = v[1], v[2], v[3]
                (ps.pose.orientation.x, ps.pose.orientation.y,
                 ps.pose.orientation.z, ps.pose.orientation.w) = v[4:8]
                p.poses.append(ps)
            return p

        def draw(self):
            now = self.get_clock().now().to_msg()
            arr = MarkerArray()
            lines = Marker()
            lines.header.frame_id = 'map'
            lines.header.stamp = now
            lines.ns = 'inter_robot_closures'
            lines.id = 0
            lines.type = Marker.LINE_LIST
            lines.action = Marker.ADD
            lines.scale.x = 1.0
            lines.color.r, lines.color.g, lines.color.b, lines.color.a = 1.0, 1.0, 0.2, 0.9
            lines.pose.orientation.w = 1.0
            for a, b in inter:
                if rank[a] < self.k[owner[a]] and rank[b] < self.k[owner[b]]:
                    for vid in (a, b):
                        pt = Point()
                        pt.x, pt.y, pt.z = pos[vid]
                        lines.points.append(pt)
            arr.markers.append(lines)
            for r in robots:
                n = self.k[r]
                if n == 0:
                    continue
                head = robots[r][n - 1]
                c = COLORS.get(r, (255, 255, 255))
                m = Marker()
                m.header.frame_id = 'map'
                m.header.stamp = now
                m.ns = 'robot'
                m.id = r
                m.type = Marker.SPHERE
                m.action = Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = head[1], head[2], head[3]
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 14.0
                m.color.r, m.color.g, m.color.b, m.color.a = c[0] / 255, c[1] / 255, c[2] / 255, 1.0
                arr.markers.append(m)
                t = Marker()
                t.header.frame_id = 'map'
                t.header.stamp = now
                t.ns = 'label'
                t.id = r
                t.type = Marker.TEXT_VIEW_FACING
                t.action = Marker.ADD
                t.pose.position.x, t.pose.position.y, t.pose.position.z = head[1], head[2] + 18.0, head[3]
                t.pose.orientation.w = 1.0
                t.scale.z = 18.0
                t.color.r = t.color.g = t.color.b = t.color.a = 1.0
                t.text = 'r%d' % r
                arr.markers.append(t)
            self.pm.publish(arr)
            for r in robots:
                self.pp[r].publish(self.path_of(r))

        def step(self):
            done = True
            for r in robots:
                self.k[r] = min(len(robots[r]), self.k[r] + args.speed)
                done = done and self.k[r] >= len(robots[r])
            self.draw()
            if done and not getattr(self, '_told', False):
                self._told = True
                self.get_logger().info('replay finished; final merged map stays on screen')

    rclpy.init()
    node = Pub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['rviz', 'pub'])
    ap.add_argument('run_dir', nargs='?')
    ap.add_argument('--animate', action='store_true', help='replay the paths growing')
    ap.add_argument('--speed', type=int, default=6, help='poses added per robot every 0.1 s')
    args = ap.parse_args()
    if args.mode == 'rviz':
        write_rviz()
    else:
        if not args.run_dir:
            ap.error('pub needs RUN_DIR')
        run_pub(args)


if __name__ == '__main__':
    main()
