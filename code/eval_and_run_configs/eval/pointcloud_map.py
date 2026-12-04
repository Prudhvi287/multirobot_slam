#!/usr/bin/env python3
"""Merged lidar point-cloud map of a Swarm-SLAM run, for slides.

Takes the optimized pose graph (.g2o), finds each keyframe's lidar scan in the original dataset
bags (matched by timestamp via the recorded /rN/cslam/keyframe_odom bag), places every scan at its
optimized pose and writes:
  <out>_merged.png       top-down map, one colour per robot, black = trajectories, thin black
                         lines = inter-robot loop closures
  <out>_before_after.png same scans placed with the initial poses (left) and optimized poses (right)
  <out>_merged.ply       the merged colored point cloud (open in CloudCompare / MeshLab)
Needs the ROS environment (env.sh sourced) for message deserialization.
"""
import argparse
import glob
import os
import sqlite3
import sys

import numpy as np

COL = {0: (214, 39, 40), 1: (44, 160, 44), 2: (31, 119, 180), 3: (255, 127, 14)}
LOW48 = (1 << 48) - 1
SCAN_TOPIC = '/velodyne/points'


def quat_to_rot(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([[1 - yy - zz, xy - wz, xz + wy],
                     [xy + wz, 1 - xx - zz, yz - wx],
                     [xz - wy, yz + wx, 1 - xx - yy]])


def parse_g2o(path):
    verts, edges = {}, []
    with open(path) as fh:
        for line in fh:
            t = line.split()
            if not t:
                continue
            if t[0].startswith('VERTEX_SE3') and len(t) >= 9:
                verts[int(t[1])] = tuple(float(v) for v in t[2:9])
            elif t[0].startswith('EDGE_SE3') and len(t) >= 3:
                edges.append((int(t[1]), int(t[2])))
    ids = sorted({v >> 48 for v in verts})
    rno = {rid: i for i, rid in enumerate(ids)}
    per = {i: [] for i in rno.values()}
    for vid in sorted(verts, key=lambda v: (v >> 48, v & LOW48)):
        per[rno[vid >> 48]].append(vid)
    return verts, edges, rno, per


def cloud_xyz(msg, max_range, zmin, zmax):
    f = {x.name: x for x in msg.fields}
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
    r = np.linalg.norm(p[:, :2], axis=1)
    p = p[(r > 3.0) & (r < max_range) & (p[:, 2] > zmin) & (p[:, 2] < zmax)]
    return p


def voxel(p, size):
    if len(p) == 0:
        return p
    k = np.floor(p / size).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_index=True)
    return p[np.sort(idx)]


# ------------------------------------------------------------------ bag access (sqlite + ROS msgs)
class DbBag:
    """All *.db3 files of one ros2 bag folder, queried directly with sqlite."""
    def __init__(self, folder):
        self.files = sorted(glob.glob(os.path.join(folder, '*.db3')))
        if not self.files:
            raise SystemExit('no .db3 files in ' + folder)
        self.conns = [sqlite3.connect('file:%s?mode=ro' % f, uri=True) for f in self.files]

    def topic(self, conn, name):
        r = conn.execute('select id, type from topics where name=?', (name,)).fetchone()
        return r

    def rows(self, name, t0=None, t1=None):
        for c in self.conns:
            tp = self.topic(c, name)
            if tp is None:
                continue
            q, a = 'select timestamp, data from messages where topic_id=?', [tp[0]]
            if t0 is not None:
                q += ' and timestamp between ? and ?'
                a += [t0, t1]
            q += ' order by timestamp'
            for ts, data in c.execute(q, a):
                yield ts, data, tp[1]


def get_cls(type_str):
    from rosidl_runtime_py.utilities import get_message
    return get_message(type_str)


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def read_keyframes(bag_dir):
    """-> {robot_no: [(kf_id, stamp_ns), ...]} from the recorded keyframe_odom bag."""
    from rclpy.serialization import deserialize_message
    bag = DbBag(bag_dir)
    out, cls = {}, {}
    names = set()
    for c in bag.conns:
        for (n,) in c.execute('select name from topics'):
            names.add(n)
    shown = False
    for n in sorted(names):
        if not n.endswith('/cslam/keyframe_odom'):
            continue
        r = int(n.split('/')[1][1:])
        lst = []
        for i, (ts, data, typ) in enumerate(bag.rows(n)):
            if typ not in cls:
                cls[typ] = get_cls(typ)
            m = deserialize_message(data, cls[typ])
            if not shown:
                print('KeyframeOdom fields:', m.get_fields_and_field_types())
                shown = True
            odom = getattr(m, 'odom', None)
            hdr = odom.header if odom is not None else m.header
            kid = int(m.id) if hasattr(m, 'id') else i
            lst.append((kid, stamp_ns(hdr)))
        out[r] = lst
        print('keyframes r%d: %d  stamps %.3f .. %.3f' % (r, len(lst), lst[0][1] / 1e9, lst[-1][1] / 1e9))
    return out


class ScanLoader:
    def __init__(self, folder, max_range, zmin, zmax, max_pts):
        from sensor_msgs.msg import PointCloud2
        from rclpy.serialization import deserialize_message
        self.bag, self.cls, self.des = DbBag(folder), PointCloud2, deserialize_message
        self.mr, self.zmin, self.zmax, self.max_pts = max_range, zmin, zmax, max_pts
        ts, data, _ = next(self.bag.rows(SCAN_TOPIC))
        m = self.des(data, self.cls)
        self.offset = ts - stamp_ns(m.header)  # record time minus header time
        print('  %s: first scan header %.3f, record offset %.3fs' % (
            os.path.basename(folder), stamp_ns(m.header) / 1e9, self.offset / 1e9))

    def scan(self, t_ns, tol_ns=150_000_000):
        rt = t_ns + self.offset
        best = None
        for ts, data, _ in self.bag.rows(SCAN_TOPIC, rt - 400_000_000, rt + 400_000_000):
            m = self.des(data, self.cls)
            d = abs(stamp_ns(m.header) - t_ns)
            if best is None or d < best[0]:
                best = (d, m)
        if best is None or best[0] > tol_ns:
            return None
        p = cloud_xyz(best[1], self.mr, self.zmin, self.zmax)
        if p is None:
            return None
        if len(p) > self.max_pts:
            p = p[np.linspace(0, len(p) - 1, self.max_pts).astype(int)]
        return p


# ------------------------------------------------------------------ geometry + plots
def place(scans, verts, vids):
    """scans: {vid: (N,3) sensor-frame points}; returns {vid: (N,3) world}."""
    out = {}
    for vid, p in scans.items():
        x, y, z, qx, qy, qz, qw = verts[vid]
        out[vid] = p @ quat_to_rot(qx, qy, qz, qw).T + np.array([x, y, z])
    return out


def merge(placed, per, voxel_size):
    pts, rob = [], []
    for r, vids in per.items():
        P = [placed[v] for v in vids if v in placed]
        if not P:
            continue
        P = voxel(np.vstack(P), voxel_size)
        pts.append(P)
        rob.append(np.full(len(P), r))
    return np.vstack(pts), np.concatenate(rob)


def draw(ax, pts, rob, verts, per, edges, title, show_links):
    order = np.random.RandomState(0).permutation(len(pts))
    c = np.array([COL.get(r, (120, 120, 120)) for r in rob]) / 255.0
    ax.scatter(pts[order, 0], pts[order, 1], s=0.8, c=c[order], marker='o', linewidths=0,
               rasterized=True)
    for r, vids in per.items():
        xy = np.array([verts[v][:2] for v in vids])
        ax.plot(xy[:, 0], xy[:, 1], color='black', lw=0.8, alpha=0.9)
        ax.plot(xy[0, 0], xy[0, 1], 'o', color='black', ms=5)
        ax.annotate('r%d start' % r, xy[0], xytext=(6, 6), textcoords='offset points', fontsize=9)
    if show_links:
        own = {v: r for r, vs in per.items() for v in vs}
        for a, b in edges:
            if a in own and b in own and own[a] != own[b]:
                ax.plot([verts[a][0], verts[b][0]], [verts[a][1], verts[b][1]], color='black',
                        lw=0.5, alpha=0.7)
    ax.set_aspect('equal')
    ax.set_title(title)
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.grid(alpha=0.25)


def write_ply(path, pts, rob):
    col = np.array([COL.get(int(r), (120, 120, 120)) for r in rob], dtype=np.uint8)
    rec = np.empty(len(pts), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                                    ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
    rec['x'], rec['y'], rec['z'] = pts[:, 0], pts[:, 1], pts[:, 2]
    rec['r'], rec['g'], rec['b'] = col[:, 0], col[:, 1], col[:, 2]
    with open(path, 'wb') as fh:
        fh.write(('ply\nformat binary_little_endian 1.0\nelement vertex %d\n'
                  'property float x\nproperty float y\nproperty float z\n'
                  'property uchar red\nproperty uchar green\nproperty uchar blue\n'
                  'end_header\n' % len(pts)).encode())
        fh.write(rec.tobytes())


def make_outputs(scans, g_opt, g_init, out, voxel_size):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    verts, edges, rno, per = g_opt
    placed = place(scans, verts, None)
    pts, rob = merge(placed, per, voxel_size)
    fig, ax = plt.subplots(figsize=(12, 10))
    draw(ax, pts, rob, verts, per, edges,
         'Merged lidar map after SLAM (r0 red, r1 green, r2 blue)', True)
    fig.tight_layout()
    fig.savefig(out + '_merged.png', dpi=200)
    plt.close(fig)
    write_ply(out + '_merged.ply', pts, rob)
    print('wrote %s_merged.png, %s_merged.ply (%d points)' % (out, out, len(pts)))
    if g_init is not None:
        iv, ie, irno, iper = g_init
        ok = {v: p for v, p in scans.items() if v in iv}
        pi, ri = merge(place(ok, iv, None), iper, voxel_size)
        fig, axs = plt.subplots(1, 2, figsize=(20, 9))
        draw(axs[0], pi, ri, iv, iper, ie, 'Before optimization (initial poses)', False)
        draw(axs[1], pts, rob, verts, per, edges, 'After optimization (merged)', True)
        fig.tight_layout()
        fig.savefig(out + '_before_after.png', dpi=170)
        plt.close(fig)
        print('wrote %s_before_after.png' % out)


def newest_snapshot(run_dir):
    c = glob.glob(os.path.join(run_dir, '*', 'optimized_global_pose_graph.g2o'))
    if not c:
        raise SystemExit('no optimized_global_pose_graph.g2o under ' + run_dir)
    return os.path.dirname(max(c, key=os.path.getmtime))


def main():
    base = '/media/prudhvi/Skyeris/multirobot_slam'
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir', help='the ..._experiment_robot_0 folder')
    ap.add_argument('--kf-bag', default=base + '/results/run_three')
    ap.add_argument('--datasets', default=base + '/datasets/Graco_Ground',
                    help='folder with Graco-0, Graco-1, Graco-2')
    ap.add_argument('--out', default=base + '/results/slides/pointcloud')
    ap.add_argument('--stride', type=int, default=4, help='use every Nth keyframe')
    ap.add_argument('--max-range', type=float, default=50.0)
    ap.add_argument('--zmin', type=float, default=-1.5)
    ap.add_argument('--zmax', type=float, default=12.0)
    ap.add_argument('--max-pts', type=int, default=8000)
    ap.add_argument('--voxel', type=float, default=0.4)
    a = ap.parse_args()

    snap = newest_snapshot(a.run_dir)
    print('snapshot:', snap)
    g_opt = parse_g2o(os.path.join(snap, 'optimized_global_pose_graph.g2o'))
    ip = os.path.join(snap, 'initial_global_pose_graph.g2o')
    g_init = parse_g2o(ip) if os.path.exists(ip) else None
    verts, edges, rno, per = g_opt
    print('robots/poses:', {r: len(v) for r, v in per.items()}, 'g2o robot ids', rno)

    kfs = read_keyframes(a.kf_bag)
    scans, missing = {}, 0
    for r in sorted(per):
        if r not in kfs:
            print('no keyframes recorded for r%d, skipping' % r)
            continue
        hi = next(iter(v >> 48 for v in per[r]))
        loader = ScanLoader(os.path.join(a.datasets, 'Graco-%d' % r), a.max_range, a.zmin, a.zmax,
                            a.max_pts)
        by_rank = per[r]
        got = 0
        for i, (kid, t) in enumerate(kfs[r]):
            if i % a.stride:
                continue
            vid = (hi << 48) | kid
            if vid not in verts:
                if i >= len(by_rank):
                    continue
                vid = by_rank[i]
            p = loader.scan(t)
            if p is None:
                missing += 1
                continue
            scans[vid] = p
            got += 1
        print('r%d: placed %d scans' % (r, got))
    if not scans:
        raise SystemExit('no scans matched; send me the lines printed above')
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    make_outputs(scans, g_opt, g_init, a.out, a.voxel)
    if missing:
        print('note: %d keyframes had no matching scan' % missing)


if __name__ == '__main__':
    main()
