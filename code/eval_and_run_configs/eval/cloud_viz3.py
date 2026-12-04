#!/usr/bin/env python3
"""Show the lidar point clouds, maps and trajectories of 3 robots together in RViz.

DISPLAY ONLY. The three robots run in separate odometry frames that all share the
same TF names (odom/velodyne), so RViz cannot draw them from TF. This node ignores
TF: it transforms each cloud itself using that robot's /rN/odom pose, then places
each robot in one common frame called 'viz' using GPS (start position + heading,
calibrated after CAL_DIST metres of driving). The SLAM never uses any of this.
"""
import math
import collections
import numpy as np

ROBOTS = ['r0', 'r1', 'r2']
STRIDE = 3          # keep every 3rd lidar point (lower = heavier)
VOX = 1.0           # voxel size of the accumulated map in metres
MAP_PERIOD = 2.0    # seconds between map/path publications
CAL_DIST = 15.0     # metres of travel before the heading is calibrated
MIN_RANGE = 1.5
MAX_RANGE = 50.0
PATH_STEP = 0.5     # metres between trajectory points


def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def calibrate(odom_first, odom_now, gps_first, gps_now):
    """Yaw offset and translation that map odometry x,y onto GPS east,north."""
    dx, dy = odom_now[0] - odom_first[0], odom_now[1] - odom_first[1]
    gx, gy = gps_now[0] - gps_first[0], gps_now[1] - gps_first[1]
    yaw0 = math.atan2(gy, gx) - math.atan2(dy, dx)
    c, s = math.cos(yaw0), math.sin(yaw0)
    tx = gps_now[0] - (c * odom_now[0] - s * odom_now[1])
    ty = gps_now[1] - (s * odom_now[0] + c * odom_now[1])
    return c, s, tx, ty, yaw0


def to_viz(pts, cal):
    c, s, tx, ty = cal[:4]
    out = np.empty_like(pts)
    out[:, 0] = c * pts[:, 0] - s * pts[:, 1] + tx
    out[:, 1] = s * pts[:, 0] + c * pts[:, 1] + ty
    out[:, 2] = pts[:, 2]
    return out


def voxel_keys(xyz, vox):
    k = np.floor(xyz / vox).astype(np.int64)
    return ((k[:, 0] + 100000) * 200001 + (k[:, 1] + 100000)) * 200001 + (k[:, 2] + 100000)


def add_new_voxels(seen, xyz, vox):
    """Return only the points that fall into voxels not seen before."""
    key = voxel_keys(xyz, vox)
    uniq, idx = np.unique(key, return_index=True)
    mask = np.fromiter((u not in seen for u in uniq.tolist()), dtype=bool, count=len(uniq))
    sel = idx[mask]
    seen.update(key[sel].tolist())
    return xyz[sel]


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry, Path
    from sensor_msgs.msg import PointCloud2, PointField, NavSatFix
    from sensor_msgs_py import point_cloud2 as pc2
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from tf2_ros import StaticTransformBroadcaster

    def make_cloud(arr, stamp):
        msg = PointCloud2()
        msg.header.frame_id = 'viz'
        msg.header.stamp = stamp
        msg.height = 1
        msg.width = int(len(arr))
        msg.fields = [PointField(name=n, offset=o, datatype=PointField.FLOAT32, count=1)
                      for n, o in (('x', 0), ('y', 4), ('z', 8))]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * int(len(arr))
        msg.is_dense = True
        msg.data = np.ascontiguousarray(arr, dtype=np.float32).tobytes()
        return msg

    class RS:
        def __init__(self):
            self.pending = collections.deque(maxlen=8)
            self.gps = None
            self.gps_first = None
            self.odom_first = None
            self.cal = None
            self.seen = set()
            self.chunks = []
            self.map = np.zeros((0, 3), np.float32)
            self.path = Path()
            self.path_last = None

    class Viz(Node):
        def __init__(self):
            super().__init__('cloud_viz3')
            self.origin = None
            self.st = {r: RS() for r in ROBOTS}
            self.pub_scan, self.pub_map, self.pub_path = {}, {}, {}
            for r in ROBOTS:
                self.pub_scan[r] = self.create_publisher(PointCloud2, f'/viz/{r}/scan', 1)
                self.pub_map[r] = self.create_publisher(PointCloud2, f'/viz/{r}/map', 1)
                self.pub_path[r] = self.create_publisher(Path, f'/viz/{r}/path', 1)
                self.create_subscription(PointCloud2, f'/{r}/pointcloud',
                                         lambda m, r=r: self.on_cloud(r, m), qos_profile_sensor_data)
                self.create_subscription(Odometry, f'/{r}/odom',
                                         lambda m, r=r: self.on_odom(r, m), 50)
                self.create_subscription(NavSatFix, f'/{r}/gps/fix',
                                         lambda m, r=r: self.on_gps(r, m), qos_profile_sensor_data)
            self.create_timer(MAP_PERIOD, self.publish_slow)
            tf = TransformStamped()
            tf.header.frame_id = 'viz'
            tf.child_frame_id = 'viz_anchor'
            tf.transform.rotation.w = 1.0
            self.tfb = StaticTransformBroadcaster(self)
            self.tfb.sendTransform(tf)
            self.get_logger().info('cloud_viz3 running. In RViz set Fixed Frame to: viz')

        def on_gps(self, r, m):
            if math.isnan(m.latitude) or math.isnan(m.longitude) or m.latitude == 0.0:
                return
            if self.origin is None:
                self.origin = (m.latitude, m.longitude)
            lat0, lon0 = self.origin
            self.st[r].gps = ((m.longitude - lon0) * math.cos(math.radians(lat0)) * 111320.0,
                              (m.latitude - lat0) * 110540.0)

        def on_cloud(self, r, m):
            a = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
            if hasattr(a, 'dtype') and a.dtype.names:
                pts = np.column_stack((a['x'], a['y'], a['z']))
            else:
                pts = np.array(list(a), dtype=np.float64).reshape(-1, 3)
            pts = pts[::STRIDE].astype(np.float64)
            d = np.hypot(pts[:, 0], pts[:, 1])
            pts = pts[(d > MIN_RANGE) & (d < MAX_RANGE)]
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.st[r].pending.append((t, pts))

        def on_odom(self, r, m):
            st = self.st[r]
            p = m.pose.pose.position
            q = m.pose.pose.orientation
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if st.odom_first is None:
                if st.gps is None:
                    return
                st.odom_first = (p.x, p.y)
                st.gps_first = st.gps
            if st.cal is None:
                moved = math.hypot(p.x - st.odom_first[0], p.y - st.odom_first[1])
                if moved >= CAL_DIST and st.gps is not None:
                    st.cal = calibrate(st.odom_first, (p.x, p.y), st.gps_first, st.gps)
                    self.get_logger().info(
                        f'{r}: placed in common frame (heading offset {math.degrees(st.cal[4]):.1f} deg)')
                return
            match = None
            for item in st.pending:
                if abs(item[0] - t) < 0.06:
                    match = item
            pos = np.array([p.x, p.y, p.z])
            now = self.get_clock().now().to_msg()
            if match is not None and len(match[1]):
                po = match[1] @ quat_to_R(q.x, q.y, q.z, q.w).T + pos
                pv = to_viz(po, st.cal)
                self.pub_scan[r].publish(make_cloud(pv, now))
                new = add_new_voxels(st.seen, pv, VOX)
                if len(new):
                    st.chunks.append(new.astype(np.float32))
            xy = to_viz(pos[None, :], st.cal)[0]
            if st.path_last is None or math.hypot(xy[0] - st.path_last[0],
                                                   xy[1] - st.path_last[1]) >= PATH_STEP:
                ps = PoseStamped()
                ps.header.frame_id = 'viz'
                ps.pose.position.x = float(xy[0])
                ps.pose.position.y = float(xy[1])
                ps.pose.position.z = float(xy[2])
                ps.pose.orientation.w = 1.0
                st.path.poses.append(ps)
                st.path_last = (xy[0], xy[1])

        def publish_slow(self):
            now = self.get_clock().now().to_msg()
            for r in ROBOTS:
                st = self.st[r]
                if st.chunks:
                    st.map = np.concatenate([st.map] + st.chunks)
                    st.chunks = []
                if len(st.map):
                    self.pub_map[r].publish(make_cloud(st.map, now))
                if st.path.poses:
                    st.path.header.frame_id = 'viz'
                    st.path.header.stamp = now
                    self.pub_path[r].publish(st.path)

    rclpy.init()
    rclpy.spin(Viz())


if __name__ == '__main__':
    main()
