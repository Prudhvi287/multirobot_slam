"""GPS helpers (same conventions as the back-end work: gps_robot_<r>.csv rows are indexed by the
per-robot keyframe number; lat = lon = 0 means no fix)."""
import csv
import numpy as np

LOW = (1 << 48) - 1


def read_gps(path):
    rows = list(csv.DictReader(open(path)))
    ids = np.array([int(r['vertice_id']) for r in rows])
    ll = np.array([[float(r['latitude']), float(r['longitude']), float(r['altitude'])] for r in rows])
    return ids, ll


def to_enu(ll, ref):
    R = 6378137.0
    lat0, lon0 = np.radians(ref[0]), np.radians(ref[1])
    x = R * (np.radians(ll[:, 1]) - lon0) * np.cos(lat0)
    y = R * (np.radians(ll[:, 0]) - lat0)
    return np.c_[x, y, ll[:, 2] - ref[2]]


def load_enu(snap_dir, robots):
    """Per robot: dict keyframe index -> ENU position (m), common origin, no-fix rows dropped."""
    raw = {}
    for r in robots:
        ids, ll = read_gps('%s/gps_robot_%d.csv' % (snap_dir, r))
        ok = ~((ll[:, 0] == 0) & (ll[:, 1] == 0))
        raw[r] = (ids[ok], ll[ok])
    ref = raw[robots[0]][1][0]
    return {r: dict(zip(raw[r][0].tolist(), to_enu(raw[r][1], ref))) for r in robots}
