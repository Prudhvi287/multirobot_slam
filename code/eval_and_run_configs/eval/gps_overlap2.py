import sqlite3, math, sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import NavSatFix

paths = sys.argv[1:]   # two or more .db3 files; the first is the reference

def load(path):
    con = sqlite3.connect(f"file:{path}?immutable=1", uri=True)
    tid = con.execute("select id from topics where name='/gnss/gps'").fetchone()[0]
    pts = []
    for (data,) in con.execute("select data from messages where topic_id=?", (tid,)):
        m = deserialize_message(data, NavSatFix)
        if not (math.isnan(m.latitude) or math.isnan(m.longitude)) and m.latitude != 0:
            pts.append((m.latitude, m.longitude))
    return np.array(pts)

tracks = {os.path.basename(p): load(p) for p in paths}
lat0, lon0 = list(tracks.values())[0][0]
def to_xy(a):
    return np.c_[(a[:, 1] - lon0) * math.cos(math.radians(lat0)) * 111320.0,
                 (a[:, 0] - lat0) * 110540.0]
xy = {k: to_xy(v) for k, v in tracks.items()}

fig, ax = plt.subplots(figsize=(9, 9))
for k, a in xy.items():
    ax.plot(a[:, 0], a[:, 1], lw=2, label=f"{k}: {len(a)} fixes")
ax.set_aspect("equal"); ax.grid(True, alpha=0.3); ax.legend()
out = "/media/prudhvi/Skyeris/multirobot_slam/results/eval/gps_overlap2.png"
fig.savefig(out, dpi=150); print("saved", out)

ref_name, ref = list(xy.items())[0]
for k, b in list(xy.items())[1:]:
    d = np.sqrt(((b[:, None, :] - ref[None, :, :]) ** 2).sum(-1)).min(1)
    print(k, "vs", ref_name, {t: round(float((d < t).mean()), 2) for t in (5, 10, 20, 50)})
