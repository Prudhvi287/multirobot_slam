import sqlite3, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import NavSatFix

B = "/media/prudhvi/Skyeris/multirobot_slam/datasets/Graco_Ground/"
bags = {"Graco-0 (ground-01)": B + "Graco-0/ground-01_0.db3",
        "Graco-1 (ground-04)": B + "Graco-1/ground-04_0.db3"}

def load(path):
    con = sqlite3.connect(f"file:{path}?immutable=1", uri=True)
    tid = con.execute("select id from topics where name='/gnss/gps'").fetchone()[0]
    pts = []
    for (data,) in con.execute("select data from messages where topic_id=?", (tid,)):
        m = deserialize_message(data, NavSatFix)
        if not (math.isnan(m.latitude) or math.isnan(m.longitude)) and m.latitude != 0:
            pts.append((m.latitude, m.longitude))
    return np.array(pts)

tracks = {}
for k, v in bags.items():
    print("reading", k, "...", flush=True)
    tracks[k] = load(v)
    print("  fixes:", len(tracks[k]), flush=True)

lat0, lon0 = list(tracks.values())[0][0]
def to_xy(a):
    return np.c_[(a[:, 1] - lon0) * math.cos(math.radians(lat0)) * 111320.0,
                 (a[:, 0] - lat0) * 110540.0]
xy = {k: to_xy(v) for k, v in tracks.items()}

fig, ax = plt.subplots(figsize=(9, 9))
for k, a in xy.items():
    ax.plot(a[:, 0], a[:, 1], lw=2, label=f"{k}: {len(a)} fixes")
    ax.plot(a[0, 0], a[0, 1], "o")
ax.set_aspect("equal"); ax.grid(True, alpha=0.3); ax.legend()
ax.set_xlabel("east (m)"); ax.set_ylabel("north (m)")
ax.set_title("GPS routes of both sequences on one map")
out = "/media/prudhvi/Skyeris/multirobot_slam/results/eval/gps_overlap.png"
fig.savefig(out, dpi=150)
print("saved", out)

a, b = list(xy.values())
d = np.sqrt(((b[:, None, :] - a[None, :, :]) ** 2).sum(-1)).min(1)
for t in (5, 10, 20, 50):
    print(f"fraction of Graco-1 route within {t} m of Graco-0 route: {(d < t).mean():.2f}")
