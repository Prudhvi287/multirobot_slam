import sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

root, out = sys.argv[1], sys.argv[2]
# if root is an experiment folder, use its newest snapshot
subs = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d)))
folder = os.path.join(root, subs[-1]) if subs else root
path = os.path.join(folder, "optimized_global_pose_graph.g2o")
print("reading", path)

M = (1 << 48) - 1
verts, edges = {}, []
for line in open(path):
    t = line.split()
    if not t:
        continue
    if t[0].startswith("VERTEX"):
        verts[int(t[1])] = [float(x) for x in t[2:5]]
    elif t[0].startswith("EDGE"):
        edges.append((int(t[1]), int(t[2])))

groups = {}
for vid, p in verts.items():
    groups.setdefault(vid >> 48, []).append((vid & M, p))

fig, ax = plt.subplots(figsize=(9, 9))
colors = plt.cm.tab10.colors
for k, (g, pts) in enumerate(sorted(groups.items())):
    pts.sort(key=lambda x: x[0])
    xy = np.array([p for _, p in pts])
    ax.plot(xy[:, 0], xy[:, 1], "-", color=colors[k], lw=1.5,
            label=f"robot group {g}: {len(pts)} keyframes")
    ax.plot(xy[0, 0], xy[0, 1], "o", color=colors[k], ms=9)

n_intra = n_inter = 0
for a, b in edges:
    if a not in verts or b not in verts:
        continue
    ga, gb = a >> 48, b >> 48
    if ga != gb:
        n_inter += 1
        col = "red"
    elif abs((a & M) - (b & M)) > 1:
        n_intra += 1
        col = "orange"
    else:
        continue
    ax.plot([verts[a][0], verts[b][0]], [verts[a][1], verts[b][1]], "-", color=col, lw=1)

ax.set_aspect("equal")
ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
ax.set_title(f"Pose graph: {len(edges)} edges, {n_intra} intra-robot and {n_inter} inter-robot loop closures")
ax.legend(); ax.grid(True, alpha=0.3)
fig.savefig(out, dpi=150)
print("saved", out, "| intra:", n_intra, "inter:", n_inter)
