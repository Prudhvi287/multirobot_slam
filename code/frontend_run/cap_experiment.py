import csv, sys, numpy as np
rows = [r for r in csv.DictReader(open(sys.argv[1])) if r['s_lidar'] != '']
t = np.array([int(r['is_true']) for r in rows]); ok = np.array([int(r['ok']) for r in rows])
s = np.array([float(r['s_lidar']) for r in rows]); b = np.array([float(r['bytes']) for r in rows])
o = np.argsort(-s); t, ok, s, b = t[o], ok[o], s[o], b[o]
good = ok * t; bad = ok * (1 - t)
print('pairs %d (true %d, false %d); stock: true closures %d, false accepted %d, %.2f MB for all' % (len(t), t.sum(), (1 - t).sum(), good.sum(), bad.sum(), b.sum() / 1e6))
print('\n%-22s %8s %8s %12s %13s %10s' % ('rule', 'clouds', 'MB', 'true closed', 'false accept', 'closed/MB'))
def row(name, k):
    print('%-22s %8d %8.2f %6d (%3.0f%%) %7d       %9.1f' % (name, k, b[:k].sum() / 1e6, good[:k].sum(), 100 * good[:k].sum() / max(good.sum(), 1), bad[:k].sum(), good[:k].sum() / max(b[:k].sum() / 1e6, 1e-9)))
for thr in (0.70, 0.75, 0.78, 0.80, 0.82, 0.84):
    row('similarity >= %.2f' % thr, int((s >= thr).sum()))
cs = np.cumsum(b) / 1e6
for mb in (2, 4, 6, 8, 10):
    row('budget %d MB' % mb, int((cs <= mb).sum()))
row('send all (stock)', len(t))
