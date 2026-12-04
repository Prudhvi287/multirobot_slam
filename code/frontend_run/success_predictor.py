"""Does anything cheap predict whether a stock registration succeeds? Reads pairs_stock.csv from verify_payload_study.py (run with --pos-m 10 --n 150).
Reports success rate by gps-distance bin and by similarity tercile, and what a byte cap would buy if candidates were sent best-first."""
import csv, sys, numpy as np
rows = list(csv.DictReader(open(sys.argv[1] if len(sys.argv) > 1 else 'payload_pos/pairs_stock.csv')))
rows = [r for r in rows if r['is_true'] == '1' and r['s_lidar'] != '']
ok = np.array([int(r['ok']) for r in rows]); d = np.array([float(r['gps_dist_m']) for r in rows])
s = np.array([float(r['s_lidar']) for r in rows]); b = np.array([float(r['bytes']) for r in rows])
print('n=%d  overall success %.2f' % (len(ok), ok.mean()))
print('\nby true distance')
for lo, hi in [(0, 2), (2, 4), (4, 6), (6, 8), (8, 10.01)]:
    m = (d >= lo) & (d < hi)
    if m.sum(): print('  %4.1f-%4.1f m  n=%3d  success %.2f' % (lo, hi, m.sum(), ok[m].mean()))
print('\nby descriptor similarity (low to high)')
qs = np.quantile(s, [0, 1/3, 2/3, 1])
for i in range(3):
    m = (s >= qs[i]) & (s <= qs[i + 1])
    print('  tercile %d  s %.3f-%.3f  n=%3d  success %.2f' % (i + 1, qs[i], qs[i + 1], m.sum(), ok[m].mean()))
from math import erf, sqrt
if d.std() > 0 and ok.std() > 0:
    print('\ncorrelation of success with similarity %.2f, with distance %.2f' % (np.corrcoef(ok, s)[0, 1], np.corrcoef(ok, d)[0, 1]))
print('\nbyte cap (clouds sent best-first by similarity vs random), successes per MB')
o = np.argsort(-s)
for frac in (0.25, 0.5, 0.75, 1.0):
    k = int(len(o) * frac); idx = o[:k]
    print('  send top %3d%%: %d clouds, %.2f MB, successes %d (%.0f%% of all), %.1f per MB' % (frac * 100, k, b[idx].sum() / 1e6, ok[idx].sum(), 100 * ok[idx].sum() / max(ok.sum(), 1), ok[idx].sum() / (b[idx].sum() / 1e6)))
