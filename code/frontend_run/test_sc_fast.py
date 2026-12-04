"""Check sc_fast against the original cslam scancontext_utils (run: python3 test_sc_fast.py)."""
import sys
import numpy as np
sys.path.insert(0, '/home/claude/mistlab/cslam')
import importlib.util
spec = importlib.util.spec_from_file_location(
    'scu', '/home/claude/mistlab/cslam/cslam/lidar_pr/scancontext_utils.py')
scu = importlib.util.module_from_spec(spec); spec.loader.exec_module(scu)
import sc_fast

rng = np.random.default_rng(0)
# descriptor construction
pts = np.c_[rng.normal(0, 25, (4000, 2)), rng.normal(0, 1.0, 4000)]
pts[:5, :] = np.nan
pts[5, :2] = 0.0
a = scu.ptcloud2sc(pts, [20, 60], 80)
b = sc_fast.ptcloud2sc(pts)
print('descriptor max abs diff:', np.abs(a - b).max())
assert np.allclose(a, b)
# similarity
worst = 0
for _ in range(6):
    p1 = np.c_[rng.normal(0, 25, (3000, 2)), rng.normal(0, 1.0, 3000)]
    p2 = np.roll(p1, 0, axis=0)
    p2 = p2 + rng.normal(0, 0.3, p2.shape)
    s1, s2 = sc_fast.ptcloud2sc(p1), sc_fast.ptcloud2sc(p2)
    ref = 1 - scu.distance_sc(s1, s2)[0]
    got = sc_fast.sc_similarity(s1, s2)
    worst = max(worst, abs(ref - got))
print('similarity max abs diff:', worst)
assert worst < 1e-9
print('OK')
