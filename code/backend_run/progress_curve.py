"""Compare live runs at EQUAL PROGRESS. Usage: python3 progress_curve.py <results_dir> [targets, default 20,30,42,60]"""
import sys, os, glob, csv
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from harness import Dataset, P
root = sys.argv[1]; T = [int(x) for x in (sys.argv[2] if len(sys.argv) > 2 else '20,30,42,60').split(',')]
def closures(snap):
    try:
        for row in csv.reader(open(snap + '/log.csv')):
            if len(row) == 2 and row[0] == 'inter_robot_loop_closures': return int(float(row[1]))
    except Exception: pass
    return None
def ate(snap):
    try:
        ds = Dataset('x', snap); return ds.joint_ate({v: P(ds.opt[v]) for v in ds.opt})[0]
    except Exception as e: return None
print('run folder'.ljust(44), 'snaps', ' '.join(f'ATE@{t}'.rjust(8) for t in T), ' final(closures, ATE)')
for run in sorted(glob.glob(root.rstrip('/') + '/*_experiment_robot_0')):
    snaps = sorted([d for d in glob.glob(run + '/*') if os.path.isdir(d) and os.path.exists(d + '/optimized_global_pose_graph.g2o')], key=os.path.getmtime)
    if len(snaps) < 20 or not os.path.exists(snaps[-1] + '/gps_robot_2.csv'): continue
    cl = [closures(s) for s in snaps]; cells = []
    for t in T:
        best = min((i for i, c in enumerate(cl) if c is not None), key=lambda i: abs(cl[i] - t), default=None)
        if best is None or abs(cl[best] - t) > 3: cells.append('-'.rjust(8)); continue
        a = ate(snaps[best]); cells.append(('%.1f' % a if a is not None else 'err').rjust(8))
    fa = ate(snaps[-1])
    print(os.path.basename(run).ljust(44), str(len(snaps)).rjust(5), ' '.join(cells), f' ({cl[-1]}, {fa:.1f})' if fa is not None else ' (-)', flush=True)
