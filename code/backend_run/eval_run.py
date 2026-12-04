"""Score one live Swarm-SLAM run (the folder <timestamp>_experiment_robot_0 written by the experiment).
Usage: python3 eval_run.py <run_folder> [more run folders ...]
Prints: number of optimizations logged, total/last optimization time from log.csv, inter-robot closures in the last
snapshot, and joint ATE vs GPS of the last optimized global graph (same metric as the offline study)."""
import sys, os, glob, csv
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from harness import Dataset, P

def log_vals(snap):
    d = {}
    try:
        for row in csv.reader(open(snap + '/log.csv')):
            if len(row) == 2 and row[0] in ('total_pgo_time', 'latest_pgo_time', 'inter_robot_loop_closures', 'nb_edges', 'nb_vertices'):
                d[row[0]] = row[1]
    except Exception as e:
        d['log_error'] = str(e)
    return d

for run in sys.argv[1:]:
    snaps = sorted(d for d in glob.glob(run.rstrip('/') + '/*') if os.path.isdir(d) and os.path.exists(d + '/optimized_global_pose_graph.g2o'))
    if not snaps:
        print(run, ': no snapshots'); continue
    last = snaps[-1]; lv = log_vals(last)
    ds = Dataset('live', last)
    ate, n = ds.joint_ate({v: P(ds.opt[v]) for v in ds.opt})
    print(f"{os.path.basename(run.rstrip('/'))}\n  optimizations logged : {len(snaps)}\n  total_pgo_time (ms)  : {lv.get('total_pgo_time')}   last: {lv.get('latest_pgo_time')}"
          f"\n  inter-robot closures : {lv.get('inter_robot_loop_closures')}   edges {lv.get('nb_edges')}  vertices {lv.get('nb_vertices')}"
          f"\n  joint ATE vs GPS (m) : {ate:.2f}  ({n} poses with GPS)")
