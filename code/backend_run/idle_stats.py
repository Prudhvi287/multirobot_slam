import sys, os, glob, csv, datetime
def ts(name):
    return datetime.datetime.strptime(name, '%d-%m-%Y_%H-%M-%S')
def vals(snap):
    d = {}
    try:
        for r in csv.reader(open(snap + '/log.csv')):
            if len(r) == 2: d[r[0]] = r[1]
    except Exception: pass
    return d
for run in sys.argv[1:]:
    snaps = sorted(d for d in glob.glob(run.rstrip('/') + '/*') if os.path.isdir(d))
    rows = []
    for s in snaps:
        v = vals(s); rows.append((ts(os.path.basename(s)), (v.get('nb_vertices'), v.get('nb_edges')), float(v.get('total_pgo_time', 0) or 0)))
    if not rows: print(run, 'no snapshots'); continue
    n = len(rows); same = sum(1 for i in range(1, n) if rows[i][1] == rows[i-1][1])
    last_change = max((rows[i][0] for i in range(1, n) if rows[i][1] != rows[i-1][1]), default=rows[0][0])
    idle = [r for r in rows if r[0] > last_change]
    idle_min = max((rows[-1][0] - last_change).total_seconds() / 60.0, 1e-9)
    print(f"{os.path.basename(run.rstrip('/'))}\n  snapshots {n}; same graph as previous: {same} ({100*same/max(n-1,1):.0f}%)\n"
          f"  run span {(rows[-1][0]-rows[0][0]).total_seconds()/60:.1f} min; graph last changed at {last_change.time()}; "
          f"idle after that: {idle_min:.1f} min with {len(idle)} optimizations ({len(idle)/idle_min:.1f} per min)\n"
          f"  total_pgo_time {rows[-1][2]/1000:.0f} s")
