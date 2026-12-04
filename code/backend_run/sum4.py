import json,collections,statistics as s
for n in ['kitti','graco']:
    import os
    if not os.path.exists('out_phase4_'+n+'.json'): continue
    R=json.load(open(f'out_phase4_{n}.json')); g=collections.defaultdict(list)
    for r in R:
        if 'ate' in r: g[(r['rate'],r['start'])].append(r)
    print(n)
    for (k,st),v in sorted(g.items()):
        m=lambda key:s.median(x[key] for x in v)
        agree=sum(1 for x in v if x.get('dev_vs_chain',0)<=3.0) if st!='chain' else len(v)
        print(f" k={k:2} {st:7} n={len(v):2} ate_med {m('ate'):6.2f} inter_kept_med {m('inter_kept'):4}/{v[0]['n_inter']} local_dropped_med {m('local_dropped'):3} cost_end_med {m('cost_end'):10.1f} agree_w_chain {agree}/{len(v)} sec {m('sec'):.1f}")
