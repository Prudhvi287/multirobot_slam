import sys, json; sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from admm import *
name, snap, rho, n = sys.argv[1], sys.argv[2], float(sys.argv[3]), int(sys.argv[4])
import glob; snap = glob.glob(snap)[0]
V,E,per,own,gps,Vi = load(snap); init = frame_init(Vi,E,per,own); first = per[0][0]
nint = sum(own[a]!=own[b] for a,b,_,_ in E); nsep = len({b for a,b,_,_ in E if own[a]!=own[b]})
t=time.time(); cen = central(E,init,first); tc=time.time()-t
cc = cost(E,cen); print(name,'robots',{r:len(per[r]) for r in per},'inter',nint,'central',round(cc,2),flush=True)
out = dict(name=name, kf={r:len(per[r]) for r in per}, n_inter=nint, n_sep=nsep, cost_init=cost(E,init), cost_central=cc)
for tag,damp in [('penalty',0.0),('admm_damp0.1',0.1)]:
    x,h = admm(E,per,own,init,first,rho,n,local_iters=5,ref=cen,damp=damp)
    out[tag] = dict(rho=rho, hist=[{k:h[i][k] for k in ('it','cost','resid','dpose','bytes')} for i in range(0,n,max(1,n//40))]+[h[-1]],
                    final_cost=h[-1]['cost'], final_dpose=h[-1]['dpose'], bytes=h[-1]['bytes'])
    # iterations to reach 5% of central cost
    out[tag]['it_5pct'] = next((q['it'] for q in h if q['cost'] <= 1.05*cc), None)
    print(tag, 'final', round(h[-1]['cost'],2), 'dpose', round(h[-1]['dpose'],3), 'it5%', out[tag]['it_5pct'], flush=True)
json.dump(out, open(f'out_{name}.json','w'))
