"""Phase 0 baselines: chain start, centralized LM, centralized GNC-TLS. Writes out_baselines.json."""
import sys,glob,json,time; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from harness import *
from paths import K
from paths import G
out={}
for n,s in (('kitti',K),('graco',G)):
    ds=Dataset(n,s); st=chain_init(ds); r={}
    r['n_inter']=len(ds.inter)
    r['chain']=dict(cost=ds.cost(st), ate=ds.joint_ate(st)[0])
    t=time.time(); lm,it=solve_lm(ds,st); r['lm']=dict(cost=ds.cost(lm),ate=ds.joint_ate(lm)[0],iters=it,sec=time.time()-t)
    t=time.time(); g,w,E=solve_gnc(ds,st); gw=[float(x) for x in w]
    inter_idx=[i for i,(a,b,m) in enumerate(E) if ds.own[a]!=ds.own[b]]
    r['gnc']=dict(cost=ds.cost(g),ate=ds.joint_ate(g)[0],sec=time.time()-t,inter_weights=[gw[i] for i in inter_idx])
    print(n,json.dumps({k:(v if k!='gnc' else {a:b for a,b in v.items() if a!='inter_weights'}) for k,v in r.items()}),flush=True)
    print('   gnc inter weights',[round(gw[i],2) for i in inter_idx])
    out[n]=r
json.dump(out,open('out_baselines.json','w'))
