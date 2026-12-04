"""Phase 1a: clean data. Compare starts A (chain), B (last), C1 (Stage 1, LM), C2 (Stage 1, GNC) on the real closures."""
import sys,glob,json,time; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from harness import *; from stage1 import *
from paths import K
from paths import G
out={}
for n,s in (('kitti',K),('graco',G)):
    ds=Dataset(n,s); cl=ds.inter; rows={}
    for name,fn in (('A_chain',lambda:start_chain(ds,cl)),('B_last',lambda:start_last(ds,cl)),
                    ('C1_stage1_LM',lambda:start_stage1(ds,cl)),('C1t_stage1_LM_timecov',lambda:start_stage1(ds,cl,time_cov=True)),
                    ('C2_stage1_GNC',lambda:start_stage1(ds,cl,robust=True))):
        t=time.time(); st=fn(); ts=time.time()-t
        row=dict(start_sec=ts,start_cost=ds.cost(st),start_ate=ds.joint_ate(st)[0])
        t=time.time(); lm,it=solve_lm(ds,st); row.update(lm_iters=it,lm_cost=ds.cost(lm),lm_ate=ds.joint_ate(lm)[0])
        t=time.time(); g,w,E=solve_gnc(ds,st); row.update(gnc_sec=time.time()-t,gnc_cost=ds.cost(g),gnc_ate=ds.joint_ate(g)[0])
        ii=[i for i,(a,b,m) in enumerate(E) if ds.own[a]!=ds.own[b]]; row['gnc_kept']=int(sum(w[i]>0.5 for i in ii))
        rows[name]=row; print(n,name,{k:round(v,3) if isinstance(v,float) else v for k,v in row.items()},flush=True)
    out[n]=rows
json.dump(out,open('out_phase1a.json','w'),indent=1)
