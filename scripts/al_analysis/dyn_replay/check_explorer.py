#!/usr/bin/env python3
"""Offline check of nav2_stack/dynamics_explorer.py on real data (no ROS graph): costmap from
maps/map.pgm, feasibility at the 12/02 GP trials' end poses (all three rollouts and each one),
the NN check with the 12/03 plain-NN run's last checkpoint, and what each selection rule picks
at the origin against that run's bags.
    PYTHONPATH=~/CubeRover_waypoint/src/nav2_stack:$PYTHONPATH ~/cuda_end/bin/python \
        scripts/al_analysis/dyn_replay/check_explorer.py      (ROS sourced)
"""
import time, pickle, numpy as np, random
from common import CACHE, AL
from pathlib import Path
from nav2_stack import escape
from nav2_stack.dynamics_explorer import DynamicsExplorer, MIN_CLEARANCE
def read_pgm(p):
    with open(p,'rb') as f:
        f.readline(); l=f.readline()
        while l.startswith(b'#'): l=f.readline()
        w,h=map(int,l.split()); f.readline()
        return np.frombuffer(f.read(),np.uint8).reshape(h,w)
g=read_pgm(Path(__file__).resolve().parents[3]/'src'/'nav2_stack'/'maps'/'map.pgm')[::-1]
grid=np.where(g<100,254,0).astype(np.uint8)
E=escape.Escaper.__new__(escape.Escaper); E.res=0.2; E.ox=E.oy=-5.0; E._build(grid); E.grid_loaded=True
E._load_costmap=lambda *a,**k: True
class N: pass
node=N()
FM=np.array([0.00372449,-0.03188930]); FS=np.array([0.19342424,0.31374899])
D=AL/'rosbags_12_03_26_unaware_of_terrain_nn_gp'
for sel in ('cosine','distance','random'):
    X=DynamicsExplorer(node,E,D,FM,FS,select=sel,log=print)
    if sel=='cosine':
        print(len(X.cands),'candidates; profile lengths',min(map(len,X.profiles)),max(map(len,X.profiles)))
        t=time.time(); X.set_model(sorted((D/'from_scratch_weights').glob('mlp128_trial*.pt'))[-1]); print('load',time.time()-t)
        d=pickle.load(open(CACHE/'bl'/'rosbags_12_02_26_kinematics_gp.pkl','rb'))
        starts=[segs[-1][-1,:3].astype(float) for b,segs in d.items()]
        cnts=[]; t=time.time()
        for s in starts:
            clr=X.rollout_clearance(s); cnts.append([(clr.min(1)>=MIN_CLEARANCE).sum()]+[(clr[:,j]>=MIN_CLEARANCE).sum() for j in range(clr.shape[1])])
        c=np.array(cnts); print(f"feasibility at {len(starts)} GP end poses ({(time.time()-t)/len(starts):.2f} s each): all checks median {np.median(c[:,0]):.0f}/{len(X.cands)}, none {np.mean(c[:,0]==0)*100:.0f}%; per rollout (kin, wide, straight, NN) " + ", ".join(f"{np.median(c[:,j]):.0f}" for j in range(1, c.shape[1])))
        t=time.time(); data=X.dataset(); print('dataset windows',data.shape,f'{time.time()-t:.1f}s')
    else:
        X.set_model(sorted((D/'from_scratch_weights').glob('mlp128_trial*.pt'))[-1]); X._bag_windows=Xc._bag_windows
    t=time.time(); k,info=X.choose(np.array([0.0,0.0,0.0])); print(sel,'choose at origin:',X.cands[k],info,f'{time.time()-t:.1f}s')
    if sel=='cosine': Xc=X
# ranking sanity: cosine top/bottom 5
ok,_=Xc.feasible(np.array([0.,0.,0.])); sc=Xc._scores(ok,Xc.dataset()); o=np.argsort(-sc)
print('cosine most novel:',[ (Xc.cands[ok[i]], round(-sc[i],3)) for i in o[:6]])
print('cosine least novel:',[ (Xc.cands[ok[i]], round(-sc[i],3)) for i in o[-4:]])
