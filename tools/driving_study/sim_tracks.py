import os,sys,pickle,multiprocessing as mp
os.environ["NHRL_HEADLESS"]="1"; sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import numpy as np
S0=int(os.environ.get("S0","1"))
def one(a):
    opp,robot,seed,secs,mode=a
    from hueysim.sim import Sim
    from hueysim.model import slot_defaults,competition_throttles
    p=dict(hType="bink",oType=robot,arena="3lb",opp=opp,mode=mode,autoReset=False,randomSpawn=False,dmg=False)
    p.update(slot_defaults(robot,"o")); p.update(competition_throttles(robot,"o"))
    s=Sim(p,seed=seed); X=[]; L=[]; from hueysim import control as C
    for i in range(int(secs*30)):
        s.step(1/30); L.append((s.brain.nd['move'] if s.brain.nd else '-',s.O['up'],s.O['v'],s.H['up'],s.opp_cmd)); X.append(((s.H["x"],s.H["y"]),(s.O["x"],s.O["y"])))
    return opp,robot,seed,np.array(X).transpose(1,0,2)/C.PXFT,L
if __name__=="__main__":
    out,opps,seeds,secs,jobs=sys.argv[1],sys.argv[2].split(","),int(sys.argv[3]),float(sys.argv[4]),int(sys.argv[5]); mode=sys.argv[6] if len(sys.argv)>6 else "pn"
    J=[(o,"bink",s,secs,mode) for o in opps for s in range(S0,S0+seeds)]
    with mp.get_context("spawn").Pool(jobs) as p: R=p.map(one,J,chunksize=1)
    pickle.dump(R,open(out,"wb")); print(out,len(R))
