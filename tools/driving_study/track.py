"""Detections -> two identities (A = pink corner start, B = teal corner) in feet, 30 Hz, NaN where unseen."""
import pickle,numpy as np,glob,sys
from scipy.signal import savgol_filter
FT=8/639.
LOGO={"dec":[(320,330,165,140),(320,300,165,190),(320,350,165,110)],"nov":[(322,300,170,240),(322,350,170,130),(322,455,75,50),(322,245,120,90)]}
DAZN=[(492,75),(75,146),(148,564),(565,494)]   # corner logos in the 640 px warp
def is_logo(d,ev):
    w,h=d[4]-d[2],d[5]-d[3]; cx,cy=(d[4]+d[2])/2,(d[5]+d[3])/2
    if any(abs(cx-a)<13 and abs(cy-b)<13 and abs(w-86)<16 and abs(h-86)<16 for a,b in DAZN): return True
    if ev=="dec" and ((abs(cx-264)<9 and abs(cy-360)<9 and abs(w-48)<12 and abs(h-72)<12) or (abs(cx-330)<14 and abs(cy-324)<10 and w>95 and h>120)): return True
    return any(abs(cx-a)<22 and abs(cy-b)<22 and abs(w-c)<35 and abs(h-e)<35 for a,b,c,e in LOGO[ev]) or w*h>22000
def hd(a,b): return 1-np.sqrt(np.maximum(a,0)*np.maximum(b,0)).sum()
def track(p):
    D=pickle.load(open(p,"rb")); ev=D["key"][:3]; n=len(D["dets"]); fps=D["fps"]
    P=np.full((2,n,2),np.nan);AX=np.full((2,n),np.nan);EL=np.full((2,n),np.nan);SZ=np.full((2,n),np.nan)
    st=[(60,60),(570,570)]; pos=[np.array(s,float) for s in st]; vel=[np.zeros(2)]*2; H=[None,None]; miss=[0,0]
    for i,fr in enumerate(D["dets"]):
        c=[d for d in fr if d[7]==0 and d[6]>=.15 and not is_logo(d,ev) and -5<d[0]<645]
        if H[0] is None:
            c=[d for d in c if d[6]>.5]
            a=[min(c,key=lambda d:np.hypot(d[0]-s[0],d[1]-s[1]),default=None) for s in st]
            if a[0] is None or a[1] is None or a[0] is a[1]: continue
            for k in (0,1): H[k]=a[k][11].astype(float); pos[k]=np.array(a[k][:2]); 
        C=np.full((2,len(c)+2),4.0); C[0,len(c)+1]=C[1,len(c)]=9
        for k in (0,1):
            for j,d in enumerate(c):
                pr=pos[k]+vel[k]*min(miss[k]+1,5); dist=np.hypot(*(np.array(d[:2])-pr)); gate=35+22*miss[k]
                C[k,j]=9 if dist>gate+40 else dist/(20+12*miss[k])+3.0*hd(H[k],d[11].astype(float))-.8*d[6]
        best=min(((C[0,a]+C[1,b],a,b) for a in range(C.shape[1]) for b in range(C.shape[1]) if a!=b))
        for k,j in ((0,best[1]),(1,best[2])):
            if j<len(c):
                d=c[j]; q=np.array(d[:2]); v=(q-pos[k])/(miss[k]+1); vel[k]=.6*np.clip(v,-30,30)+.4*vel[k] if miss[k]<4 else np.zeros(2)
                pos[k]=q; miss[k]=0; P[k,i]=q; AX[k,i]=d[9]; EL[k,i]=d[10]; SZ[k,i]=d[8]
                o=[x for x in c if x is not d]
                if d[6]>.6 and all(np.hypot(x[0]-d[0],x[1]-d[1])>90 for x in o): H[k]=.97*H[k]+.03*d[11]
            else: miss[k]+=1
    seen=(~np.isnan(P[:,:,0])).mean(1)
    X=P*FT
    for k in (0,1):                      # fill gaps < 0.35 s, smooth
        ok=~np.isnan(X[k,:,0]); idx=np.flatnonzero(ok)
        if len(idx)<30: continue
        gap=np.zeros(n,bool)
        for a,b in zip(idx[:-1],idx[1:]):
            if b-a>10: gap[a+1:b]=1
        gap[:idx[0]]=1; gap[idx[-1]+1:]=1
        for ax in (0,1):
            z=np.interp(np.arange(n),idx,X[k,idx,ax]); z=savgol_filter(z,9,2); z[gap]=np.nan; X[k,:,ax]=z
    V=np.gradient(X,axis=1)*fps
    return dict(key=D["key"],p=(D["p1"],D["p2"]),X=X,V=V,AX=AX,EL=EL,SZ=SZ*FT*FT,seen=seen,H=H)
if __name__=="__main__":
    for p in sorted(glob.glob("dets/*.pkl")):
        T=track(p); s=np.hypot(T["V"][...,0],T["V"][...,1]); d=np.hypot(*(T["X"][0]-T["X"][1]).T)
        print(f'{T["key"][:14]:15s}{T["p"][0][:14]:15s}{T["p"][1][:14]:15s} seen {T["seen"].round(2)}  speed p50/p90 A {np.nanpercentile(s[0],[50,90]).round(1)} B {np.nanpercentile(s[1],[50,90]).round(1)}  dist p50 {np.nanmedian(d):.1f}  max speed {np.nanmax(s,axis=1).round(0)}')
