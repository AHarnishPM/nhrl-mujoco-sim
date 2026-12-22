"""Same driving metrics for real tracks and for the sim. X: (2,n,2) ft, 30 Hz, y down, NaN = unseen; arena 8 ft."""
import numpy as np
FPS=30
def runs(b):
    d=np.diff(np.r_[0,b.astype(int),0]); return list(zip(np.flatnonzero(d==1),np.flatnonzero(d==-1)))
def raw(X,near=1.35,far=2.2):
    V=np.gradient(X,axis=1)*FPS; s=np.hypot(V[...,0],V[...,1]); n=X.shape[1]
    r=X[1]-X[0]; d=np.hypot(r[:,0],r[:,1]); out=[]
    # contacts with hysteresis
    con=[];armed=True
    for i in range(n):
        if np.isnan(d[i]): continue
        if armed and d[i]<near: con.append(i);armed=False
        elif d[i]>far: armed=True
    inair=np.zeros(n,bool)
    for c in con: inair[c:c+int(.5*FPS)]=1
    for k in (0,1):
        u=(r if k==0 else -r)/np.maximum(d,1e-6)[:,None]; v=V[k]; sp=s[k]
        ok=~np.isnan(d)&~np.isnan(sp)&~inair&(sp<16)
        rad=(v*u).sum(1); lat=v[:,0]*u[:,1]-v[:,1]*u[:,0]; ang=np.degrees(np.arctan2(np.abs(lat),rad))
        mv=ok&(sp>1.5); x=X[k]; wall=np.minimum(np.minimum(x[:,0],8-x[:,0]),np.minimum(x[:,1],8-x[:,1]))
        o=dict(speed=sp[ok],still=(sp[ok]<1).astype(float),wall=wall[ok],dist=d[ok],ang=ang[mv],angfar=ang[mv&(d>2.5)],
               pause=np.array([(b-a)/FPS for a,b in runs(ok&(sp<1)) if b-a>=5 and b<n-1]),
               burst=np.array([(b-a)/FPS for a,b in runs(ok&(sp>2)) if b-a>=5]))
        hd=np.unwrap(np.where(np.isnan(v).any(1),0,np.arctan2(v[:,1],v[:,0]))); w=np.degrees(np.abs(np.gradient(hd)))*FPS
        o["turn"]=w[mv&(sp>3)]
        o["speedfar"]=sp[ok&(d>2.5)]; o["speedapp"]=sp[mv&(rad>1.5)&(d>1.5)]
        ch=[]; lead=[]
        for c in con:
            j=max(0,c-3)
            if np.isnan(rad[j]): continue
            a=j
            while a>0 and not np.isnan(rad[a-1]) and rad[a-1]>1.5: a-=1
            ch.append((rad[j],d[a] if j-a>=3 else np.nan,(j-a)/FPS,sp[j]))
        o["hitrad"]=np.array([c[0] for c in ch]); o["chdist"]=np.array([c[1] for c in ch if c[2]>.1]); o["chdur"]=np.array([c[2] for c in ch if c[2]>.1])
        # what it does 0.5-1.2 s after a contact
        po=[]
        for c in con:
            z=slice(c+15,c+36); q=rad[z]; 
            if np.isfinite(q).sum()>8: po.append(np.nanmean(q))
        o["post"]=np.array(po); o["regap"]=np.diff(con)/FPS if len(con)>1 else np.array([])
        # peak acceleration-ish: 0.2 s speed gain while moving off
        o["acc"]=(sp[6:]-sp[:-6])[(sp[:-6]<1)&ok[6:]&ok[:-6]&(sp[6:]>2)]*5
        o["ncon"]=np.array([len(con)]); o["secs"]=np.array([np.isfinite(d).sum()/FPS]); out.append(o)
    return out
def pool(L):
    return {k:np.concatenate([np.atleast_1d(o[k]) for o in L]).astype(float) for k in L[0]}
def summ(o):
    p=lambda k,q:float(np.nanpercentile(o[k],q)) if len(o[k]) else np.nan
    a=o["ang"];f=o["angfar"]
    return {"speed p50":p("speed",50),"speed p90":p("speed",90),"speed p99":p("speed",99),"still %":100*np.nanmean(o["still"]),
     "pause s p50":p("pause",50),"pause s p90":p("pause",90),"burst s p50":p("burst",50),"burst s p90":p("burst",90),
     "toward %":100*np.mean(a<45),"sideways %":100*np.mean((a>=45)&(a<=135)),"away %":100*np.mean(a>135),
     "far toward %":100*np.mean(f<45),"far away %":100*np.mean(f>135),"approach speed p50":p("speedapp",50),"approach speed p90":p("speedapp",90),
     "path turn deg/s p50":p("turn",50),"wall ft p50":p("wall",50),"<1 ft of wall %":100*np.nanmean(o["wall"]<1),"dist p50":p("dist",50),"dist p90":p("dist",90),
     "contacts/min":60*o["ncon"].sum()/o["secs"].sum(),"gap s p50":p("regap",50),"gap s p90":p("regap",90),"closing at contact p50":p("hitrad",50),"closing at contact p90":p("hitrad",90),
     "charge from ft p50":p("chdist",50),"charge from ft p90":p("chdist",90),"charge s p50":p("chdur",50),"after hit: backs off %":100*np.nanmean(o["post"]<-1) if len(o["post"]) else np.nan,"after hit: re-attacks %":100*np.nanmean(o["post"]>1) if len(o["post"]) else np.nan,"accel ft/s2 p90":p("acc",90)}
