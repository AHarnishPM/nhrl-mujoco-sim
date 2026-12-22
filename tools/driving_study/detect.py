"""Stream BrettZone overhead video, warp the floor to 640x640, run NanoSegAaron, save detections (no video is saved).
Run with the Autonomous-26-27 .venv, in a scratch folder holding fights.json (index_fights.py):
  python detect.py dec26_W-14 dec26_W-12      -> dets/<fight>.pkl + thumbs/<fight>/ ; then track.py, metrics.py"""
import sys,json,time,pickle,subprocess,cv2,numpy as np,threading,queue,os
from ultralytics import YOLO
HERE=os.path.dirname(os.path.abspath(__file__))
def fights(): return {x["t"][5:10]+"_"+x["id"]:x for x in json.load(open("fights.json"))}
kind="coreml"; keys=sys.argv[1:]; F=fights(); co=json.load(open(HERE+"/corners.json"))
D=os.path.expanduser(os.environ.get("NANOSEG","~/Autonomous-26-27/machine/models/NanoSegAaron/640/NanoSegAaron"))
os.makedirs('dets',exist_ok=True)
model=YOLO(D+(".mlpackage" if kind=="coreml" else ".pt"),task="segment"); BS=1 if kind=="coreml" else 16
S=np.float32([[0,0],[639,0],[639,639],[0,639]]); DUR=60
def homog(x,im):
    k=x["t"][5:10]+"_"+x["recs"][0]["cam"].replace("-Overhead-High","")
    ref=cv2.imread(f"{HERE}/ref_{k}.jpg"); orb=cv2.ORB_create(3000)
    a,da=orb.detectAndCompute(cv2.cvtColor(ref,6),None); b,db=orb.detectAndCompute(cv2.cvtColor(im,6),None)
    m=cv2.BFMatcher(cv2.NORM_HAMMING,True).match(da,db)
    H,_=cv2.findHomography(np.float32([a[q.queryIdx].pt for q in m]),np.float32([b[q.trainIdx].pt for q in m]),cv2.RANSAC,3)
    c=cv2.perspectiveTransform(np.float32(co[k])[None],H)[0]
    return cv2.getPerspectiveTransform(np.float32(c),S)
def feats(im,r):
    fr=[]
    if r.masks is None: return fr
    hs=None
    for b,c,cl,poly in zip(r.boxes.xyxy.cpu().numpy(),r.boxes.conf.cpu().numpy(),r.boxes.cls.cpu().numpy(),r.masks.xy):
        if len(poly)<4: continue
        x0,y0=np.maximum(np.floor(b[:2]).astype(int),0); x1,y1=np.ceil(b[2:]).astype(int)+1
        crop=im[y0:y1,x0:x1]; mk=np.zeros(crop.shape[:2],np.uint8); cv2.fillPoly(mk,[(poly-[x0,y0]).astype(np.int32)],1)
        mo=cv2.moments(mk,True)
        if mo["m00"]<20: continue
        ax=.5*np.arctan2(2*mo["mu11"],mo["mu20"]-mo["mu02"]); l=np.linalg.eigvalsh([[mo["mu20"],mo["mu11"]],[mo["mu11"],mo["mu02"]]])
        h=cv2.calcHist([cv2.cvtColor(crop,cv2.COLOR_BGR2HSV)],[0,1,2],mk,[8,4,4],[0,180,0,256,0,256]).ravel(); h/=h.sum()+1e-9
        fr.append((mo["m10"]/mo["m00"]+x0,mo["m01"]/mo["m00"]+y0,*map(float,b),float(c),int(cl),mo["m00"],ax,float(np.sqrt(l[1]/max(l[0],1e-9))),h.astype(np.float16)))
    return fr
for key in keys:
    try: os.close(os.open(f"dets/{key}.lock",os.O_CREAT|os.O_EXCL))
    except FileExistsError: continue
    x=F[key]; r=x["recs"][0]; t0=time.time(); st=r["tl"]["fightStart"]; dur=min(DUR,x["len"])
    p=subprocess.Popen(["ffmpeg","-v","error","-ss",str(st),"-t",str(dur),"-i",r["p720"],"-vf","fps=30","-f","rawvideo","-pix_fmt","bgr24","-"],stdout=subprocess.PIPE)
    q=queue.Queue(60); n=1280*720*3; cap=[None]
    def rd():
        while True:
            b=p.stdout.read(n)
            if len(b)<n: q.put(None); return
            im=np.frombuffer(b,np.uint8).reshape(720,1280,3)
            if cap[0] is None: cap[0]=homog(x,im)
            q.put(cv2.warpPerspective(im,cap[0],(640,640)))
    threading.Thread(target=rd,daemon=True).start()
    dets=[];ims=[];done=False;os.makedirs("thumbs/"+key,exist_ok=True)
    while not done:
        im=q.get(); done=im is None
        if not done: ims.append(im)
        if ims and (done or len(ims)==BS):
            for a,res in zip(ims,model.predict(ims if BS>1 else ims[0],imgsz=640,conf=.1,iou=.6,verbose=False,**({} if BS==1 else {"device":"mps"}))):
                if len(dets)%10==0: cv2.imwrite(f"thumbs/{key}/{len(dets):05d}.jpg",cv2.resize(a,(400,400),interpolation=cv2.INTER_AREA),[1,85])
                dets.append(feats(a,res))
            ims=[]
    p.wait(); pickle.dump(dict(key=key,p1=x["p1"],p2=x["p2"],fps=30,dets=dets),open(f"dets/{key}.pkl","wb"))
    print(kind,key,len(dets),"frames %.0fs"%(time.time()-t0),flush=True)
