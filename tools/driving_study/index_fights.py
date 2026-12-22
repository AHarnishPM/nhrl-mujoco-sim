import json,subprocess,concurrent.futures as cf
A="https://brettzone.nhrl.io/brettZone/api.php"
def get(u): return json.loads(subprocess.run(["curl","-s","-m","30",u],capture_output=True).stdout)
out=[]
def one(a):
    t,f=a
    r=get(f"{A}/video-feeds/fight/{t}/{f['id']}")
    o=[x for x in r.get("recordings",[]) if "Overhead" in x["camera"]]
    return dict(t=t,id=f["id"],p1=f["player1"],p2=f["player2"],cage=f["cage"],len=f["matchLength"],win=f["player1wins"],how=f["winAnnotation"],
      recs=[dict(cam=x["camera"],src=x["s3path"],p720=x["proxy720"],tl=x.get("timeline")) for x in o])
jobs=[(t,f) for t in ("nhrl_dec26pro_3lb","nhrl_nov26pro_3lb") for f in get(f"{A}/tournaments/{t}/fights")["fights"]]
with cf.ThreadPoolExecutor(6) as ex: out=list(ex.map(one,jobs))
json.dump(out,open("fights.json","w"),indent=1)
for x in out: print(x["t"][5:10],x["id"],x["cage"],x["p1"],"v",x["p2"],x["len"],x["how"],[r["cam"] for r in x["recs"]])
