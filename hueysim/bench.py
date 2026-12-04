"""Headless evaluation: run a config against a mix of opponent robots/behaviours and score it.

Examples
--------
  python -m hueysim.bench                                   # defaults, all scenarios
  python -m hueysim.bench --set mode=legacy --secs 60
  python -m hueysim.bench --scen bink:turret,box3:evade
  python -m hueysim.bench --sweep pnTurnKp=0.004,0.008,0.012 --jobs 4

Score = points per minute (contact-type weights from the Scoring sliders: our weapon on
their body +1, clashes +0.5, wedge contacts +0.25, their weapon on us -1 / -0.5), averaged
over scenarios. A round ends at a +/-1 event, after N scoring events, or after --timeout s.
"""

from __future__ import annotations

import argparse
import json
import multiprocessing as mp
import sys

from .model import competition_throttles, slot_defaults
from .params import DEFAULTS, coerce, robot_scoring

# (opponent robot, opponent behaviour)
SCENARIOS = [
    ("bink", "turret"), ("bink", "advance"), ("bink", "juke"), ("bink", "evade"),
    ("bink_noplow", "turret"), ("bink_noplow", "juke"), ("bink_noplow", "jink"),
    ("box3", "still"), ("box3", "evade"), ("box3", "circle"),
]
# Scenario sets by arena: the 12 lb set is every real 12 lb robot (incl. our own robot's twin) x every
# scripted behaviour. Opponents run at their team's competition weapon settings (robot.json "competition").
SCENARIO_SETS = {
    "3lb": SCENARIOS,
    "12lb": [(r, b) for r in ("apollo", "benny", "beater") for b in ("turret", "advance", "juke", "evade", "circle", "jink")],
}


def run_one(params: dict, scen: tuple, seed: int, secs: float, timeout: float) -> dict:
    import os
    os.environ.setdefault("NHRL_HEADLESS", "1")      # no visual meshes in batch runs: same physics, far less memory
    from .sim import Sim
    p = dict(params)
    p.update({"oType": scen[0], "opp": scen[1], "autoReset": True, "randomSpawn": True})
    p.update({k: v for k, v in slot_defaults(scen[0], "o").items() if k not in (params or {})})
    p.update({k: v for k, v in competition_throttles(scen[0], "o").items() if k not in (params or {})})
    p.update({k: v for k, v in robot_scoring(p.get("hType", DEFAULTS["hType"])).items() if k not in (params or {})})
    sim = Sim(p, seed=seed)
    mode = sim.P["mode"]
    timeouts, t_end = 0, sim.t + secs
    while sim.t < t_end:
        sim.step(0.05)
        if sim.t - sim.round_start > timeout:
            timeouts += 1
            sim.reset_round()
    st = sim.stats[mode]
    return {"points": st["points"], "time": st["time"], "scored": st["scored_rounds"], "timeouts": timeouts,
            "tfs": sum(st["tfs"]), "ntfs": len(st["tfs"]), "pev": st["pev"], "hits": st["hits"], "taken": st["taken"],
            "flips": st["flips"], "dmg": st["dmg"], "dmgTaken": st["dmgTaken"], "kos": st["kos"], "kod": st["kod"]}


def _job(a):
    return a[0], run_one(*a[1:])


def evaluate(params: dict, scenarios=SCENARIOS, seeds=(1, 2), secs=40.0, timeout=6.0, jobs=1, pool=None) -> dict:
    tasks = [(f"{s[0]}:{s[1]}", params, s, sd, secs, timeout) for s in scenarios for sd in seeds]
    if pool is not None:
        results = pool.map(_job, tasks)
    elif jobs > 1:
        with mp.get_context("spawn").Pool(jobs) as p:
            results = p.map(_job, tasks)
    else:
        results = [_job(t) for t in tasks]
    agg: dict = {}
    for name, r in results:
        a = agg.setdefault(name, {"points": 0.0, "time": 0.0, "scored": 0, "timeouts": 0, "tfs": 0.0, "ntfs": 0, "pev": {},
                                  "hits": 0, "taken": 0, "flips": 0, "dmg": 0.0, "dmgTaken": 0.0, "kos": 0, "kod": 0})
        for k in ("points", "time", "scored", "timeouts", "tfs", "ntfs", "hits", "taken", "flips", "dmg", "dmgTaken", "kos", "kod"):
            a[k] += r[k]
        for k, v in r["pev"].items():
            a["pev"][k] = a["pev"].get(k, 0) + v
    out = {}
    for name, a in agg.items():
        rounds = a["scored"] + a["timeouts"]
        out[name] = {"points_per_min": a["points"] / (a["time"] / 60.0), "points_per_round": a["points"] / max(rounds, 1),
                     "first_score_s": a["tfs"] / a["ntfs"] if a["ntfs"] else None,
                     "timeout_rate": a["timeouts"] / max(rounds, 1), "events": a["pev"], "flips": a["flips"],
                     "dmg_per_min": a["dmg"] / (a["time"] / 60.0), "dmg_taken_per_min": a["dmgTaken"] / (a["time"] / 60.0),
                     "kos": a["kos"], "kod": a["kod"]}
    out["score"] = sum(v["points_per_min"] for k, v in out.items()) / len(agg)
    return out


def print_table(res: dict, title: str = ""):
    if title:
        print(f"\n== {title}")
    print(f"{'scenario':16s}{'pts/min':>8s}{'pts/round':>10s}{'1st score':>10s}{'timeouts':>9s}{'dmg J/min':>10s}{'taken':>7s}{'KO':>4s}{'KOd':>4s}  events")
    for name, r in res.items():
        if name == "score":
            continue
        fs = f"{r['first_score_s']:.2f}" if r["first_score_s"] is not None else "—"
        ev = ", ".join(f"{k} {v}" for k, v in sorted(r["events"].items(), key=lambda kv: -kv[1]))
        print(f"{name:16s}{r['points_per_min']:8.1f}{r['points_per_round']:10.2f}{fs:>10s}{r['timeout_rate'] * 100:8.0f}%"
              f"{r['dmg_per_min']:10.0f}{r['dmg_taken_per_min']:7.0f}{r['kos']:4d}{r['kod']:4d}  {ev}")
    print(f"score (mean points/min): {res['score']:.2f}")


def parse_sets(items):
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        out[k] = coerce(k, v)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", help="JSON settings file (e.g. exported from the UI)")
    ap.add_argument("--set", nargs="*", metavar="KEY=VALUE", help="override parameters")
    ap.add_argument("--scen", default=",".join(f"{a}:{b}" for a, b in SCENARIOS), help="comma-separated robot:behaviour")
    ap.add_argument("--seeds", type=int, default=2, help="seeds per scenario")
    ap.add_argument("--secs", type=float, default=40, help="sim seconds per run")
    ap.add_argument("--timeout", type=float, default=6, help="round timeout (s)")
    ap.add_argument("--sweep", metavar="KEY=V1,V2,...", help="evaluate each value of one parameter")
    ap.add_argument("--jobs", type=int, default=max(1, (mp.cpu_count() or 2) - 1))
    ap.add_argument("--json", help="write results to this file")
    a = ap.parse_args(argv)

    params = {}
    if a.config:
        params.update(json.load(open(a.config)))
    params.update(parse_sets(a.set))
    scen = [tuple(x.split(":")) for x in a.scen.split(",") if x]
    seeds = list(range(1, a.seeds + 1))
    results = {}
    runs = [(None, params)]
    if a.sweep:
        key, vals = a.sweep.split("=", 1)
        runs = [(f"{key}={v}", {**params, key: coerce(key, v)}) for v in vals.split(",")]
    for label, p in runs:
        res = evaluate(p, scen, seeds, a.secs, a.timeout, a.jobs)
        results[label or "run"] = res
        print_table(res, label or (json.dumps(params) if params else "defaults"))
    if a.json:
        json.dump(results, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    sys.exit(main())
