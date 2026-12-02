"""Random search + local refinement of controller gains on the physics sim.

  python -m hueysim.tune --mode pn --budget 100 --jobs 4 --out tuned_pn.json
  python -m hueysim.tune --mode legacy --budget 40 --out tuned_legacy.json

Re-run this after changing physical parameters (motor specs, mass, friction) so the
gains match the robot. Load the result in the UI ("Load settings") or pass it to
`run.py --config` / `bench --config`.
"""

from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import random

from .bench import SCENARIOS, evaluate, print_table
from .params import coerce

SPACES = {
    "pn": {
        "pnTurnKp": (0.003, 0.03, "log"), "pnTurnKd": (0.0, 0.002), "pnSpeedKp": (0.004, 0.02),
        "N": (0.0, 4.0), "alignFar": (0.2, 1.0), "cutoff": (30, 120),
        "velWin": (40, 250), "latComp": (0, 150), "speedExp": (0.0, 2.0), "tp": (0.0, 1.0),
    },
    "legacy": {"turnKp": (0.002, 0.03, "log"), "turnKd": (0.0, 0.002), "speedKp": (0.002, 0.02)},
    "intercept": {"turnKp": (0.002, 0.03, "log"), "turnKd": (0.0, 0.002), "speedKp": (0.002, 0.02), "icptK": (0.4, 1.5),
                  "icptMaxT": (0.1, 1.5), "velWin": (50, 300), "latComp": (0, 150), "tp": (0.0, 1.0)},
}


def sample(space, rng):
    c = {}
    for k, spec in space.items():
        lo, hi = spec[0], spec[1]
        c[k] = math.exp(rng.uniform(math.log(lo), math.log(hi))) if len(spec) > 2 else rng.uniform(lo, hi)
    return c


def perturb(c, space, rng, scale):
    d = dict(c)
    for k, spec in space.items():
        if rng.random() < 0.4:
            lo, hi = spec[0], spec[1]
            if len(spec) > 2:
                d[k] = math.exp(math.log(d[k]) + rng.uniform(-1, 1) * scale * math.log(hi / lo))
            else:
                d[k] += rng.uniform(-1, 1) * scale * (hi - lo)
            d[k] = min(hi, max(lo, d[k]))
    return d


def to_params(c, base):
    p = dict(base)
    for k, v in c.items():
        if k == "pnFullD":
            continue
        p[k] = coerce(k, v)
    if "pnFullD" in c:
        p["pnFull"] = coerce("pnFull", c.get("pnOff", p.get("pnOff", 0)) + c["pnFullD"])
    return p


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=list(SPACES), default="pn")
    ap.add_argument("--config", help="base settings JSON (physics etc.)")
    ap.add_argument("--budget", type=int, default=100, help="total configs to evaluate")
    ap.add_argument("--secs", type=float, default=30)
    ap.add_argument("--fixed", nargs="*", metavar="KEY=VALUE", default=[], help="parameters held fixed during the search")
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--scen", default=",".join(f"{a}:{b}" for a, b in SCENARIOS))
    ap.add_argument("--jobs", type=int, default=max(1, (mp.cpu_count() or 2) - 1))
    ap.add_argument("--out", default="tuned.json")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args(argv)

    base = json.load(open(a.config)) if a.config else {}
    for it in a.fixed:
        k, v = it.split("=", 1)
        base[k] = coerce(k, v)
    base["mode"] = a.mode
    space, rng = SPACES[a.mode], random.Random(a.seed)
    opps, seeds = [tuple(x.split(":")) for x in a.scen.split(",")], list(range(101, 101 + a.seeds))
    tried = []
    with mp.get_context("spawn").Pool(a.jobs) as pool:
        def ev(c):
            res = evaluate(to_params(c, base), opps, seeds, a.secs, pool=pool)
            tried.append((res["score"], c, res))
            print(f"[{len(tried):3d}/{a.budget}] score {res['score']:6.2f}  best {max(t[0] for t in tried):6.2f}  {json.dumps({k: round(v, 5) for k, v in c.items()})}", flush=True)

        # start from the current defaults so the search can only improve on them
        from .params import DEFAULTS
        start = {k: DEFAULTS[k] for k in space if k in DEFAULTS}
        if "pnFullD" in space:
            start["pnFullD"] = max(0.1, DEFAULTS["pnFull"] - DEFAULTS["pnOff"])
        ev(start)
        n_random = max(1, int(a.budget * 0.5))
        while len(tried) < n_random:
            ev(sample(space, rng))
        for scale in (0.15, 0.08, 0.04):
            top = sorted(tried, key=lambda t: -t[0])[:4]
            for _ in range(max(1, (a.budget - n_random) // 12)):
                for _, c, _ in top:
                    if len(tried) < a.budget:
                        ev(perturb(c, space, rng, scale))
        # validate the top 3 on fresh seeds
        top = sorted(tried, key=lambda t: -t[0])[:3]
        fresh = list(range(901, 901 + a.seeds + 1))
        val = [(evaluate(to_params(c, base), opps, fresh, a.secs, pool=pool), c) for _, c, _ in top]
    val.sort(key=lambda t: -t[0]["score"])
    best_res, best_c = val[0]
    best = to_params(best_c, base)
    json.dump({k: (round(v, 6) if isinstance(v, float) else v) for k, v in best.items()}, open(a.out, "w"), indent=1)
    print_table(best_res, f"best on fresh seeds -> {a.out}")


if __name__ == "__main__":
    main()
