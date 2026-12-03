"""Random search + local refinement of controller gains on the physics sim.

  python -m hueysim.tune --mode pn --budget 100 --jobs 4 --out tuned_pn.json
  python -m hueysim.tune --mode legacy --budget 40 --out tuned_legacy.json

PN profile for one robot + arena (writes presets/pn/<robot>_<arena>.json, which the panel loads):

  python -m hueysim.tune --mode pn --robot benny --arena 12lb --fixed hWpn=0.65 --budget 150 --jobs 8 --profile

The 12 lb cage uses the 12 lb scenario set (bench.SCENARIO_SETS) unless --scen is given. Every
evaluated candidate goes to tuning_runs/<name>.jsonl, so an interrupted run continues where it
stopped when restarted with the same command (--fresh starts over).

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

import pathlib
import time

from .bench import SCENARIO_SETS, SCENARIOS, evaluate, print_table
from .params import DEFAULTS, PN_PROFILE_KEYS, coerce, pn_profile, pn_profile_path, robot_scoring

SPACES = {
    "pn": {
        "pnTurnKp": (0.003, 0.03, "log"), "pnTurnKd": (0.0, 0.002), "pnSpeedKp": (0.004, 0.02),
        "N": (0.0, 4.0), "alignFar": (0.2, 1.0), "cutoff": (30, 120),
        "velWin": (40, 250), "latComp": (0, 150), "speedExp": (0.0, 2.0), "tp": (0.0, 1.0),
        "rNear": (0.5, 4.0), "pnOff": (0.0, 3.0), "pnFullD": (0.2, 3.0), "pnMax": (0.3, 1.0),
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


def search_tpe(a, space, start, prev, tried, ev_new, log_path, t0):
    """Optuna multivariate TPE. Every logged candidate (from either sampler) is given to the study as a
    finished trial, so restarting or switching samplers loses nothing; the starting gains go first."""
    try:
        import optuna
    except ImportError:
        raise SystemExit("--sampler tpe needs Optuna:  pip install optuna   (or use --sampler random)")
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    dists = {k: optuna.distributions.FloatDistribution(spec[0], spec[1], log=len(spec) > 2) for k, spec in space.items()}

    def clip(c):
        return {k: min(space[k][1], max(space[k][0], float(c[k]))) for k in space if k in c}

    study = optuna.create_study(direction="maximize", sampler=optuna.samplers.TPESampler(
        multivariate=True, n_startup_trials=10, seed=a.seed))
    for e in prev:
        c = clip(e["c"])
        if len(c) == len(space):
            study.add_trial(optuna.trial.create_trial(params=c, distributions=dists, value=e["res"]["score"]))
        tried.append((e["res"]["score"], e["c"], e["res"]))
    if prev:
        print(f"[{len(tried):3d}/{a.budget}] loaded {len(prev)} logged candidates, best {max(t[0] for t in tried):6.2f}", flush=True)
    else:
        study.enqueue_trial(start)
    n0 = len(tried)
    while len(tried) < a.budget:
        trial = study.ask(dists)
        c = dict(trial.params)
        res = ev_new(c)
        study.tell(trial, res["score"])
        with open(log_path, "a") as f:
            f.write(json.dumps({"c": c, "res": res, "sampler": "tpe"}) + "\n")
        tried.append((res["score"], c, res))
        eta = (time.time() - t0) / (len(tried) - n0) * (a.budget - len(tried)) / 60
        print(f"[{len(tried):3d}/{a.budget}] score {res['score']:6.2f}  best {max(t[0] for t in tried):6.2f}  "
              f"~{eta:.0f} min left  {json.dumps({k: round(v, 5) for k, v in c.items()})}", flush=True)


def write_profile(robot, arena, best, start_vals, about):
    path = pn_profile_path(robot, arena)
    path.parent.mkdir(parents=True, exist_ok=True)
    prof_out = {"_about": about, **{k: (round(best[k], 6) if isinstance(best[k], float) else best[k])
                                    for k in PN_PROFILE_KEYS if k in best}}
    for k in PN_PROFILE_KEYS:
        prof_out.setdefault(k, start_vals[k])
    json.dump(prof_out, open(path, "w"), indent=1)
    print(f"wrote PN profile {path}")


def validate_only(a, prev, start, start_vals, base, opps, robot, arena, name, out, log_dir):
    """Re-check the best logged candidates on seeds no search or earlier check used, one seed at a time so
    the spread across seeds shows how much of each score is luck."""
    import statistics as st
    if not prev:
        raise SystemExit(f"no logged candidates in {log_dir / (name + '.jsonl')}")
    ranked = sorted(prev, key=lambda e: -e["res"]["score"])
    cands = [("start", start, None)] + [(f"#{prev.index(e) + 1}", e["c"], e["res"]["score"]) for e in ranked[:a.top]]
    seeds = list(range(1001, 1001 + a.val_seeds))
    print(f"re-checking the starting gains and the top {a.top} of {len(prev)} logged candidates on {len(seeds)} fresh seeds "
          f"x {len(opps)} scenarios x {a.secs:.0f} s, {a.jobs} jobs", flush=True)
    rows, t0 = [], time.time()
    with mp.get_context("spawn").Pool(a.jobs) as pool:
        for i, (label, c, search) in enumerate(cands):
            per = [evaluate(to_params(c, base), opps, [sd], a.secs, pool=pool) for sd in seeds]
            sc = [r["score"] for r in per]
            mean, se = st.mean(sc), (st.stdev(sc) / len(sc) ** 0.5 if len(sc) > 1 else float("nan"))
            by_opp = {}
            for r in per:
                for k, v in r.items():
                    if k != "score":
                        by_opp.setdefault(k.split(":")[0], []).append(v["points_per_min"])
            rows.append({"label": label, "c": c, "search": search, "mean": mean, "se": se, "seeds": sc,
                         "by_opp": {k: st.mean(v) for k, v in by_opp.items()}, "per_seed": per})
            left = (time.time() - t0) / (i + 1) * (len(cands) - i - 1) / 60
            print(f"  {label:6s} search {('%6.2f' % search) if search is not None else '     -'}  fresh {mean:6.2f} +/- {se:4.2f}  "
                  f"seeds {[round(x, 1) for x in sc]}  " + "  ".join(f"{k} {v:.1f}" for k, v in rows[-1]["by_opp"].items())
                  + f"   ~{left:.0f} min left", flush=True)
    best = max(rows[1:], key=lambda r: r["mean"])
    st0 = rows[0]
    print(f"\nwinner {best['label']}: {best['mean']:.2f} +/- {best['se']:.2f} pts/min on fresh seeds "
          f"(search score {best['search']:.2f}); starting gains {st0['mean']:.2f} +/- {st0['se']:.2f}")
    json.dump({"rows": [{k: v for k, v in r.items() if k != "per_seed"} for r in rows], "seeds": seeds},
              open(log_dir / f"{name}_recheck.json", "w"), indent=1)
    params = to_params(best["c"], base)
    json.dump({k: (round(v, 6) if isinstance(v, float) else v) for k, v in params.items()}, open(out, "w"), indent=1)
    if a.profile and a.mode == "pn":
        sc = {k: v for k, v in robot_scoring(robot).items() if v != DEFAULTS[k]}
        about = (f"PN + pointing gains for {robot} in the {arena} cage, from `python -m hueysim.tune` "
                 + (f"with its scoring weights {json.dumps(sc)}, " if sc else "")
                 + f"({len(prev)} candidates, {len(opps)} scenarios, fixed {json.dumps({k: v for k, v in base.items() if k != 'mode'})}). "
                 f"Re-checked the top {a.top} on {len(seeds)} fresh seeds: {best['mean']:.2f} +/- {best['se']:.2f} pts/min "
                 f"vs {st0['mean']:.2f} +/- {st0['se']:.2f} for the starting gains.")
        write_profile(robot, arena, params, start_vals, about)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=list(SPACES), default="pn")
    ap.add_argument("--config", help="base settings JSON (physics etc.)")
    ap.add_argument("--robot", help="our robot (hType); also picks the profile name")
    ap.add_argument("--arena", help="3lb or 12lb; also picks the default scenario set")
    ap.add_argument("--budget", type=int, default=100, help="total configs to evaluate")
    ap.add_argument("--secs", type=float, default=30)
    ap.add_argument("--fixed", nargs="*", metavar="KEY=VALUE", default=[], help="parameters held fixed during the search")
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--scen", help="comma-separated robot:behaviour (default: the arena's scenario set)")
    ap.add_argument("--jobs", type=int, default=max(1, (mp.cpu_count() or 2) - 1))
    ap.add_argument("--out", help="full settings JSON of the winner (default tuned_<name>.json)")
    ap.add_argument("--profile", action="store_true", help="also write presets/pn/<robot>_<arena>.json (PN mode)")
    ap.add_argument("--fresh", action="store_true", help="ignore an earlier run's log and start over")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--sampler", choices=["tpe", "random"], default="tpe",
                    help="tpe: Optuna's multivariate TPE (learns from every result; needs `pip install optuna`); "
                         "random: the original random search + local refinement")
    ap.add_argument("--validate-only", action="store_true",
                    help="no search: replay the top --top logged candidates (and the starting gains) on --val-seeds "
                         "fresh seeds each, report mean +/- SE across seeds, and (with --profile) write the winner")
    ap.add_argument("--top", type=int, default=8, help="candidates to re-check with --validate-only")
    ap.add_argument("--val-seeds", type=int, default=4, help="fresh seeds per candidate with --validate-only")
    a = ap.parse_args(argv)

    base = json.load(open(a.config)) if a.config else {}
    if a.robot:
        base["hType"] = a.robot
    if a.arena:
        base["arena"] = a.arena
    for it in a.fixed:
        k, v = it.split("=", 1)
        base[k] = coerce(k, v)
    base["mode"] = a.mode
    robot, arena = base.get("hType", DEFAULTS["hType"]), base.get("arena", DEFAULTS["arena"])
    name = f"{a.mode}_{robot}_{arena}"
    out = a.out or f"tuned_{name}.json"
    space, rng = SPACES[a.mode], random.Random(a.seed)
    scen = a.scen or ",".join(f"{r}:{b}" for r, b in SCENARIO_SETS.get(arena, SCENARIOS))
    opps, seeds = [tuple(x.split(":")) for x in scen.split(",")], list(range(101, 101 + a.seeds))

    # start from this robot's current profile (or the defaults) so the search can only improve on it
    prof = pn_profile(robot, arena) if a.mode == "pn" else {}
    start_vals = {**DEFAULTS, **prof, **{k: v for k, v in base.items() if k in DEFAULTS}}
    start = {k: start_vals[k] for k in space if k in start_vals}
    if "pnFullD" in space:
        start["pnFullD"] = min(space["pnFullD"][1], max(space["pnFullD"][0], start_vals["pnFull"] - start_vals["pnOff"]))
    for k in list(start):
        lo, hi = space[k][0], space[k][1]
        start[k] = min(hi, max(lo, start[k]))

    log_dir = pathlib.Path("tuning_runs"); log_dir.mkdir(exist_ok=True)
    log_path = log_dir / f"{name}.jsonl"
    prev = [] if a.fresh or not log_path.exists() else [json.loads(l) for l in open(log_path) if l.strip()]
    if a.fresh and log_path.exists():
        log_path.unlink()
    if a.validate_only:
        return validate_only(a, prev, start, start_vals, base, opps, robot, arena, name, out, log_dir)
    print(f"tuning {a.mode} for {robot} in the {arena} cage: {len(opps)} scenarios x {len(seeds)} seeds x {a.secs:.0f} s, "
          f"budget {a.budget}, {a.jobs} jobs" + (f"; resuming after {len(prev)} logged candidates" if prev else ""), flush=True)
    tried, t0 = [], time.time()
    with mp.get_context("spawn").Pool(a.jobs) as pool:
        def ev(c):
            i = len(tried)
            if i < len(prev):                                   # replay the logged run (same RNG path)
                res = prev[i]["res"]
                c = prev[i]["c"]
            else:
                res = evaluate(to_params(c, base), opps, seeds, a.secs, pool=pool)
                with open(log_path, "a") as f:
                    f.write(json.dumps({"c": c, "res": res}) + "\n")
            tried.append((res["score"], c, res))
            n_new = len(tried) - len(prev)
            eta = (time.time() - t0) / n_new * (a.budget - len(tried)) / 60 if n_new > 0 else float("nan")
            if i >= len(prev) or i == len(prev) - 1:
                print(f"[{len(tried):3d}/{a.budget}] score {res['score']:6.2f}  best {max(t[0] for t in tried):6.2f}  "
                      f"~{eta:.0f} min left  {json.dumps({k: round(v, 5) for k, v in c.items()})}", flush=True)

        if a.sampler == "tpe":
            search_tpe(a, space, start, prev, tried, ev_new=lambda c: evaluate(to_params(c, base), opps, seeds, a.secs, pool=pool),
                       log_path=log_path, t0=t0)
        else:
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
        # validate the top 3 and the starting point on fresh seeds (one more seed than the search)
        top = sorted(tried, key=lambda t: -t[0])[:3]
        fresh = list(range(901, 901 + a.seeds + 1))
        print("validating the top 3 and the starting gains on fresh seeds...", flush=True)
        val = [(evaluate(to_params(c, base), opps, fresh, a.secs, pool=pool), c) for _, c, _ in top]
        start_res = evaluate(to_params(start, base), opps, fresh, a.secs, pool=pool)
    for r, c in val:
        print(f"  search {next(t[0] for t in tried if t[1] is c or t[1] == c):6.2f} -> fresh {r['score']:6.2f}  {json.dumps({k: round(v, 5) for k, v in c.items()})}")
    print(f"  starting gains on fresh seeds: {start_res['score']:.2f}")
    val.sort(key=lambda t: -t[0]["score"])
    best_res, best_c = val[0]
    best = to_params(best_c, base)
    json.dump({k: (round(v, 6) if isinstance(v, float) else v) for k, v in best.items()}, open(out, "w"), indent=1)
    print_table(start_res, "starting gains, fresh seeds")
    print_table(best_res, f"best on fresh seeds -> {out}")
    if a.profile and a.mode == "pn":
        path = pn_profile_path(robot, arena)
        path.parent.mkdir(parents=True, exist_ok=True)
        sc = {k: v for k, v in robot_scoring(robot).items() if v != DEFAULTS[k]}
        about = (f"PN + pointing gains for {robot} in the {arena} cage, from `python -m hueysim.tune` "
                 + (f"with its scoring weights {json.dumps(sc)}, " if sc else "")
                 + f"({len(tried)} candidates, {len(opps)} scenarios, fixed {json.dumps({k: v for k, v in base.items() if k not in ('mode',)})}). "
                 f"Fresh-seed score {best_res['score']:.2f} pts/min vs {start_res['score']:.2f} for the starting gains.")
        prof_out = {"_about": about, **{k: (round(best[k], 6) if isinstance(best[k], float) else best[k])
                                        for k in PN_PROFILE_KEYS if k in best}}
        for k in PN_PROFILE_KEYS:
            prof_out.setdefault(k, start_vals[k])
        json.dump(prof_out, open(path, "w"), indent=1)
        json.dump({"start": start_res, "best": best_res, "best_c": best_c}, open(log_dir / f"{name}_validation.json", "w"), indent=1)
        print(f"wrote PN profile {path}")


if __name__ == "__main__":
    main()
