"""T026: the report's numbers that no earlier script prints, recomputed from the saved results.

docs/report/system_report.tex quotes four scripts (T024, T025). The numbers below came from one-off
analyses of their saved outputs; this script reproduces each of them, in the report's order:

  1. baseline H = 0 counts (T014 run, results/t014-baseline)
  2. Table tab:hc: H_c statistics, including the share below 1.2 s
  3. Table tab:hr-diag: what makes H_r = 0, the ego speed, and which T024 switch fixes it
  4. pure pursuit on a straight path against the closed form (Section 4)
  5. pure pursuit for other drivers: what limits the plans it turns to H_r = 0 (Section 5; ~1 min)
  6. timing on the densest plan (machine-dependent)

Needs results/t014-baseline, results/t024-revised and results/t025-trackers (run the T024 and T025 scripts first).

    uv run python scripts/t026_report_numbers.py [--skip-slow]
"""

import argparse
import glob
import sys
import time
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import t024_real_data_horizons as t24  # noqa: E402
import t025_tracker_models as t25  # noqa: E402

T24 = Path("results/t024-revised/horizons.parquet")
T25 = Path("results/t025-trackers")


def stats(h):
    h = np.asarray(h)
    return (f"H=0 {np.mean(h == 0):.0%}, median {np.median(h):.2f}, mean {h.mean():.2f}, "
            f"<2.0 s {np.mean(h < 2.0):.0%}, <1.2 s {np.mean(h < 1.2):.0%}")  # fmt: skip


def baseline_counts():
    d = pd.concat([pd.read_parquet(f) for f in glob.glob("results/t014-baseline/*/offline/recorded/horizons.parquet")])
    print(f"1. T014 baseline run: {len(d)} plans, H = 0 for {(d.H_s == 0).sum()} "
          f"({np.mean(d.H_s == 0):.1%}); of these, {((d.H_s == 0) & (d.T_cap_s > 0)).sum()} have a non-empty plan "
          f"({(d.T_cap_s == 0).sum()} zero-length plans at the clips' last ticks)")


def hc_table():
    old, br = pd.read_parquet(T24), pd.read_parquet(T25 / "bracket.parquet")
    rows = {
        "baseline (PDF disks)": old["baseline"],
        "revised, foreseeable (default)": br["foreseeable, rho 0.389 (T024)|H_c"],
        "  ego tube rho 0.2": br["foreseeable, rho 0.2|H_c"],
        "  ego tube rho 0": br["foreseeable, rho 0|H_c"],
        "  lane map": old["foreseeable, lane map (eps_psi 0)|H_c"],
        "  option Y": old["foreseeable + Y (stopped yield)|H_c"],
        "  lane map and option Y (A3 does not affect H_c)": br["Y+A3+lane map, rho 0.389 (T024)|H_c"],
        "revised, physical set": old["physical|H_c"],
    }
    print("\n2. Table tab:hc")
    for name, h in rows.items():
        print(f"   {name:50s} {stats(h)}")


def hr_diagnosis():
    lim = pd.read_csv(T25 / "bracket_limits.csv")
    lim = lim[lim.variant.str.startswith("foreseeable")]
    m = lim.merge(pd.read_parquet(T24), on=["clip", "tick"])
    sp = [pd.read_parquet(c / "offline" / "ego.parquet")[["tick", "speed"]].assign(clip=c.name[:8]) for c in t24.SCENES.iterdir()]
    m = m.merge(pd.concat(sp), on=["clip", "tick"])
    fix = {"lane map": "foreseeable, lane map (eps_psi 0)|H_r", "A3": "foreseeable + A3 (neighbours keep lane)|H_r",
           "Y": "foreseeable + Y (stopped yield)|H_r", "b_e 8": "foreseeable, fallback 8 m/s2|H_r"}  # fmt: skip
    print(f"\n3. Table tab:hr-diag ({len(m)} plans with H_r = 0): share, median ego speed, share fixed by each switch")
    for kind, g in sorted(m.groupby("kind"), key=lambda kv: -len(kv[1])):
        cells = ", ".join(f"{n} {np.mean(g[c] > 0):.0%}" for n, c in fix.items())
        print(f"   {kind:48s} {len(g) / len(m):4.0%}  {g.speed.median():5.1f} m/s  {cells}")


def pp_closed_form():
    tau = np.arange(0, 20.01, 0.1)
    plan = pd.DataFrame(dict(tau_s=tau, x=10 * tau, y=0 * tau, yaw=0 * tau, speed=10 + 0 * tau))
    a = t25.pp_tubes([plan], 2.73, k_la=1.0, L_min=3.0, L_max=25.0, e_y0=0.2, e_th0=0.0)[0][0][3]
    b = t25.pp_tubes([plan], 2.73, k_la=1.0, L_min=3.0, L_max=25.0, e_y0=0.0, e_th0=0.05)[0][0][3]
    print(f"\n4. Pure pursuit, straight path at 10 m/s, L = 10 m: offset 0.2 m overshoot {a[314]:.4f} m "
          f"(closed form {0.2 * np.exp(-np.pi):.4f}); heading 0.05 rad peak {b.max():.3f} m (closed form "
          f"{0.05 * 10 * np.exp(-np.pi / 4) * np.sin(np.pi / 4):.3f})")


def pp_others_diagnosis():
    S_pp = t25.pp_sets(0.0, dict(t25.OTHERS_PP["PP lateral T_p 1 s"], map=True))["foreseeable"]
    S_rss = t24.make_sets(0.0)["foreseeable"]
    rows = []
    for clip, meta, ego, by_tick, ref, empty in t25.load_clips():
        fp = meta["footprint"]
        for tick, plan in ref.groupby("tick"):
            obj = by_tick.get(tick, empty)
            o = obj[~t24.followers(obj, ego.loc[tick], fp)] if len(obj) else obj
            if t25.horizons(plan, t24.Scene(o, S_rss), fp)[1] == 0:
                continue
            _, hr, _, lim = t25.horizons(plan, t24.Scene(o, S_pp), fp, want_limit=True)
            if hr == 0 and lim is not None:
                r = o.iloc[lim[1]]
                rows.append(dict(cls=r.class_group, speed=np.hypot(r.vx, r.vy)))
    d = pd.DataFrame(rows)
    v = d[d.cls == "vehicle"].speed
    print(f"\n5. Pure pursuit for others (lane map, T_p 1 s): {len(d)} plans with H_r = 0 that RSS keeps above 0; "
          f"classes {d.cls.value_counts().to_dict()}; limiting vehicle stopped (<0.5 m/s) {np.mean(v < 0.5):.0%}, "
          f"0.5-3 m/s {np.mean((v >= 0.5) & (v < 3)):.0%}, >= 3 m/s {np.mean(v >= 3):.0%}")


def timing():
    clip, meta, ego, by_tick, ref, empty = next(x for x in t25.load_clips() if x[0].startswith("b4d9"))
    fp = meta["footprint"]
    tick, plan = list(ref.groupby("tick"))[150]
    obj = by_tick[tick]
    o = obj[~t24.followers(obj, ego.loc[tick], fp)]
    print(f"\n6. Timing on the densest plan ({clip[:8]}, tick {tick}, {len(o)} objects); machine-dependent:")
    for name, S in (("RSS lateral", t24.make_sets(0.05)["foreseeable"]),
                    ("pure pursuit", t25.pp_sets(0.05, dict(t25.OTHERS_PP["PP lateral T_p 1 s"], map=False))["foreseeable"])):  # fmt: skip
        a = time.perf_counter(); sc = t24.Scene(o, S); b = time.perf_counter(); t25.horizons(plan, sc, fp); c = time.perf_counter()  # noqa: E702
        print(f"   {name}: regions {1000 * (b - a):.0f} ms, horizons {1000 * (c - b):.0f} ms")
    v = o[o.class_group == "vehicle"]
    vh = np.abs(v.vx * np.cos(v.yaw) + v.vy * np.sin(v.yaw)).to_numpy()
    pp = dict(t25.OTHERS_PP["PP lateral T_p 1 s"], eps=dict(eps_p=0.3, eps_v=0.5, eps_psi=0.05), v_max=50.0, a_max=3.5)
    a = time.perf_counter(); t25.pp_lateral(vh, pp); b = time.perf_counter(); t25.pp_lateral_dense(vh, pp); c = time.perf_counter()  # noqa: E702
    print(f"   pure-pursuit bound for {len(vh)} vehicles: table {1000 * (b - a):.0f} ms, dense grid {1000 * (c - b):.0f} ms "
          "(the first implementation also recomputed the running maximum once per object: about 1.3 s)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--skip-slow", action="store_true", help="skip part 5 (about a minute)")
    args = ap.parse_args()
    baseline_counts()
    hc_table()
    hr_diagnosis()
    pp_closed_form()
    if not args.skip_slow:
        pp_others_diagnosis()
    timing()


if __name__ == "__main__":
    main()
