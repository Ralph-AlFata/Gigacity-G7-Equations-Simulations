"""T024: the revised horizons on the real clips (recorded stand-in, offline), against the baseline.

A prototype of the derivation in docs/derivation/horizon_derivation.tex, vectorised with numpy; not
the pipeline's solver (that is a follow-up ticket). For every plan (tick) of every clip:
- baseline H (the PDF equations, horizon_pipeline/horizon/solver.py, repository config);
- revised H_c and H_r (Sections 3-5 of the document) for several variants of the assumptions.

Known objects at t: in_scene and with a velocity (T014's default). No parameter is fitted to the data:
every value is the document's Table 3.

    uv run python scripts/t024_real_data_horizons.py [--out results/t024-revised]
"""

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from horizon_pipeline.horizon.config import load_config
from horizon_pipeline.horizon.solver import Objects, Plan, ego_radius, solve
from horizon_pipeline.reference.format import read_reference

SCENES, REFS = Path("data/scene"), Path("data/reference")
DT = 0.01  # integration step of the object envelopes (s)
G = 0.05  # grid of H_c and of the fallback check (s)
S_STEP = 0.1  # grid of the switch time s for H_r (s)
T_CAP = 6.4
T_MAX = 16.0  # envelopes must cover the plan plus the longest fallback
RHO_P, E_THETA, B_E = 0.2, 0.05, 4.0
INFERENCE_S = 2.0


# Re-export the historical names. T025 replaces vehicle_envelopes while experimenting
# with tracker models, so retain its explicit injection at the prototype boundary.
from horizon_pipeline.horizon.occupancy import (
    Occupancy, bosetti, followers, integ, make_sets, rot_dims, vehicle_envelopes,
)


class Scene(Occupancy):
    def __init__(self, obj, S, yield_stopped=False):
        super().__init__(obj, S, yield_stopped, envelope_builder=vehicle_envelopes)


# ---------------------------------------------------------------- horizons for one plan
def horizons(plan, scene, fp, rho, lane_keep_in_fallback=False, brake=B_E):
    tau_p, xy_p = plan["tau_s"].to_numpy(), plan[["x", "y"]].to_numpy()
    yaw_p, v_p = plan["yaw"].to_numpy(), plan["speed"].to_numpy()
    cx = 0.5 * (fp["x_min"] + fp["x_max"])
    a_e, b_e = 0.5 * (fp["x_max"] - fp["x_min"]) + rho, fp["y_max"] + rho

    def ego_at(xy, yaw):
        return xy + cx * np.c_[np.cos(yaw), np.sin(yaw)], yaw

    t_cap = min(tau_p[-1], T_CAP)
    grid = np.arange(0, t_cap + G / 2, G)
    xy = np.c_[np.interp(grid, tau_p, xy_p[:, 0]), np.interp(grid, tau_p, xy_p[:, 1])]
    yaw = np.interp(grid, tau_p, yaw_p)
    if scene.n == 0:
        return t_cap, t_cap, True
    hit = scene.hit(*ego_at(xy, yaw), grid, a_e, b_e).any(axis=0)
    if hit.any():
        j = int(np.argmax(hit))
        H_c, capped = (grid[j - 1] if j > 0 else 0.0), False
    else:
        H_c, capped = t_cap, True
    # H_r: fallback F_s = plan until s, then braking at B_E along the plan's path (arc length σ)
    seg = np.linalg.norm(np.diff(xy_p, axis=0), axis=1)
    sigma = np.concatenate([[0], np.cumsum(seg)]) + 1e-9 * np.arange(len(tau_p))
    H_r = 0.0
    for s in np.arange(0, H_c + 1e-9, S_STEP):
        v_s = float(np.interp(s, tau_p, v_p))
        t_stop = v_s / brake
        tf = s + np.arange(G, t_stop + G / 2, G)
        if len(tf):
            sf = float(np.interp(s, tau_p, sigma)) + v_s * (tf - s) - 0.5 * brake * (tf - s) ** 2
            beyond = np.maximum(sf - sigma[-1], 0)
            fx = np.interp(sf, sigma, xy_p[:, 0]) + beyond * np.cos(yaw_p[-1])
            fy = np.interp(sf, sigma, xy_p[:, 1]) + beyond * np.sin(yaw_p[-1])
            fyaw = np.interp(sf, sigma, yaw_p)
            if scene.hit(*ego_at(np.c_[fx, fy], fyaw), tf, a_e, b_e, lane_keep=lane_keep_in_fallback).any():
                break
        H_r = round(s, 2)
    else:
        H_r = H_c
    return H_c, min(H_r, H_c), capped




VARIANTS = {
    "foreseeable (default)": dict(set="foreseeable", eps_psi=0.05),
    "physical": dict(set="physical", eps_psi=0.05),
    "foreseeable, eps_psi 0.02": dict(set="foreseeable", eps_psi=0.02),
    "foreseeable, lane map (eps_psi 0)": dict(set="foreseeable", eps_psi=0.0),
    "foreseeable + Y (stopped yield)": dict(set="foreseeable", eps_psi=0.05, yield_stopped=True),
    "foreseeable + A3 (neighbours keep lane)": dict(set="foreseeable", eps_psi=0.05, a3=True),
    "foreseeable + Y + A3 + lane map": dict(set="foreseeable", eps_psi=0.0, yield_stopped=True, a3=True),
    "foreseeable, without A2": dict(set="foreseeable", eps_psi=0.05, a2=False),
    "foreseeable, fallback 6 m/s2": dict(set="foreseeable", eps_psi=0.05, b_e=6.0),
    "foreseeable, fallback 8 m/s2": dict(set="foreseeable", eps_psi=0.05, b_e=8.0),
}


def stats(h, capped=None):
    h = np.asarray(h)
    out = {"H=0": np.mean(h == 0), "median": np.median(h), "mean": h.mean(), "p10": np.percentile(h, 10),
           "p90": np.percentile(h, 90), f"<{INFERENCE_S:g} s": np.mean(h < INFERENCE_S)}
    if capped is not None:
        out["capped"] = np.mean(capped)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("results/t024-revised"))
    ap.add_argument("--variants", nargs="*", default=list(VARIANTS))
    args = ap.parse_args()
    cfg = load_config()
    rho = RHO_P + 2 * 3.790 * np.sin(E_THETA / 2)
    clips = sorted(p.name for p in SCENES.iterdir() if (REFS / p.name / "offline" / "recorded" / "reference.parquet").is_file())
    rows = []
    for clip in clips:
        sd = SCENES / clip / "offline"
        fp = json.loads((sd / "meta.json").read_text())["ego"]["footprint"]
        r_veh = ego_radius(fp)
        ego = pd.read_parquet(sd / "ego.parquet").set_index("tick")
        objects = pd.read_parquet(sd / "objects.parquet")
        objects = objects[objects["in_scene"].fillna(False).astype(bool) & objects[["vx", "vy"]].notna().all(axis=1)]
        by_tick = dict(tuple(objects.groupby("tick")))
        ref, _ = read_reference(REFS / clip / "offline" / "recorded")
        sets = {v: make_sets(VARIANTS[v]["eps_psi"]) for v in args.variants}
        for tick, plan in ref.groupby("tick"):
            obj = by_tick.get(tick, objects.iloc[:0])
            base = solve(Plan.from_rows(plan), Objects.from_rows(obj), r_veh, cfg)
            row = {"clip": clip[:8], "tick": tick, "n_objects": len(obj), "baseline": base.H_s, "baseline_capped": base.capped}
            fol = followers(obj, ego.loc[tick], fp) if len(obj) else np.zeros(0, bool)
            for name in args.variants:
                v = VARIANTS[name]
                o = obj[~fol] if v.get("a2", True) else obj
                sc = Scene(o, sets[name][v["set"]], yield_stopped=v.get("yield_stopped", False))
                hc, hr, cap = horizons(plan, sc, fp, rho, lane_keep_in_fallback=v.get("a3", False), brake=v.get("b_e", B_E))
                row[f"{name}|H_c"], row[f"{name}|H_r"], row[f"{name}|capped"] = hc, hr, cap
            rows.append(row)
        print(f"{clip[:8]}: {len(ref['tick'].unique())} plans done", flush=True)
    df = pd.DataFrame(rows)
    args.out.mkdir(parents=True, exist_ok=True)
    df.to_parquet(args.out / "horizons.parquet", index=False)

    print(f"\n{len(df)} plans (5 clips, offline, recorded stand-in); H in s; share below the {INFERENCE_S:g} s inference time")
    table = {"baseline (PDF)": stats(df["baseline"], df["baseline_capped"])}
    for name in args.variants:
        table[f"{name}: H_c"] = stats(df[f"{name}|H_c"], df[f"{name}|capped"])
        table[f"{name}: H_r"] = stats(df[f"{name}|H_r"])
    t = pd.DataFrame(table).T
    with pd.option_context("display.width", 200, "display.max_columns", 20):
        print(t.to_string(float_format=lambda x: f"{x:.2f}"))
    sp = []
    for clip in clips:
        e = pd.read_parquet(SCENES / clip / "offline" / "ego.parquet")[["tick", "speed"]]
        sp.append(e.assign(clip=clip[:8]))
    df = df.merge(pd.concat(sp), on=["clip", "tick"], how="left")
    band = pd.cut(df["speed"].fillna(0), [-1, 2, 8, 15, 40], labels=["<2", "2-8", "8-15", ">15"])
    print("\nH_r by ego speed band [m/s]: median (share 0)")
    cols = [n for n in ("foreseeable (default)", "foreseeable, fallback 8 m/s2", "foreseeable + Y + A3 + lane map") if n in args.variants]
    print(pd.DataFrame({n: df.groupby(band, observed=True)[f"{n}|H_r"].agg(lambda x: f"{x.median():.2f} ({np.mean(x == 0):.0%})")
                        for n in cols}).to_string())
    d = "foreseeable (default)"
    if d in args.variants:
        hc, b = df[f"{d}|H_c"], df["baseline"]
        print(f"\nper plan, H_c against baseline: longer {np.mean(hc > b + 1e-9):.0%}, equal {np.mean(np.isclose(hc, b)):.0%}, "
              f"shorter {np.mean(hc < b - 1e-9):.0%}; baseline H=0 plans: {int((b == 0).sum())}, their median H_c "
              f"{hc[b == 0].median():.2f} s, still 0: {np.mean(hc[b == 0] == 0):.0%}")
    print("\nby clip, median H (baseline | foreseeable H_c | foreseeable H_r):")
    d = "foreseeable (default)"
    if d in args.variants:
        print(df.groupby("clip")[["baseline", f"{d}|H_c", f"{d}|H_r"]].median().to_string(float_format=lambda x: f"{x:.2f}"))


if __name__ == "__main__":
    main()
