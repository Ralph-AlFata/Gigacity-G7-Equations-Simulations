"""T028: the ego's closed-loop tracking tube (horizon_pipeline/horizon/tube.py), on our plans.

Parts:
  gains     offline: for frozen urban speeds, the stability of each controller and the steady-state tube
            (smallest invariant set) from each disturbance at its bound.
  validate  the linear tube against the *nonlinear* kinematic bicycle (pure pursuit, steering delay and
            lag, localisation noise, actuation error), on every plan, with random admissible disturbances.
  horizon   H_c on all 1 005 plans with the tube, against the constant tubes of T024/T025.

Every number is sourced or an explicit assumption (T028 ticket). No parameter is fitted to the clips.

    uv run python scripts/t028_ego_tube.py [--parts gains validate horizon] [--out results/t028-tube]
"""

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import t024_real_data_horizons as t24  # noqa: E402
import t025_tracker_models as t25  # noqa: E402

from horizon_pipeline.horizon.tube import (  # noqa: E402
    Disturbances, PlanPath, PurePursuit, Steering, TubeModel, plan_curvature_input)

R_F = 3.790
RHO_LON = 0.2  # along-track tube: speed tracking is not modelled yet (assumption, unchanged from T024)
# Linearisation margin: the most the nonlinear bicycle exceeded the linear tube over all plans, controllers and
# disturbance sets of part "validate" (0.027 m, 0.014 rad), rounded up. Model against model, not fitted to the clips.
LIN_E, LIN_THETA = 0.03, 0.015
URBAN = np.array([1.0, 2.0, 3.0, 5.0, 8.0, 11.0, 13.9])  # m/s; 13.9 m/s = 50 km/h

# ---------------------------------------------------------------- configuration (sources: T028 ticket)
# Localisation: Reid et al. 2019 (SAE Int. J. CAV 2(3)), US local roads, passenger vehicles, Table X: lateral
# alert limit 0.29 m and heading 0.50° at integrity 1 − 1e-8/h (95 %: 0.10 m, 0.17°).
# Actuation: steering-wheel angle tracking error ≤ ~3° of a drive-by-wire loop (Simpore et al. 2026, Sensors 26(15))
# plus sensor accuracy < 1.0° (HELLA steering angle sensor), through a 13.4:1 steering ratio (Toyota Prius spec)
# and the wheelbase 2.73 m: w_a = (4° / 13.4) / 2.73 m.
W_A = math.radians(3.0 + 1.0) / 13.4 / 2.73
DIST_SETS = {
    "Reid requirement, white": Disturbances(0.29, math.radians(0.50), W_A),
    "Reid requirement, band-limited 1 s": Disturbances(0.29, math.radians(0.50), W_A, noise_time_constant_s=1.0),
    "Reid requirement, band-limited 5 s": Disturbances(0.29, math.radians(0.50), W_A, noise_time_constant_s=5.0),
    "Reid 95 %, white": Disturbances(0.10, math.radians(0.17), W_A),
}
DIST = DIST_SETS["Reid requirement, white"]
CONTROLLERS = {
    "PP k 1.0 s (Snider), Xu steering": (PurePursuit(1.0, 3.0, 25.0), Steering(0.2, 0.2)),
    "PP MIT Talos (2.24 v, 3-12 m), Talos lag": (PurePursuit(2.24, 3.0, 12.0), Steering(0.0, 0.3)),
    "PP Autoware (2.4 v, 4.35-15 m), Autoware steering": (PurePursuit(2.4, 4.35, 15.0), Steering(0.24, 0.27)),
    "PP k 0.46 s (Snider), Xu steering": (PurePursuit(0.46, 3.0, 25.0), Steering(0.2, 0.2)),
}


def models(dist=DIST):
    return {name: TubeModel(c, s, dist) for name, (c, s) in CONTROLLERS.items()}


# ---------------------------------------------------------------- part 1: offline gains
def part_gains(out):
    rows = []
    for name, m in [(f"{c} | {dn}", mm) for dn in ("Reid requirement, white", "Reid requirement, band-limited 1 s")
                    for c, mm in models(DIST_SETS[dn]).items()]:
        for r in m.gain_table(URBAN):
            e = r["e_n_e"] + r["e_n_theta"] + r["e_w_a"]
            th = r["theta_n_e"] + r["theta_n_theta"] + r["theta_w_a"]
            rows.append(dict(controller=name, v=r["v"], L=r["lookahead_m"], rho=r["spectral_radius"],
                             e_from_n_e=r["e_n_e"], e_from_n_theta=r["e_n_theta"], e_from_w_a=r["e_w_a"],
                             e_total=e, theta_total=th,
                             across_body=e + 2 * R_F * np.sin(min(th, np.pi) / 2)))  # fmt: skip
    df = pd.DataFrame(rows)
    df.to_csv(out / "gains.csv", index=False)
    print("Steady-state tube (smallest invariant set) at frozen speed; spectral radius < 1 means stable.")
    print(f"Disturbance bounds: n_e = {DIST.n_e} m, n_theta = {DIST.n_theta:.4f} rad, w_a = {DIST.w_a:.5f} 1/m")
    with pd.option_context("display.width", 220, "display.max_columns", 20):
        print(df.to_string(index=False, float_format=lambda x: f"{x:.3f}"))


# ---------------------------------------------------------------- plans on the model grid
def plan_inputs(plan, m):
    tau = plan["tau_s"].to_numpy()
    t_cap = min(tau[-1], t24.T_CAP)
    if t_cap < m.dt:
        return None
    keep = tau <= t_cap + 1e-9
    xy, yaw = plan[["x", "y"]].to_numpy()[keep], plan["yaw"].to_numpy()[keep]
    v, w_ref = plan_curvature_input(tau[keep], xy, yaw, m)
    return tau[keep], xy, np.unwrap(yaw), v, w_ref


# ---------------------------------------------------------------- part 2: nonlinear validation
def simulate(tau, xy, yaw, m, rng, n_trials, dt_sim=0.01):
    """Kinematic bicycle (no slip) following the plan with pure pursuit (goal at arc length L), the
    controller running every m.dt on measured errors, its curvature command delayed by T_d and lagged by τ;
    the plan's speed profile. Returns |lateral| and |heading| errors from the path at every model step."""
    d, ctrl, st = m.disturbances, m.controller, m.steering
    geo = PlanPath(xy, float(yaw[0]))
    sig = geo.sig + 1e-9 * np.arange(len(xy))

    def path(s):
        p = geo.point(s)
        return p[..., 0], p[..., 1], geo.heading_curvature(s)[0]

    n_ctrl = int(round(m.dt / dt_sim))
    t = np.arange(0.0, tau[-1] + 1e-9, dt_sim)
    s_ref = np.interp(t, tau, sig)
    v_t = np.diff(s_ref) / dt_sim
    # the plan starts at the measured pose, so the true pose is off by minus the localisation error n0;
    # the actuation error is a constant bias inside its bound
    ne = rng.uniform(-1, 1, n_trials) * d.n_e
    nt = rng.uniform(-1, 1, n_trials) * d.n_theta
    a_n = np.exp(-m.dt / d.noise_time_constant_s) if d.noise_time_constant_s > 0 else 0.0
    bias = rng.uniform(-1, 1, n_trials) * d.w_a
    px, py, pp = path(np.zeros(n_trials))
    px, py, th = px + np.sin(pp) * ne, py - np.cos(pp) * ne, pp - nt
    sp = np.zeros(n_trials)
    kap = np.zeros(n_trials)  # actual curvature; starts at the plan's (κ̃0 = 0 nominal)
    kap += geo.heading_curvature(np.zeros(1))[1][0]  # the plan's curvature at the start, as in the model
    nd = m.n_delay
    buf = np.repeat(kap[:, None], nd + 1, axis=1)  # commands in flight
    out_e, out_t = [], []
    cmd = kap.copy()
    for i in range(len(t) - 1):
        qx, qy, qp = path(sp)
        sp = np.maximum(sp + (px - qx) * np.cos(qp) + (py - qy) * np.sin(qp), 0.0)
        qx, qy, qp = path(sp)
        if i % n_ctrl == 0:
            lat = -(px - qx) * np.sin(qp) + (py - qy) * np.cos(qp)
            hd = np.angle(np.exp(1j * (th - qp)))
            out_e.append(np.abs(lat)); out_t.append(np.abs(hd))
            # controller on the measured pose (true pose + localisation error); the error then evolves:
            # white: a fresh value anywhere in the box; band-limited: n ← a n + (1 − a) ξ
            mx, my, mth = px - np.sin(qp) * ne, py + np.cos(qp) * ne, th + nt
            L = ctrl.lookahead(v_t[i])
            gx, gy, _ = path(sp + L)
            dx, dy = gx - mx, gy - my
            ly = -np.sin(mth) * dx + np.cos(mth) * dy
            cmd = 2 * ly / np.maximum(dx**2 + dy**2, 1e-6)
            buf = np.concatenate([buf[:, 1:], cmd[:, None]], axis=1)
            xi_e = rng.choice([-1.0, 1.0], n_trials) * d.n_e
            xi_t = rng.choice([-1.0, 1.0], n_trials) * d.n_theta
            ne, nt = a_n * ne + (1 - a_n) * xi_e, a_n * nt + (1 - a_n) * xi_t
        applied = buf[:, 0] if nd > 0 else cmd
        kap = kap + (applied + bias - kap) * (1 - np.exp(-dt_sim / st.lag_s))
        w = v_t[i] * kap
        thm = th + 0.5 * w * dt_sim
        px, py, th = px + v_t[i] * np.cos(thm) * dt_sim, py + v_t[i] * np.sin(thm) * dt_sim, th + w * dt_sim
    return np.array(out_e).T, np.array(out_t).T


def part_validate(out, n_trials=20, max_plans=None):
    rng = np.random.default_rng(0)
    rows = []
    stable_models = {k: v for k, v in models().items() if "0.46" not in k}
    m_bl = models(DIST_SETS["Reid requirement, band-limited 1 s"])["PP k 1.0 s (Snider), Xu steering"]
    stable_models["PP k 1.0 s (Snider), Xu steering, band-limited 1 s"] = m_bl
    for clip, meta, ego, by_tick, ref, empty in t25.load_clips():
        ticks = list(ref.groupby("tick"))[: max_plans or None]
        for tick, plan in ticks:
            for name, m in stable_models.items():
                pin = plan_inputs(plan, m)
                if pin is None:
                    continue
                tau, xy, yaw, v, w_ref = pin
                tb = m.tube(v, w_ref)
                e_sim, t_sim = simulate(tau, xy, yaw, m, rng, n_trials)
                K = min(e_sim.shape[1], len(tb["e_bound"]))
                ex = (e_sim[:, :K] - tb["e_bound"][None, :K]).max()
                tx = (t_sim[:, :K] - tb["theta_bound"][None, :K]).max()
                rows.append(dict(controller=name, clip=clip[:8], tick=tick, e_excess=ex, theta_excess=tx,
                                 e_bound_max=tb["e_bound"][:K].max(), e_sim_max=e_sim[:, :K].max(),
                                 v_max=v.max() if len(v) else 0.0))  # fmt: skip
        print(f"  {clip[:8]} validated", flush=True)
    df = pd.DataFrame(rows)
    df.to_parquet(out / "validation.parquet", index=False)
    print(f"\nNonlinear simulation ({n_trials} random admissible disturbance sets per plan) against the tube:")
    for name, g in df.groupby("controller", sort=False):
        urban = g[g.v_max <= 14.0]
        print(f"  {name}: plans {len(g)} (urban {len(urban)}); simulated lateral error above the bound on "
              f"{np.mean(g.e_excess > 1e-3):.1%} of plans (urban {np.mean(urban.e_excess > 1e-3):.1%}), "
              f"largest excess {g.e_excess.max():.3f} m; heading above bound {np.mean(g.theta_excess > 1e-4):.1%}; "
              f"median tube/simulated peak {np.median(g.e_bound_max / np.maximum(g.e_sim_max, 1e-6)):.1f}")


# ---------------------------------------------------------------- part 3: H_c with the tube
def hc_with_inflation(plan, scene, fp, da, db):
    """H_c on the 0.05 s grid with a per-step inflation of the footprint (along da[k], across db[k])."""
    tau_p, xy_p, yaw_p = plan["tau_s"].to_numpy(), plan[["x", "y"]].to_numpy(), plan["yaw"].to_numpy()
    t_cap = min(tau_p[-1], t24.T_CAP)
    grid = np.arange(0, t_cap + t24.G / 2, t24.G)
    if scene.n == 0:
        return t_cap, True
    xy = np.c_[np.interp(grid, tau_p, xy_p[:, 0]), np.interp(grid, tau_p, xy_p[:, 1])]
    yaw = np.interp(grid, tau_p, yaw_p)
    cx = 0.5 * (fp["x_min"] + fp["x_max"])
    a0, b0 = 0.5 * (fp["x_max"] - fp["x_min"]), fp["y_max"]
    k = np.minimum(np.rint(grid / t24.G).astype(int), len(da) - 1)
    hit = scene.hit(xy + cx * np.c_[np.cos(yaw), np.sin(yaw)], yaw, grid, a0 + da[k], b0 + db[k]).any(axis=0)
    if hit.any():
        j = int(np.argmax(hit))
        return (grid[j - 1] if j > 0 else 0.0), False
    return t_cap, True


def part_horizon(out):
    sets = t24.make_sets(0.05)
    ms = dict(models())
    for dn, dist in DIST_SETS.items():
        if dn != "Reid requirement, white":
            ms[f"PP k 1.0 s (Snider), Xu steering | {dn}"] = models(dist)["PP k 1.0 s (Snider), Xu steering"]
    rows, cost = [], {n: [] for n in ms}
    for clip, meta, ego, by_tick, ref, empty in t25.load_clips():
        fp = meta["footprint"]
        for tick, plan in ref.groupby("tick"):
            obj = by_tick.get(tick, empty)
            fol = t24.followers(obj, ego.loc[tick], fp) if len(obj) else np.zeros(0, bool)
            sc = t24.Scene(obj[~fol], sets["foreseeable"])
            row = {"clip": clip[:8], "tick": tick, "v_max": float(plan["speed"].max())}
            for rho in (0.389, 0.0):
                row[f"constant rho {rho}"] = hc_with_inflation(plan, sc, fp, np.full(200, rho), np.full(200, rho))[0]
            for name, m in ms.items():
                pin = plan_inputs(plan, m)
                if pin is None:
                    row[name] = 0.0
                    continue
                t0 = time.perf_counter()
                tb = m.tube(pin[3], pin[4])
                cost[name].append(time.perf_counter() - t0)
                rot = 2 * R_F * np.sin(np.minimum(tb["theta_bound"] + LIN_THETA, np.pi) / 2)
                lat = np.where(np.isfinite(tb["e_bound"]), tb["e_bound"] + LIN_E, 1e6)
                row[name] = hc_with_inflation(plan, sc, fp, RHO_LON + rot, lat + rot)[0]
                row[f"{name}|across_max"] = float((lat + rot).max())
            rows.append(row)
        print(f"  {clip[:8]} done", flush=True)
    df = pd.DataFrame(rows)
    df.to_parquet(out / "horizons.parquet", index=False)
    names = ["constant rho 0.389", "constant rho 0.0", *ms]
    print("\nH_c [s] on all 1 005 plans (foreseeable set), ego tube by variant:")
    for sub, lab in ((df, "all plans"), (df[df.v_max <= 13.9], "urban plans (v <= 50 km/h)")):
        print(f"  {lab} ({len(sub)}):")
        for n in names:
            h = sub[n].to_numpy()
            extra = ""
            if f"{n}|across_max" in sub:
                extra = f", sideways tube max p50 {sub[f'{n}|across_max'].median():.2f} m"
            print(f"    {n:88s} H_c=0 {np.mean(h == 0):4.0%}  median {np.median(h):.2f}  mean {h.mean():.2f}"
                  f"  <2 s {np.mean(h < 2):.0%}  <1.2 s {np.mean(h < 1.2):.0%}{extra}")
    for n, c in cost.items():
        print(f"  tube computation, {n}: {1000 * np.median(c):.2f} ms per plan (median, {len(c)} plans)")


# ---------------------------------------------------------------- part 4: the H_c table with the default tube
def part_variants(out):
    """The assumption variants of the H_c table (T024), now with the default derived tube."""
    m = models()["PP k 1.0 s (Snider), Xu steering"]
    variants = {"foreseeable (default)": (0.05, "foreseeable", False), "lane map": (0.0, "foreseeable", False),
                "option Y": (0.05, "foreseeable", True), "lane map and option Y": (0.0, "foreseeable", True),
                "physical set": (0.05, "physical", False)}  # fmt: skip
    sets = {e: t24.make_sets(e) for e in (0.05, 0.0)}
    rows = []
    for clip, meta, ego, by_tick, ref, empty in t25.load_clips():
        fp = meta["footprint"]
        for tick, plan in ref.groupby("tick"):
            obj = by_tick.get(tick, empty)
            fol = t24.followers(obj, ego.loc[tick], fp) if len(obj) else np.zeros(0, bool)
            pin = plan_inputs(plan, m)
            if pin is None:
                da = db = np.full(200, 1e6)
            else:
                tb = m.tube(pin[3], pin[4])
                rot = 2 * R_F * np.sin(np.minimum(tb["theta_bound"] + LIN_THETA, np.pi) / 2)
                da, db = RHO_LON + rot, tb["e_bound"] + LIN_E + rot
            row = {"clip": clip[:8], "tick": tick, "v_max": float(plan["speed"].max())}
            for name, (eps, sname, yld) in variants.items():
                sc = t24.Scene(obj[~fol], sets[eps][sname], yield_stopped=yld)
                row[name] = hc_with_inflation(plan, sc, fp, da, db)[0]
            rows.append(row)
        print(f"  {clip[:8]} done", flush=True)
    df = pd.DataFrame(rows)
    df.to_parquet(out / "variants.parquet", index=False)
    print("\nH_c [s] with the default tube (PP k 1.0 s, Xu steering, white noise at Reid's bounds):")
    for n in variants:
        h = df[n].to_numpy()
        print(f"  {n:28s} H_c=0 {np.mean(h == 0):4.0%}  median {np.median(h):.2f}  mean {h.mean():.2f}"
              f"  <2 s {np.mean(h < 2):.0%}  <1.2 s {np.mean(h < 1.2):.0%}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts", nargs="*", default=["gains", "validate", "horizon", "variants"])
    ap.add_argument("--out", type=Path, default=Path("results/t028-tube"))
    ap.add_argument("--max-plans", type=int, default=None, help="validate: plans per clip (default all)")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if "gains" in args.parts:
        print("== gains (offline)"); part_gains(args.out)
    if "validate" in args.parts:
        print("\n== validate against the nonlinear bicycle"); part_validate(args.out, max_plans=args.max_plans)
    if "horizon" in args.parts:
        print("\n== H_c with the tube"); part_horizon(args.out)
    if "variants" in args.parts:
        print("\n== H_c table with the default tube"); part_variants(args.out)


if __name__ == "__main__":
    main()
