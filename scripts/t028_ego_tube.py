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
# Linearisation margin, multiplicative: driven by the disturbance that attains the linear bound (part "worst"), the
# nonlinear bicycle reached at most 1.187 x the lateral bound and 1.340 x the heading bound over all plans and
# controllers (urban plans: 1.146 and 1.340). Rounded up. Measured on the model, not fitted to the clips, and not a
# proof: the nonlinear worst case could be larger still.
LIN_E, LIN_THETA = 1.20, 1.35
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
def simulate(tau, xy, yaw, m, seq, dt_sim=0.01):
    """Kinematic bicycle (no slip) following the plan with pure pursuit (goal at arc length L), the
    controller running every m.dt on measured errors, its curvature command delayed by T_d and lagged by T_a,
    at the plan's speed. The unknowns are given explicitly, one row per trajectory (`seq`):
      e0, th0, k0  true initial lateral, heading and curvature errors (the plan starts at the *measured* pose,
                   so the localisation error at the start is −e0, −th0);
      xi_e, xi_t   per control step, the localisation error (white) or its filter input (band-limited);
      wa           per control step, the actuation error.
    Returns the signed lateral and heading errors from the path at every control step (rows: trajectories)."""
    d, ctrl, st = m.disturbances, m.controller, m.steering
    geo = PlanPath(xy, float(yaw[0]))

    def path(s):
        p = geo.point(s)
        return p[..., 0], p[..., 1], geo.heading_curvature(s)[0]

    n_ctrl = int(round(m.dt / dt_sim))
    t = np.arange(0.0, tau[-1] + 1e-9, dt_sim)
    s_ref = np.interp(t, tau, geo.sig + 1e-9 * np.arange(len(xy)))
    v_t = np.diff(s_ref) / dt_sim
    e0, th0, k0 = seq["e0"], seq["th0"], seq["k0"]
    n_tr = len(e0)
    a_n = np.exp(-m.dt / d.noise_time_constant_s) if d.noise_time_constant_s > 0 else 0.0
    banded = d.noise_time_constant_s > 0
    ne, nt = -e0.copy(), -th0.copy()  # localisation error at the start (band-limited: the noise state)
    px, py, pp = path(np.zeros(n_tr))
    px, py, th = px - np.sin(pp) * e0, py + np.cos(pp) * e0, pp + th0
    sp = np.zeros(n_tr)
    kap = np.full(n_tr, geo.heading_curvature(np.zeros(1))[1][0]) + k0
    nd = m.n_delay
    buf = np.repeat(kap[:, None], nd + 1, axis=1)  # commands in flight: steady tracking before receipt
    out_e, out_t = [], []
    cmd = kap.copy()
    wa = np.zeros(n_tr)
    for i in range(len(t) - 1):
        qx, qy, qp = path(sp)
        sp = np.maximum(sp + (px - qx) * np.cos(qp) + (py - qy) * np.sin(qp), 0.0)
        qx, qy, qp = path(sp)
        if i % n_ctrl == 0:
            k = i // n_ctrl
            lat = -(px - qx) * np.sin(qp) + (py - qy) * np.cos(qp)
            out_e.append(lat); out_t.append(np.angle(np.exp(1j * (th - qp))))
            if k >= seq["xi_e"].shape[1]:
                break
            if not banded:  # white: this step's error is the input itself
                ne, nt = seq["xi_e"][:, k], seq["xi_t"][:, k]
            mx, my, mth = px - np.sin(qp) * ne, py + np.cos(qp) * ne, th + nt  # measured = true + error
            L = ctrl.lookahead(v_t[i])
            gx, gy, _ = path(sp + L)
            dx, dy = gx - mx, gy - my
            ly = -np.sin(mth) * dx + np.cos(mth) * dy
            cmd = 2 * ly / np.maximum(dx**2 + dy**2, 1e-6)
            buf = np.concatenate([buf[:, 1:], cmd[:, None]], axis=1)
            wa = seq["wa"][:, k]
            if banded:
                ne = a_n * ne + (1 - a_n) * seq["xi_e"][:, k]
                nt = a_n * nt + (1 - a_n) * seq["xi_t"][:, k]
        applied = buf[:, 0] if nd > 0 else cmd
        kap = kap + (applied + wa - kap) * (1 - np.exp(-dt_sim / st.lag_s))
        w = v_t[i] * kap
        thm = th + 0.5 * w * dt_sim
        px, py, th = px + v_t[i] * np.cos(thm) * dt_sim, py + v_t[i] * np.sin(thm) * dt_sim, th + w * dt_sim
    if len(out_e) <= seq["xi_e"].shape[1]:  # the state after the last step
        qx, qy, qp = path(sp)
        sp = np.maximum(sp + (px - qx) * np.cos(qp) + (py - qy) * np.sin(qp), 0.0)
        qx, qy, qp = path(sp)
        out_e.append(-(px - qx) * np.sin(qp) + (py - qy) * np.cos(qp))
        out_t.append(np.angle(np.exp(1j * (th - qp))))
    return np.array(out_e).T, np.array(out_t).T


def random_sequences(m, K, n_trials, rng):
    d = m.disturbances
    pm = lambda shape: rng.choice([-1.0, 1.0], shape)  # noqa: E731
    return {"e0": rng.uniform(-1, 1, n_trials) * d.n_e, "th0": rng.uniform(-1, 1, n_trials) * d.n_theta,
            "k0": rng.uniform(-1, 1, n_trials) * d.w_a, "xi_e": pm((n_trials, K)) * d.n_e,
            "xi_t": pm((n_trials, K)) * d.n_theta, "wa": np.repeat(rng.uniform(-1, 1, (n_trials, 1)) * d.w_a, K, 1)}


def worst_sequences(m, tb, K):
    """The disturbance that attains the bound (Theorem 5.2): for e at the step where its bound peaks, and for
    e_θ at its own peak, each unknown at its bound with the sign of its generator (times the nominal's sign)."""
    d = m.disturbances
    rows = []
    for out, key in ((0, "e"), (1, "theta")):
        b = tb[f"{key}_bound"][1:K + 1]
        k_star = int(np.argmax(b)) + 1
        g = tb["generators"][k_star][out]
        sgn = np.sign(tb[f"{key}_nominal"][k_star]) or 1.0
        z = sgn * np.where(g >= 0, 1.0, -1.0)
        steps = (len(z) - 3) // 3
        xi_e, xi_t, wa = np.zeros(K), np.zeros(K), np.zeros(K)
        xi_e[:steps], xi_t[:steps], wa[:steps] = z[3::3] * d.n_e, z[4::3] * d.n_theta, z[5::3] * d.w_a
        rows.append(dict(e0=z[0] * d.n_e, th0=z[1] * d.n_theta, k0=z[2] * d.w_a, xi_e=xi_e, xi_t=xi_t, wa=wa,
                         k_star=k_star))
    seq = {k: np.array([r[k] for r in rows]) for k in ("e0", "th0", "k0", "xi_e", "xi_t", "wa")}
    return seq, [r["k_star"] for r in rows]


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
                e_sim, t_sim = simulate(tau, xy, yaw, m, random_sequences(m, len(v), n_trials, rng))
                e_sim, t_sim = np.abs(e_sim), np.abs(t_sim)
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


def part_worst(out):
    """The linearisation margin from the attaining (worst-case) disturbance of every plan, not random draws."""
    rows = []
    cfgs = {k: v for k, v in models().items() if "0.46" not in k}
    cfgs["PP k 1.0 s (Snider), Xu steering, band-limited 1 s"] = models(DIST_SETS["Reid requirement, band-limited 1 s"])[
        "PP k 1.0 s (Snider), Xu steering"]
    for clip, meta, ego, by_tick, ref, empty in t25.load_clips():
        for tick, plan in ref.groupby("tick"):
            for name, m in cfgs.items():
                pin = plan_inputs(plan, m)
                if pin is None or len(pin[3]) < 2:
                    continue
                tau, xy, yaw, v, w_ref = pin
                tb = m.tube(v, w_ref, keep_generators=True)
                seq, (ke, kt) = worst_sequences(m, tb, len(v))
                e_sim, t_sim = simulate(tau, xy, yaw, m, seq)
                if e_sim.shape[1] <= max(ke, kt):
                    continue
                rows.append(dict(controller=name, clip=clip[:8], tick=tick,
                                 e_bound=tb["e_bound"][ke], e_sim=abs(e_sim[0, ke]),
                                 theta_bound=tb["theta_bound"][kt], theta_sim=abs(t_sim[1, kt])))
        print(f"  {clip[:8]} worst case done", flush=True)
    df = pd.DataFrame(rows)
    df["e_excess"], df["theta_excess"] = df.e_sim - df.e_bound, df.theta_sim - df.theta_bound
    df.to_parquet(out / "worst.parquet", index=False)
    print("\nNonlinear bicycle driven by the attaining (worst-case) disturbance of each plan, at the bound's peak:")
    for name, g in df.groupby("controller", sort=False):
        print(f"  {name}: {len(g)} plans; lateral excess max {g.e_excess.max():.4f} m (p99 {np.percentile(g.e_excess, 99):.4f}),"
              f" ratio sim/bound p50 {np.median(g.e_sim / g.e_bound):.3f}; heading excess max {g.theta_excess.max():.4f} rad"
              f" (p99 {np.percentile(g.theta_excess, 99):.4f})")
    print(f"  overall: lateral excess max {df.e_excess.max():.4f} m, heading excess max {df.theta_excess.max():.4f} rad")


def part_facts(out):
    """Numbers quoted in report Section 5 that come from the data or from the saved validation."""
    rows = []
    for c in sorted(t24.SCENES.iterdir()):
        e = pd.read_parquet(c / "offline" / "ego.parquet")
        xy, yaw = e[["x", "y"]].to_numpy(), np.unwrap(e["yaw"].to_numpy())
        d = np.diff(xy, axis=0)
        moving = np.linalg.norm(d, axis=1) > 0.3  # above 3 m/s over a 0.1 s step
        bias = np.degrees(np.angle(np.exp(1j * (0.5 * (yaw[1:] + yaw[:-1]) - np.arctan2(d[:, 1], d[:, 0])))))[moving]
        if len(bias):
            rows.append(dict(clip=c.name[:8], n=len(bias), median=np.median(bias), p95_abs=np.percentile(np.abs(bias), 95)))
    b = pd.DataFrame(rows)
    print("Recorded yaw minus direction of travel (deg), ego moving > 3 m/s:")
    print(b.to_string(index=False, float_format=lambda x: f"{x:.2f}"))
    print(f"  |median| <= {b['median'].abs().max():.2f} deg; p95 of |difference| up to {b.p95_abs.max():.2f} deg")
    v = pd.read_parquet(out / "validation.parquet")
    print("\nRandom-disturbance validation (part validate), per configuration:")
    for name, g in v.groupby("controller", sort=False):
        print(f"  {name}: lateral excess max {g.e_excess.max():.4f} m, heading excess max {g.theta_excess.max():.4f} rad,"
              f" tube / simulated peak: min {np.min(g.e_bound_max / np.maximum(g.e_sim_max, 1e-9)):.2f},"
              f" median {np.median(g.e_bound_max / np.maximum(g.e_sim_max, 1e-9)):.1f}")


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
                rot = 2 * R_F * np.sin(np.minimum(tb["theta_bound"] * LIN_THETA, np.pi) / 2)
                lat = np.where(np.isfinite(tb["e_bound"]), tb["e_bound"] * LIN_E, 1e6)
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
                rot = 2 * R_F * np.sin(np.minimum(tb["theta_bound"] * LIN_THETA, np.pi) / 2)
                da, db = RHO_LON + rot, tb["e_bound"] * LIN_E + rot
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
    ap.add_argument("--parts", nargs="*", default=["gains", "validate", "worst", "horizon", "variants", "facts"])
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
    if "worst" in args.parts:
        print("\n== worst-case disturbance through the nonlinear bicycle"); part_worst(args.out)
    if "facts" in args.parts:
        print("\n== facts quoted in the report"); part_facts(args.out)


if __name__ == "__main__":
    main()
