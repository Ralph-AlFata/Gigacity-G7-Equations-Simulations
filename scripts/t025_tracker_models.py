"""T025: tracker (pure-pursuit) models, for the ego's tube and for other vehicles, on the real clips.

A spike prototype on top of scripts/t024_real_data_horizons.py (T024): it reuses that script's object
envelopes, box geometry and horizon search. Three parts:

  bracket  How much can any ego tube buy? Revised H_c / H_r with the tube ρ ∈ {0.389, 0.2, 0}; the
           baseline with its linear allowance ρ0 + q̄τ replaced by a constant one; and, for the plans with
           H_r = 0, which object makes the fallback fail.
  ego      (a) The ego follows the plan with pure pursuit (kinematic bicycle, steering delay, steering
           limit). Its tube is simulated per plan from worst-case initial errors, then used for H.
  others   (b) Other vehicles track their lane with pure pursuit, instead of the RSS lateral response
           (Proposition 3's sideways term), with and without a lane map; and scene E1.

No parameter is fitted to the clips: every value is sourced or an explicit assumption, swept.

    uv run python scripts/t025_tracker_models.py [--parts bracket ego others] [--out results/t025-trackers]
"""

import argparse
import copy
import json
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import t024_real_data_horizons as t24  # noqa: E402

from horizon_pipeline.horizon.config import load_config  # noqa: E402
from horizon_pipeline.horizon.solver import Objects, Plan, ego_radius, solve  # noqa: E402
from horizon_pipeline.reference.format import read_reference  # noqa: E402

R_F = 3.790  # farthest footprint point from the rear axle (m)
RHO_P, E_THETA, E_V = 0.2, 0.05, 0.3  # current config: ρ0, ē_θ, ē_v
RHO = RHO_P + 2 * R_F * np.sin(E_THETA / 2)  # Lemma 1: 0.389 m
KAPPA_MAX = 0.2  # curvature limit (1/m), the document's assumption (5 m radius)


# ================================================================ data
def load_clips():
    clips = sorted(p.name for p in t24.SCENES.iterdir()
                   if (t24.REFS / p.name / "offline" / "recorded" / "reference.parquet").is_file())  # fmt: skip
    for clip in clips:
        sd = t24.SCENES / clip / "offline"
        meta = json.loads((sd / "meta.json").read_text())["ego"]
        ego = pd.read_parquet(sd / "ego.parquet").set_index("tick")
        objects = pd.read_parquet(sd / "objects.parquet")
        objects = objects[objects["in_scene"].fillna(False).astype(bool) & objects[["vx", "vy"]].notna().all(axis=1)]
        ref, _ = read_reference(t24.REFS / clip / "offline" / "recorded")
        yield clip, meta, ego, dict(tuple(objects.groupby("tick"))), ref, objects.iloc[:0]


# ================================================================ horizons with a general ego tube
def first_hit(scene, xy, yaw, tau, a_e, b_e, cx, lane_keep=False):
    """Index of the object hit earliest along the poses, or None."""
    h = scene.hit(xy + cx * np.c_[np.cos(yaw), np.sin(yaw)], yaw, tau, a_e, b_e, lane_keep=lane_keep)
    cols = np.flatnonzero(h.any(axis=0))
    return None if len(cols) == 0 else int(np.argmax(h[:, cols[0]]))


def horizons(plan, scene, fp, tube=None, rho=RHO, lane_keep=False, brake=t24.B_E, want_limit=False, relevance=True):
    """t24.horizons with a general ego region: `tube(σ) -> (da, db)` inflates the footprint along and across
    the plan's heading at arc length σ; without it, by the constant ρ. Returns H_c, H_r, capped, limit;
    `limit` = (reason, object index) for H_r = 0 when `want_limit`."""
    tau_p, xy_p = plan["tau_s"].to_numpy(), plan[["x", "y"]].to_numpy()
    yaw_p, v_p = plan["yaw"].to_numpy(), plan["speed"].to_numpy()
    cx = 0.5 * (fp["x_min"] + fp["x_max"])
    a0, b0 = 0.5 * (fp["x_max"] - fp["x_min"]), fp["y_max"]
    seg = np.linalg.norm(np.diff(xy_p, axis=0), axis=1)
    sigma = np.concatenate([[0], np.cumsum(seg)]) + 1e-9 * np.arange(len(tau_p))

    def dims(sig):
        if tube is None:
            return a0 + rho, b0 + rho
        da, db = tube(sig)
        return a0 + da, b0 + db

    def hits(xy, yaw, tau, sig, keep=False):
        a_e, b_e = dims(sig)
        return scene.hit(xy + cx * np.c_[np.cos(yaw), np.sin(yaw)], yaw, tau, a_e, b_e, lane_keep=keep)

    t_cap = min(tau_p[-1], t24.T_CAP)
    grid = np.arange(0, t_cap + t24.G / 2, t24.G)
    xy = np.c_[np.interp(grid, tau_p, xy_p[:, 0]), np.interp(grid, tau_p, xy_p[:, 1])]
    yaw, sig = np.interp(grid, tau_p, yaw_p), np.interp(grid, tau_p, sigma)
    keep_idx = np.arange(scene.n)
    if relevance and scene.n:
        keep = relevant(scene, plan, sigma, t_cap, brake, fp, dims)
        keep_idx, scene = np.flatnonzero(keep), subset(scene, keep)
    if scene.n == 0:
        return t_cap, t_cap, True, None
    hit = hits(xy, yaw, grid, sig).any(axis=0)
    if hit.any():
        j = int(np.argmax(hit))
        H_c, capped = (grid[j - 1] if j > 0 else 0.0), False
    else:
        H_c, capped = t_cap, True
    H_r, limit = 0.0, None
    for s in np.arange(0, H_c + 1e-9, t24.S_STEP):
        v_s = float(np.interp(s, tau_p, v_p))
        tf = s + np.arange(t24.G, v_s / brake + t24.G / 2, t24.G)
        if len(tf):
            sf = float(np.interp(s, tau_p, sigma)) + v_s * (tf - s) - 0.5 * brake * (tf - s) ** 2
            beyond = np.maximum(sf - sigma[-1], 0)
            fx = np.interp(sf, sigma, xy_p[:, 0]) + beyond * np.cos(yaw_p[-1])
            fy = np.interp(sf, sigma, xy_p[:, 1]) + beyond * np.sin(yaw_p[-1])
            fyaw = np.interp(sf, sigma, yaw_p)
            h = hits(np.c_[fx, fy], fyaw, tf, sf, keep=lane_keep)
            if h.any():
                if s == 0 and want_limit:
                    col = int(np.flatnonzero(h.any(axis=0))[0])
                    limit = ("fallback F_0 fails", int(np.argmax(h[:, col])))
                break
        H_r = round(s, 2)
    else:
        H_r = H_c
    H_r = min(H_r, H_c)
    if want_limit and H_r == 0 and limit is None:  # F_0 clear, but a contact is possible at once
        h = hits(xy, yaw, grid, sig)
        col = int(np.flatnonzero(h.any(axis=0))[0])
        limit = ("contact at once (H_c = 0)", int(np.argmax(h[:, col])))
    if limit is not None:
        limit = (limit[0], int(keep_idx[limit[1]]))  # back to the caller's object order
    return H_c, H_r, capped, limit


def relevant(scene, plan, sigma, t_cap, brake, fp, dims):
    """Objects whose predicted region (the one H uses) can reach the plan's swept corridor in time.
    Every pose H checks is on the plan's path at arc length ≤ σ(T_cap) + v̄²/(2 b_e) (the plan, or a fallback
    from s ≤ T_cap), at a time ≤ T_cap + v̄/b_e; the ego body is within R_ego of its rear axle. An object
    whose region stays farther than R_ego from every point of that corridor cannot change H_c or H_r."""
    tau_p, xy_p, yaw_p, v_p = (plan["tau_s"].to_numpy(), plan[["x", "y"]].to_numpy(), plan["yaw"].to_numpy(),
                               plan["speed"].to_numpy())  # fmt: skip
    v_bar = float(max(v_p[tau_p <= t_cap].max(), np.interp(t_cap, tau_p, v_p)))
    sig_hi = float(np.interp(t_cap, tau_p, sigma)) + v_bar**2 / (2 * brake)
    T_w = t_cap + v_bar / brake + t24.G
    sp = np.arange(0, sig_hi + 0.5, 0.5)  # corridor samples, 0.5 m apart: every point within 0.25 m of one
    beyond = np.maximum(sp - sigma[-1], 0)
    cor = np.c_[np.interp(sp, sigma, xy_p[:, 0]) + beyond * np.cos(yaw_p[-1]),
                np.interp(sp, sigma, xy_p[:, 1]) + beyond * np.sin(yaw_p[-1])]  # fmt: skip
    a_e, b_e = dims(sp)  # the inflated footprint, centred cx ahead of the rear axle
    cx = 0.5 * (fp["x_min"] + fp["x_max"])
    R_ego = float(np.max(np.hypot(abs(cx) + np.asarray(a_e), np.asarray(b_e)))) + 0.25
    d = np.sqrt(((scene.c[:, None, :] - cor[None]) ** 2).sum(-1)).min(axis=1)
    k_w = min(int(np.ceil(T_w / t24.DT)), scene.Lm.shape[1] - 1)
    ext = np.hypot(np.maximum(np.abs(scene.Lm), np.abs(scene.Lp)), np.maximum(scene.Lam, scene.Lam_keep))
    reach = ext[:, : k_w + 1].max(axis=1)
    if scene.disk.any():  # Proposition 2: inside both disks, so within the smaller far edge
        a, vmax, e = scene.disk_par
        i = scene.disk
        far1 = np.linalg.norm(scene.wv[i], axis=1) * T_w + e["eps_p"] + e["eps_v"] * T_w + 0.5 * a[i] * T_w**2
        reach[i] = np.minimum(far1, e["eps_p"] + vmax[i] * T_w) + scene.r[i]
    return d <= reach + R_ego


def subset(scene, keep):
    s = copy.copy(scene)
    s.n = int(keep.sum())
    for name in ("c", "u", "n_ax", "veh", "disk", "static", "Lm", "Lp", "Lam", "Lam_keep", "wv", "r"):
        setattr(s, name, getattr(scene, name)[keep])
    a, vmax, e = scene.disk_par
    s.disk_par = (a[keep], vmax[keep], e)
    return s


def classify(o, ego_xy, ego_yaw):
    """Diagnosis only: what kind of object limits H_r (relative to the ego at t)."""
    g = o["class_group"]
    if g != "vehicle":
        return {"vru": "pedestrian / rider", "static": "static object"}.get(g, "unknown class")
    if np.hypot(o["vx"], o["vy"]) < 0.5:
        return "stopped vehicle"
    d = np.array([o["x"], o["y"]]) - ego_xy
    xr = d[0] * np.cos(ego_yaw) + d[1] * np.sin(ego_yaw)
    yr = -d[0] * np.sin(ego_yaw) + d[1] * np.cos(ego_yaw)
    c = np.cos(o["yaw"] - ego_yaw)
    if c > np.cos(np.radians(45)):
        if xr > 0 and abs(yr) < 1.75:
            return "lead vehicle (same lane, ahead)"
        return "same-direction vehicle beside / adjacent lane"
    return "oncoming vehicle" if c < -np.cos(np.radians(45)) else "crossing vehicle"


def table(df, names, cols=("H_c", "H_r")):
    rows = {}
    for n in names:
        for c in cols:
            h = df[f"{n}|{c}"].to_numpy()
            rows[f"{n}: {c}"] = {"H=0": np.mean(h == 0), "median": np.median(h), "mean": h.mean(),
                                 "p90": np.percentile(h, 90), "<2 s": np.mean(h < 2.0)}  # fmt: skip
    return pd.DataFrame(rows).T


def fmt_table(t):
    f = t.copy()
    for c in ("H=0", "<2 s"):
        f[c] = (100 * f[c]).map(lambda x: f"{x:.0f}%")
    for c in ("median", "mean", "p90"):
        f[c] = f[c].map(lambda x: f"{x:.2f}")
    return f.to_string()


# ================================================================ part 1: bracket
def part_bracket(out):
    cfg = load_config()
    cfg_const = replace(cfg, e_v_bar_mps=0.0, e_theta_bar_rad=0.0)  # q̄ = 0: the tube stays ρ0
    cfg_zero = replace(cfg_const, rho0_m=0.0)
    variants = {  # name: (set name, eps_psi, yield, A3, rho)
        "foreseeable, rho 0.389 (T024)": ("foreseeable", 0.05, False, False, RHO),
        "foreseeable, rho 0.2": ("foreseeable", 0.05, False, False, 0.2),
        "foreseeable, rho 0": ("foreseeable", 0.05, False, False, 0.0),
        "Y+A3+lane map, rho 0.389 (T024)": ("foreseeable", 0.0, True, True, RHO),
        "Y+A3+lane map, rho 0": ("foreseeable", 0.0, True, True, 0.0),
    }
    rows, limits = [], []
    for clip, meta, ego, by_tick, ref, empty in load_clips():
        fp = meta["footprint"]
        r_veh = ego_radius(fp)
        sets = {e: t24.make_sets(e) for e in (0.05, 0.0)}
        for tick, plan in ref.groupby("tick"):
            obj = by_tick.get(tick, empty)
            row = {"clip": clip[:8], "tick": tick}
            for name, c in (("baseline (PDF)", cfg), ("baseline, constant tube rho0", cfg_const), ("baseline, no tube", cfg_zero)):
                row[f"{name}|H"] = solve(Plan.from_rows(plan), Objects.from_rows(obj), r_veh, c).H_s
            fol = t24.followers(obj, ego.loc[tick], fp) if len(obj) else np.zeros(0, bool)
            o = obj[~fol]
            p0 = plan.iloc[0]
            for name, (sname, eps, yld, a3, rho) in variants.items():
                sc = t24.Scene(o, sets[eps][sname], yield_stopped=yld)
                hc, hr, cap, lim = horizons(plan, sc, fp, rho=rho, lane_keep=a3, want_limit=rho == RHO)
                row[f"{name}|H_c"], row[f"{name}|H_r"] = hc, hr
                if lim is not None:
                    limits.append({"variant": name, "clip": clip[:8], "tick": tick, "reason": lim[0],
                                   "kind": classify(o.iloc[lim[1]], np.array([p0["x"], p0["y"]]), p0["yaw"])})  # fmt: skip
            rows.append(row)
        print(f"  {clip[:8]} done", flush=True)
    df = pd.DataFrame(rows)
    df.to_parquet(out / "bracket.parquet", index=False)
    old = pd.read_parquet("results/t024-revised/horizons.parquet")
    m = df.merge(old, on=["clip", "tick"])
    same = np.isclose(m["foreseeable, rho 0.389 (T024)|H_r"], m["foreseeable (default)|H_r"]).mean()
    print(f"\nregression against T024 (foreseeable default, H_r): identical on {same:.1%} of {len(m)} plans")

    print("\nBaseline (disks): the linear ego allowance ρ0 + q̄τ replaced by a constant one")
    b = table(df, ["baseline (PDF)", "baseline, constant tube rho0", "baseline, no tube"], cols=("H",))
    print(fmt_table(b))
    print("\nRevised: the ego tube ρ (Lemma 1) swept down to 0, the most any ego model can buy")
    print(fmt_table(table(df, list(variants))))
    lim = pd.DataFrame(limits)
    lim.to_csv(out / "bracket_limits.csv", index=False)
    print("\nWhat makes H_r = 0 (ρ = 0.389), share of the H_r = 0 plans:")
    for v, g in lim.groupby("variant", sort=False):
        print(f"  {v} ({len(g)} plans):")
        print((g.groupby(["reason", "kind"]).size() / len(g)).sort_values(ascending=False)
              .map(lambda x: f"{x:.0%}").to_string().replace("\n", "\n    "))  # fmt: skip


# ================================================================ part 2: ego pure pursuit
def path_at(X, Y, PSI, s, ds):
    """Points of uniformly resampled paths (rows) at arc lengths s (one per row), linear in between."""
    j = np.clip(s / ds, 0, X.shape[1] - 1.000001)
    j0 = j.astype(int)
    f = j - j0
    r = np.arange(len(s))
    lerp = lambda A: A[r, j0] * (1 - f) + A[r, j0 + 1] * f  # noqa: E731
    return lerp(X), lerp(Y), lerp(PSI)


def pp_tubes(plans, wb, k_la, L_min, L_max, T_d=0.0, T_lag=0.0, slew=np.inf, e_y0=RHO_P, e_th0=E_THETA, dt=0.01,
             T_sim=16.0, ds=0.1, bin_m=0.5):
    """Simulate the ego following each plan with pure pursuit, from the 5 initial errors (0, 0) and
    (±e_y0, ±e_th0); kinematic bicycle at the rear axle; lookahead clamp(k·v, L_min, L_max); road-wheel angle
    after a pure delay T_d, a first-order lag T_lag and a slew-rate limit; steering limit from κ_max;
    speed = the plan's. Returns, per plan, its arc length bins and the worst |lateral|, |longitudinal|
    and |heading| error in each bin (errors against the plan's pose at the same time)."""
    n = len(plans)
    nt = int(round(T_sim / dt))
    t = np.arange(nt + 1) * dt
    sig_ref, xr, yr, pr = (np.zeros((n, nt + 1)) for _ in range(4))
    paths = []
    for i, p in enumerate(plans):
        tau, xy, yaw = p["tau_s"].to_numpy(), p[["x", "y"]].to_numpy(), np.unwrap(p["yaw"].to_numpy())
        sg = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]) if len(tau) > 1 else np.zeros(1)
        sg_s = sg + 1e-9 * np.arange(len(sg))
        if len(tau) > 1:
            sig_ref[i] = np.interp(t, tau, sg)
            xr[i], yr[i], pr[i] = np.interp(t, tau, xy[:, 0]), np.interp(t, tau, xy[:, 1]), np.interp(t, tau, yaw)
        else:
            xr[i], yr[i], pr[i] = xy[0, 0], xy[0, 1], yaw[0]
        paths.append((sg_s, xy, yaw))
    span = max(sg[-1] for sg, _, _ in paths) + 150.0  # room for the lookahead beyond the plan's end
    grid = np.arange(0, span + ds, ds)
    X, Y, PSI = (np.zeros((n, len(grid))) for _ in range(3))
    for i, (sg, xy, yaw) in enumerate(paths):
        inside = grid <= sg[-1]
        X[i, inside] = np.interp(grid[inside], sg, xy[:, 0]) if len(sg) > 1 else xy[0, 0]
        Y[i, inside] = np.interp(grid[inside], sg, xy[:, 1]) if len(sg) > 1 else xy[0, 1]
        PSI[i, inside] = np.interp(grid[inside], sg, yaw) if len(sg) > 1 else yaw[0]
        out = ~inside  # straight on beyond the plan's end
        X[i, out] = xy[-1, 0] + (grid[out] - sg[-1]) * np.cos(yaw[-1])
        Y[i, out] = xy[-1, 1] + (grid[out] - sg[-1]) * np.sin(yaw[-1])
        PSI[i, out] = yaw[-1]
    corners = np.array([[0, 0], [1, 1], [1, -1], [-1, 1], [-1, -1]], float) * [e_y0, e_th0]
    C = len(corners)
    rep = lambda A: np.repeat(A, C, axis=0)  # noqa: E731
    Xr, Yr, Pr = rep(X), rep(Y), rep(PSI)
    SR, XR, YR, PR = rep(sig_ref), rep(xr), rep(yr), rep(pr)
    ey, eth = np.tile(corners[:, 0], n), np.tile(corners[:, 1], n)
    px = Xr[:, 0] - np.sin(Pr[:, 0]) * ey
    py = Yr[:, 0] + np.cos(Pr[:, 0]) * ey
    th = Pr[:, 0] + eth
    sp = np.zeros(n * C)
    delta_max = np.arctan(KAPPA_MAX * wb)
    k0 = (Pr[:, int(2 / ds)] - Pr[:, 0]) / 2.0  # path curvature over the first 2 m: the steering held so far
    nd = max(int(round(T_d / dt)), 0)
    buf = np.repeat(np.arctan(wb * k0)[:, None], nd + 1, axis=1)
    road = np.arctan(wb * k0)  # road-wheel angle
    LAT, LON, HD = (np.zeros((n * C, nt + 1)) for _ in range(3))
    LAT[:, 0], HD[:, 0] = np.abs(ey), np.abs(eth)
    for k in range(nt):
        v = (SR[:, k + 1] - SR[:, k]) / dt
        qx, qy, qp = path_at(Xr, Yr, Pr, sp, ds)
        sp = np.maximum(sp + (px - qx) * np.cos(qp) + (py - qy) * np.sin(qp), 0)
        L = np.clip(k_la * v, L_min, L_max)
        gx, gy, _ = path_at(Xr, Yr, Pr, sp + L, ds)
        dx, dy = gx - px, gy - py
        ly = -np.sin(th) * dx + np.cos(th) * dy
        d2 = np.maximum(dx**2 + dy**2, 1e-6)
        delta_cmd = np.clip(np.arctan(wb * 2 * ly / d2), -delta_max, delta_max)
        buf = np.concatenate([buf[:, 1:], delta_cmd[:, None]], axis=1)
        target = buf[:, 0] if T_lag == 0 else road + (buf[:, 0] - road) * min(dt / T_lag, 1.0)
        road = road + np.clip(target - road, -slew * dt, slew * dt)
        w = v * np.tan(road) / wb
        thm = th + 0.5 * w * dt
        px, py, th = px + v * np.cos(thm) * dt, py + v * np.sin(thm) * dt, th + w * dt
        ex, eyy = px - XR[:, k + 1], py - YR[:, k + 1]
        c, s = np.cos(PR[:, k + 1]), np.sin(PR[:, k + 1])
        LON[:, k + 1], LAT[:, k + 1] = np.abs(ex * c + eyy * s), np.abs(-ex * s + eyy * c)
        HD[:, k + 1] = np.abs(np.angle(np.exp(1j * (th - PR[:, k + 1]))))
    worst = lambda A: A.reshape(n, C, -1).max(axis=1)  # noqa: E731
    LAT, LON, HD = worst(LAT), worst(LON), worst(HD)
    tubes = []
    for i in range(n):
        b = (sig_ref[i] / bin_m).astype(int)
        nb = b.max() + 1
        lat, lon, hd = np.zeros(nb), np.zeros(nb), np.zeros(nb)
        np.maximum.at(lat, b, LAT[i]); np.maximum.at(lon, b, LON[i]); np.maximum.at(hd, b, HD[i])  # noqa: E702
        tubes.append((lat, lon, hd, LAT[i], LON[i], HD[i]))
    return tubes, t


def tube_fn(tb, bin_m=0.5, rho_lon=RHO_P):
    """Ego inflation (along, across) at arc length σ: simulated worst error in σ's bin, plus the chord of the
    heading error at the farthest footprint point (Lemma 1); along the path also the speed-controller tube
    ρ_lon (an assumption, unchanged from ρ0). Beyond the simulated range: the worst over the whole plan."""
    lat, lon, hd = tb[:3]
    def f(sig):
        b = (np.asarray(sig) / bin_m).astype(int)
        ok = b < len(lat)
        bb = np.minimum(b, len(lat) - 1)
        L = np.where(ok, lat[bb], lat.max()); O = np.where(ok, lon[bb], lon.max()); H = np.where(ok, hd[bb], hd.max())  # noqa: E702
        rot = 2 * R_F * np.sin(np.minimum(H, np.pi) / 2)
        return O + rho_lon + rot, L + rot
    return f


def part_ego(out, ego_variants):
    rows, tube_stats = [], []
    sets = t24.make_sets(0.05)
    for clip, meta, ego, by_tick, ref, empty in load_clips():
        fp, wb = meta["footprint"], meta["wheelbase"]
        ticks, plans = zip(*ref.groupby("tick"))
        sims = {name: pp_tubes(list(plans), wb, **par)[0] for name, par in ego_variants.items()}
        for name, tubes in sims.items():
            for i, tb in enumerate(tubes):
                p = plans[i]
                t_end = min(p["tau_s"].iloc[-1], t24.T_CAP)
                n_end = int(round(t_end / 0.01))
                tube_stats.append({"variant": name, "clip": clip[:8], "tick": ticks[i],
                                   "lat_max": tb[3][: n_end + 1].max(), "lat_end": tb[3][n_end],
                                   "hd_max": tb[5][: n_end + 1].max(),
                                   "across_max": (tb[3][: n_end + 1] + 2 * R_F * np.sin(tb[5][: n_end + 1] / 2)).max()})  # fmt: skip
        for i, tick in enumerate(ticks):
            plan, obj = plans[i], by_tick.get(tick, empty)
            fol = t24.followers(obj, ego.loc[tick], fp) if len(obj) else np.zeros(0, bool)
            sc = t24.Scene(obj[~fol], sets["foreseeable"])
            row = {"clip": clip[:8], "tick": tick}
            hc, hr, _, _ = horizons(plan, sc, fp, rho=RHO)
            row["constant tube rho 0.389 (T024)|H_c"], row["constant tube rho 0.389 (T024)|H_r"] = hc, hr
            for name, tubes in sims.items():
                hc, hr, _, _ = horizons(plan, sc, fp, tube=tube_fn(tubes[i]))
                row[f"{name}|H_c"], row[f"{name}|H_r"] = hc, hr
            rows.append(row)
        print(f"  {clip[:8]} done", flush=True)
    df, ts = pd.DataFrame(rows), pd.DataFrame(tube_stats)
    df.to_parquet(out / "ego_pp.parquet", index=False)
    ts.to_parquet(out / "ego_pp_tubes.parquet", index=False)
    print("\nEgo tube from pure pursuit (worst of the 5 initial errors), over [0, min(plan, 6.4 s)], per plan:")
    q = ts.groupby("variant", sort=False)[["lat_max", "lat_end", "hd_max", "across_max"]].quantile([0.5, 0.9, 0.99]).unstack()
    with pd.option_context("display.width", 220):
        print(q.to_string(float_format=lambda x: f"{x:.3f}"))
    print(f"  (constant tube today: {RHO:.3f} m in every direction, ē_θ = {E_THETA} rad)")
    print("\nRevised H (foreseeable set) with the pure-pursuit tube:")
    print(fmt_table(table(df, ["constant tube rho 0.389 (T024)", *ego_variants])))


# ================================================================ part 3: other vehicles track their lane
def pp_lateral(v_hat, pp):
    """Pure-pursuit lane tracking of other vehicles, linearised (small angles), in arc length s.
    Lateral offset from the lane centre e(s), lookahead L: e'' + (2/L) e' + (2/L²) e = 0, so with x = s/L,
    e = e^{-x}(e0 cos x + (e0 + L θ0) sin x). Initial set: |e0| ≤ λ, |θ0| ≤ θ_m = asin(v_lat / v).
    Returns, per object and time on t24's DT grid, running sups over s ≤ S⁺(τ) of:
    D  = |e(s) − e0|           (sideways move relative to the lane),
    Hc = |e'(s) − θ0|          (heading change since t),
    Ha = |e'(s)|               (heading relative to the lane), and θ_m."""
    e = pp["eps"]
    t = np.arange(0, t24.T_MAX + t24.DT / 2, t24.DT)[None, :]
    v = v_hat[:, None]
    v_hi = np.minimum(pp["v_max"], v + e["eps_v"] + pp["a_max"] * t)
    S_hi = t24.integ(v_hi)
    v_lo = np.maximum(v_hat - e["eps_v"], 0.0)
    th_m = np.arcsin(np.minimum(1.0, pp["v_lat"] / np.maximum(v_lo, 1e-3)))
    lam = pp["lam"]
    run = lambda A: np.maximum.accumulate(A, axis=1)  # noqa: E731
    D = Hc = Ha = np.zeros_like(S_hi)
    for vv in (v_lo, v_hat + e["eps_v"]):  # the lookahead at both ends of the speed range
        L = np.maximum(pp["L_min"], pp["T_p"] * vv)
        # The bounds are fixed functions of x = s/L (tabulated once, G_*), scaled per object; running sup in x.
        tabs = (run(lam * G_OFF[None] + (th_m * L)[:, None] * G_SIN[None]),
                run(th_m[:, None] * G_HCH[None] + (2 * lam / L)[:, None] * G_SIN[None]),
                run(th_m[:, None] * G_HAB[None] + (2 * lam / L)[:, None] * G_SIN[None]))  # fmt: skip
        j = np.minimum(S_hi / L[:, None], X_TAB[-1]) / DX  # where each object is in the table at each τ
        j0 = np.minimum(j.astype(int), len(X_TAB) - 2)
        f = j - j0
        look = lambda T: np.take_along_axis(T, j0, 1) * (1 - f) + np.take_along_axis(T, j0 + 1, 1) * f  # noqa: E731
        D, Hc, Ha = np.maximum(D, look(tabs[0])), np.maximum(Hc, look(tabs[1])), np.maximum(Ha, look(tabs[2]))
    return D, Hc, Ha, th_m[:, None], S_hi


# Tables of the pure-pursuit response in x = s/L. Past x = 10 every term is within e^-10 of its limit and
# the running sups were reached earlier (at x = π, π/4, ...), so the last value holds.
X_TAB = np.linspace(0.0, 10.0, 1001)
DX = X_TAB[1]
_EX = np.exp(-X_TAB)
G_OFF = np.abs(_EX * (np.cos(X_TAB) + np.sin(X_TAB)) - 1)  # |e(s) − e0| / λ
G_SIN = _EX * np.abs(np.sin(X_TAB))  # |e(s) − e0| / (θ0 L), and the λ part of the heading terms
G_HCH = np.abs(_EX * (np.cos(X_TAB) - np.sin(X_TAB)) - 1)  # |e' − θ0| / θ0
G_HAB = _EX * np.abs(np.cos(X_TAB) - np.sin(X_TAB))  # |e'| / θ0


def pp_lateral_dense(v_hat, pp):
    """The first implementation (dense arc-length grid), kept only to check pp_lateral against."""
    e = pp["eps"]
    t = np.arange(0, t24.T_MAX + t24.DT / 2, t24.DT)[None, :]
    v_hi = np.minimum(pp["v_max"], v_hat[:, None] + e["eps_v"] + pp["a_max"] * t)
    S_hi = t24.integ(v_hi)
    v_lo = np.maximum(v_hat - e["eps_v"], 0.0)
    th_m = np.arcsin(np.minimum(1.0, pp["v_lat"] / np.maximum(v_lo, 1e-3)))
    lam = pp["lam"]
    s = np.linspace(0, S_hi.max() + 1e-6, 4001)[None, :]
    D = Hc = Ha = np.zeros((len(v_hat), s.shape[1]))
    for vv in (v_lo, v_hat + e["eps_v"]):
        L = np.maximum(pp["L_min"], pp["T_p"] * vv)[:, None]
        x = s / L
        ex = np.exp(-x)
        D = np.maximum(D, lam * np.abs(ex * (np.cos(x) + np.sin(x)) - 1) + th_m[:, None] * np.abs(L * ex * np.sin(x)))
        Hc = np.maximum(Hc, th_m[:, None] * np.abs(ex * (np.cos(x) - np.sin(x)) - 1) + 2 * lam / L * ex * np.abs(np.sin(x)))
        Ha = np.maximum(Ha, th_m[:, None] * ex * np.abs(np.cos(x) - np.sin(x)) + 2 * lam / L * ex * np.abs(np.sin(x)))
    R = [np.maximum.accumulate(A, axis=1) for A in (D, Hc, Ha)]
    at = lambda A: np.vstack([np.interp(S_hi[i], s[0], A[i]) for i in range(len(v_hat))])  # noqa: E731
    return at(R[0]), at(R[1]), at(R[2]), th_m[:, None], S_hi


_orig_envelopes = t24.vehicle_envelopes


def vehicle_envelopes(v_hat, l, w, S):
    """t24's envelopes, plus regime 'pp': Proposition 3 with the RSS lateral term replaced by pure-pursuit
    lane tracking. Without a map the lane's direction is known only to ε_ψ + θ_m (our heading error, plus
    the vehicle's angle to its lane); with a lane map it is known (the existing proxy: the lane runs along
    the estimated heading). Both are also capped by the curvature limit, as D is in Proposition 3."""
    p = S["veh"]
    if p["regime"] != "pp":
        return _orig_envelopes(v_hat, l, w, S)
    e, pp = S["est"], p["pp"]
    t = np.arange(0, t24.T_MAX + t24.DT / 2, t24.DT)[None, :]
    v_lo = np.maximum(0.0, v_hat[:, None] - e["eps_v"] - p["b_max"] * t)
    D, Hc, Ha, th_m, S_hi = pp_lateral(v_hat, dict(pp, eps=e, v_max=p["v_max"], a_max=p["a_max"]))
    S_lo = t24.integ(v_lo)
    l_, w_ = l[:, None], w[:, None]
    curv = 0.5 * p["kappa"] * S_hi**2  # off the heading line, for any path no tighter than κ_max
    if pp["map"]:
        tilt = 0.0
        phi = np.minimum(Ha, np.pi / 2)  # box heading against the lane (= the estimated heading)
        lat = np.minimum(D, np.sin(np.minimum(th_m, np.pi / 2)) * S_hi + curv)
    else:
        tilt = np.minimum(e["eps_psi"] + th_m, np.pi / 2)  # the lane's direction against our estimate
        phi = np.minimum(e["eps_psi"] + Hc, np.pi / 2)
        lat = np.minimum(np.sin(tilt) * S_hi + D, np.sin(e["eps_psi"]) * S_hi + curv)
    lp, wp = t24.rot_dims(l_, w_, phi)
    pivot = l_ * np.minimum(Hc, 2.0)  # the centre swings with the heading change about the rear axle
    Lm = np.cos(tilt) * S_lo - D * np.sin(tilt) - l_ * (1 - np.cos(phi)) - lp - e["eps_p"]
    Lp = S_hi + D * np.sin(tilt) + lp + e["eps_p"]
    Lam = lat + pivot + wp + e["eps_p"]
    lp0, wp0 = t24.rot_dims(l_, w_, np.full_like(Lam, e["eps_psi"]))
    return Lm, Lp, Lam, np.broadcast_to(wp0 + e["eps_p"] + 0.1, Lam.shape)


t24.vehicle_envelopes = vehicle_envelopes  # Scene looks the name up in t24's namespace


def pp_sets(eps_psi, pp):
    S = t24.make_sets(eps_psi)
    S["foreseeable"]["veh"] = dict(S["foreseeable"]["veh"], regime="pp", pp=pp)
    return S


def e1_check(others):
    """Scene E1 (car abreast in the next lane, both 10 m/s, centres 3.5 m apart) on this prototype's grid."""
    fp = dict(x_min=-1.032, x_max=3.656, y_min=-0.9995, y_max=0.9995)
    tau = np.arange(0, 20.01, 0.1)
    plan = pd.DataFrame(dict(tau_s=tau, x=10 * tau, y=0 * tau, yaw=0 * tau, speed=10 + 0 * tau))
    car = pd.DataFrame([dict(x=1.312, y=3.5, yaw=0.0, vx=10.0, vy=0.0, length=3.89, width=1.77, class_group="vehicle")])
    print("\nE1 (car abreast, next lane, 10 m/s): H_c / H_r [s] on this prototype's 0.05 / 0.1 s grids")
    for eps in (0.05, 0.0):
        cells = [f"RSS lateral {'%.2f' % horizons(plan, t24.Scene(car, t24.make_sets(eps)['foreseeable']), fp)[0]}"
                 f" / {horizons(plan, t24.Scene(car, t24.make_sets(eps)['foreseeable']), fp)[1]:.2f}"]  # fmt: skip
        for name, pp in others.items():
            S = pp_sets(eps, dict(pp, map=eps == 0.0))["foreseeable"]
            hc, hr, cap, _ = horizons(plan, t24.Scene(car, S), fp)
            cells.append(f"{name} {hc:.2f}{' (capped)' if cap else ''} / {hr:.2f}")
        print(f"  ε_ψ = {eps}{' (lane map)' if eps == 0 else ''}: " + " | ".join(cells))


def part_others(out, others):
    e1_check(others)
    variants = {"RSS lateral (T024 default)": (t24.make_sets(0.05), False),
                "RSS lateral, lane map": (t24.make_sets(0.0), False),
                "RSS lateral, lane map + Y": (t24.make_sets(0.0), True)}
    for name, pp in others.items():
        variants[f"{name}, no map"] = (pp_sets(0.05, dict(pp, map=False)), False)
        variants[f"{name}, lane map"] = (pp_sets(0.0, dict(pp, map=True)), False)
        variants[f"{name}, lane map + Y"] = (pp_sets(0.0, dict(pp, map=True)), True)
    rows = []
    for clip, meta, ego, by_tick, ref, empty in load_clips():
        fp = meta["footprint"]
        for tick, plan in ref.groupby("tick"):
            obj = by_tick.get(tick, empty)
            fol = t24.followers(obj, ego.loc[tick], fp) if len(obj) else np.zeros(0, bool)
            o = obj[~fol]
            row = {"clip": clip[:8], "tick": tick}
            for name, (S, yld) in variants.items():
                hc, hr, _, _ = horizons(plan, t24.Scene(o, S["foreseeable"], yield_stopped=yld), fp)
                row[f"{name}|H_c"], row[f"{name}|H_r"] = hc, hr
            rows.append(row)
        print(f"  {clip[:8]} done", flush=True)
    df = pd.DataFrame(rows)
    df.to_parquet(out / "others_pp.parquet", index=False)
    print("\nOther vehicles: RSS lateral response against pure-pursuit lane tracking (foreseeable set, ρ = 0.389):")
    print(fmt_table(table(df, list(variants))))


# ================================================================ main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts", nargs="*", default=["bracket", "ego", "others"])
    ap.add_argument("--out", type=Path, default=Path("results/t025-trackers"))
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if "bracket" in args.parts:
        print("== bracket"); part_bracket(args.out)
    if "ego" in args.parts:
        print("\n== ego: pure pursuit"); part_ego(args.out, EGO_PP)
    if "others" in args.parts:
        print("\n== others: pure-pursuit lane tracking"); part_others(args.out, OTHERS_PP)


# ---------------------------------------------------------------- sweeps (sources in the T025 ticket)
# Ego lookahead L = clamp(k·v, L_min, L_max): Snider 2009 §2.2.1 (3-25 m; k swept 0.1-1.0 s), Kuwata et al.
# 2009 §VI-A (MIT Talos: 2.24·v, 3-12 m), Autoware pure_pursuit defaults (2.4·v, 4.35-15 m).
# Actuator: Xu, Peng & Tang 2021 (Lincoln MKZ drive-by-wire: delay 0.2 s + lag 0.2 s); Kuwata 2009 §VII-A
# (Land Rover: lag 0.3 s, slew 0.3294 rad/s); Autoware MPC defaults (delay 0.24 s, lag 0.27 s).
XU = dict(T_d=0.2, T_lag=0.2)
EGO_PP = {
    "PP Snider k 1.0, ideal steering": dict(k_la=1.0, L_min=3.0, L_max=25.0),
    "PP Snider k 0.46, Xu steering": dict(k_la=0.46, L_min=3.0, L_max=25.0, **XU),
    "PP Snider k 1.0, Xu steering": dict(k_la=1.0, L_min=3.0, L_max=25.0, **XU),
    "PP MIT Talos (2.24 v, 3-12 m), Talos steering": dict(k_la=2.24, L_min=3.0, L_max=12.0, T_lag=0.3, slew=0.3294),
    "PP Autoware (2.4 v, 4.35-15 m), Autoware steering": dict(k_la=2.4, L_min=4.35, L_max=15.0, T_d=0.24, T_lag=0.27),
}
# Other drivers: preview time T_p of human steering, ~1 s (Donges 1977, anticipation time) to ~2 s (Land & Lee
# 1994, tangent point 1-2 s ahead; Lappi 2022, guiding fixations ~2 s). L_min = 3 m (Snider; an assumption for
# humans). Initial offset from the lane centre λ = 0.375 m (UN R157 Annex 3, lateral wandering); lateral speed
# relative to the lane ≤ 0.31 m/s (IEEE 2846 / UniD, Certad et al. 2023).
OTHERS_PP = {
    "PP lateral T_p 1 s": dict(T_p=1.0, L_min=3.0, v_lat=0.31, lam=0.375),
    "PP lateral T_p 2 s": dict(T_p=2.0, L_min=3.0, v_lat=0.31, lam=0.375),
}

if __name__ == "__main__":
    main()
