"""The ego's tracking tube (T028): how far the car can stray from its plan, closed loop.

Derivation: docs/report/system_report.pdf, Section 5.5. In short:

* **Model** (no tyre slip, urban driving): kinematic bicycle at the rear axle, linearised about the plan in
  its Frenet frame. State: lateral offset e, heading error e_θ, curvature error κ̃ = κ − κ_ref. With the
  plan speed v(t):  ė = v e_θ,  ė_θ = v κ̃,  T_a κ̃̇ = −κ̃ + u(t − T_d) + w(t).
* **Steering actuator:** the commanded curvature u reaches the wheels after a pure delay T_d and a
  first-order lag with time constant T_a.
* **Controller** (a module; pure pursuit is the stand-in): u = u_ff + K(v)·(ê, ê_θ), where the feedback
  acts on the *measured* errors ê = e + n_e, ê_θ = e_θ + n_θ.
* **Disturbances**, bounded: localisation errors |n_e| ≤ n̄_e, |n_θ| ≤ n̄_θ; actuation error |w_a| ≤ w̄_a;
  and the plan's own curvature changes, w_ref = u_ff(t − T_d) − κ_ref(t) − T_a κ̇_ref(t), which are known at
  receipt (computed from the plan, so they enter as a known input, not a worst case).
* **Tube** (report Theorem 5.2): discretised exactly (zero-order hold, step dt), the error evolves as
  X_{k+1} = A_k X_k + E_n n_k + E_w (w_ref,k + w_a,k). Its reachable set from a box of initial errors and box
  disturbances is a zonotope, propagated exactly along the plan's speed profile; the bound on each output
  is the sum of the absolute values of its generators. Nothing is simulated: the online cost is a few
  small matrix products per step.
* **Offline:** for frozen speeds, the steady-state ℓ1 gains from each disturbance to e and e_θ (the
  smallest invariant tube) and the spectral radius (stability) are tabulated by `gain_table`.

Reads no files and keeps no state.
"""

from dataclasses import dataclass
from math import ceil

import numpy as np
from scipy.linalg import expm


# ---------------------------------------------------------------- modules
@dataclass(frozen=True)
class PurePursuit:
    """Pure pursuit with lookahead L = clamp(k v, L_min, L_max). Linearised about the path, its command is
    u = u_ff − (2/L²)(e + L e_θ), where u_ff = 2 y_L / L² is the curvature that the path itself asks for
    (y_L: the path's lateral offset at arc distance L ahead)."""

    k_s: float
    L_min: float
    L_max: float

    def lookahead(self, v: np.ndarray | float) -> np.ndarray:
        return np.clip(self.k_s * np.asarray(v, float), self.L_min, self.L_max)

    def gains(self, v: float) -> tuple[float, float]:
        """Feedback gains (k_e, k_θ) of u_fb = k_e ê + k_θ ê_θ at speed v."""
        L = float(self.lookahead(v))
        return -2.0 / L**2, -2.0 / L


@dataclass(frozen=True)
class Steering:
    """The steering actuator: pure delay and first-order lag of the curvature command (s)."""

    delay_s: float
    lag_s: float

    def __post_init__(self):
        if self.lag_s <= 0:
            raise ValueError("lag_s must be > 0 (use a small value for an ideal actuator)")


@dataclass(frozen=True)
class Disturbances:
    """Bounds on what the controller cannot know: localisation errors and actuation error."""

    n_e: float  # lateral position error of the localisation (m)
    n_theta: float  # heading error of the localisation (rad)
    w_a: float  # curvature actuation error (1/m)
    noise_time_constant_s: float = 0.0  # 0: the localisation error may jump anywhere in its box every step
    # (worst case); > 0: it is band-limited, n_{k+1} = a n_k + (1 − a) ξ_k with |ξ_k| ≤ n̄, a = e^{−dt/T_n}


@dataclass(frozen=True)
class TubeModel:
    controller: PurePursuit
    steering: Steering
    disturbances: Disturbances
    dt: float = 0.05

    @property
    def n_delay(self) -> int:
        return int(ceil(self.steering.delay_s / self.dt - 1e-9))

    @property
    def n_noise(self) -> int:
        return 2 if self.disturbances.noise_time_constant_s > 0 else 0

    @property
    def n_state(self) -> int:
        return 3 + self.n_delay + self.n_noise

    # -------------------------------------------------------- one step of the linear model
    def plant(self, v: float) -> tuple[np.ndarray, np.ndarray]:
        """Exact zero-order-hold discretisation of ė = v e_θ, ė_θ = v κ̃, T_a κ̃̇ = −κ̃ + input."""
        tau = self.steering.lag_s
        Ac = np.array([[0.0, v, 0.0], [0.0, 0.0, v], [0.0, 0.0, -1.0 / tau]])
        Bc = np.array([[0.0], [0.0], [1.0 / tau]])
        M = np.zeros((4, 4))
        M[:3, :3], M[:3, 3:] = Ac, Bc
        Md = expm(M * self.dt)
        return Md[:3, :3], Md[:3, 3]

    def step(self, v: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(A, E_n, E_w) of X⁺ = A X + E_n ξ + E_w w. X = (e, e_θ, κ̃, the n_d commands in flight, and,
        if band-limited, the localisation errors (n_e, n_θ)). ξ is the localisation error itself (white) or
        the input of its filter (band-limited)."""
        Ad, Bd = self.plant(v)
        k_e, k_t = self.controller.gains(v)
        K = np.array([k_e, k_t, 0.0])
        Kn = np.array([k_e, k_t])
        n, nd, nn = self.n_state, self.n_delay, self.n_noise
        ni = 3 + nd  # first noise state
        A = np.zeros((n, n))
        En = np.zeros((n, 2))
        Ew = np.zeros(n)
        Ew[:3] = Bd
        # where the feedback command goes: the actuator at once (nd = 0) or the delay line
        if nd == 0:
            A[:3, :3] = Ad + np.outer(Bd, K)
            if nn:
                A[:3, ni:ni + 2] = np.outer(Bd, Kn)
            else:
                En[:3] = np.outer(Bd, Kn)
        else:
            A[:3, :3] = Ad
            A[:3, 2 + nd] = Bd  # the oldest command in flight reaches the actuator
            A[3, :3] = K  # the newest command enters the delay line
            if nn:
                A[3, ni:ni + 2] = Kn
            else:
                En[3] = Kn
            for i in range(4, 3 + nd):
                A[i, i - 1] = 1.0
        if nn:
            a = np.exp(-self.dt / self.disturbances.noise_time_constant_s)
            A[ni:ni + 2, ni:ni + 2] = a * np.eye(2)
            En[ni:ni + 2] = (1 - a) * np.eye(2)
        return A, En, Ew

    # -------------------------------------------------------- the tube along a plan
    def tube(self, v: np.ndarray, w_ref: np.ndarray | None = None, x0: np.ndarray | None = None,
             keep_generators: bool = False) -> dict:
        """Bounds on |e| and |e_θ| at every step k = 0..K of a plan with speeds v[0..K−1] (one per step).

        `w_ref`: the plan's known curvature input per step (default 0). `x0`: what is measured at receipt
        (default 0): the error (e, e_θ, κ̃) and the commands in flight, which the car knows because it sent
        them. Uncertain at receipt: the true pose, by the localisation error (true error = measured − n),
        and the true curvature, by the actuation bound.
        Returns nominal (known part) and bound (nominal + worst case), for e and e_θ. With
        `keep_generators`, also the rows of the generator matrix for e and e_θ at every step ("generators",
        a list of (2, m_k) arrays). Column order: the 3 initial unknowns (pose error n0_e, n0_θ, curvature),
        then per step k the localisation inputs ξ_e,k, ξ_θ,k and the actuation error w_a,k. The signs of a row
        give the disturbance that attains the bound (Theorem 5.2)."""
        v = np.asarray(v, float)
        K = len(v)
        w_ref = np.zeros(K) if w_ref is None else np.asarray(w_ref, float)
        d = self.disturbances
        n, nd = self.n_state, self.n_delay
        X = np.zeros(n)
        if x0 is not None:
            x0 = np.asarray(x0, float)
            X[: len(x0)] = x0
        # initial uncertainty (one generator per column): the true pose error is −n0 with |n0| ≤ n̄ (and, if
        # the noise is a state, that same n0 is the noise state), the true curvature is known to ± w̄_a
        G = np.zeros((n, 3))
        G[0, 0], G[1, 1], G[2, 2] = d.n_e, d.n_theta, d.w_a
        if self.n_noise:
            G[3 + nd, 0], G[4 + nd, 1] = -d.n_e, -d.n_theta
        Nbox = np.diag([d.n_e, d.n_theta])
        nom = np.zeros((K + 1, 2))
        bnd = np.zeros((K + 1, 2))
        nom[0] = X[:2]
        bnd[0] = np.abs(X[:2]) + np.abs(G[:2]).sum(axis=1)
        gens = [G[:2].copy()] if keep_generators else None
        for k in range(K):
            A, En, Ew = self.step(v[k])
            X = A @ X + Ew * w_ref[k]
            G = np.hstack([A @ G, En @ Nbox, (Ew * d.w_a)[:, None]])
            nom[k + 1] = X[:2]
            bnd[k + 1] = np.abs(X[:2]) + np.abs(G[:2]).sum(axis=1)
            if keep_generators:
                gens.append(G[:2].copy())
        out = {"e_nominal": nom[:, 0], "theta_nominal": nom[:, 1], "e_bound": bnd[:, 0], "theta_bound": bnd[:, 1]}
        if keep_generators:
            out["generators"] = gens
        return out

    # -------------------------------------------------------- offline: frozen-speed gains
    def gain_table(self, speeds: np.ndarray, tol: float = 1e-10, max_steps: int = 200_000) -> list[dict]:
        """For each frozen speed: spectral radius, and the steady-state bounds on |e|, |e_θ| from each
        disturbance at its bound (the ℓ1 norm of the impulse response = the smallest invariant tube)."""
        d = self.disturbances
        rows = []
        for v in np.atleast_1d(speeds):
            A, En, Ew = self.step(float(v))
            rho = float(max(abs(np.linalg.eigvals(A))))
            row = {"v": float(v), "spectral_radius": rho, "lookahead_m": float(self.controller.lookahead(v))}
            if rho >= 1.0 - 1e-12:
                row.update({f"{o}_{c}": np.inf for o in ("e", "theta") for c in ("n_e", "n_theta", "w_a")})
                rows.append(row)
                continue
            cols = {"n_e": En[:, 0] * d.n_e, "n_theta": En[:, 1] * d.n_theta, "w_a": Ew * d.w_a}
            for c, b in cols.items():
                x, acc = b.copy(), np.zeros(2)
                for _ in range(max_steps):
                    acc += np.abs(x[:2])
                    x = A @ x
                    if np.abs(x).max() < tol * max(acc.max(), 1e-30):
                        break
                row[f"e_{c}"], row[f"theta_{c}"] = acc
            rows.append(row)
        return rows


# ---------------------------------------------------------------- the plan's path and its known input
class PlanPath:
    """The plan's rear-axle path as a curve of arc length. Its heading and curvature come from the *positions*
    (the direction of travel), not from the recorded yaw: a yaw that differs from the direction of travel by a
    small bias would otherwise look like a curvature error to the controller. They are estimated by a local
    quadratic fit of the plan's points, weighted by a smooth (tricube) kernel over ±h of arc length (at least
    5 points; one-sided at the ends), so the estimate changes continuously along the path.
    Straight beyond the end; a path shorter than h keeps the first yaw."""

    def __init__(self, xy: np.ndarray, yaw0: float, h: float = 2.0):
        seg = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        self.sig = np.concatenate([[0.0], np.cumsum(seg)])
        self._s = self.sig + 1e-9 * np.arange(len(self.sig))
        self.xy, self.h, self.length = xy, h, float(self.sig[-1])
        if self.length < h or len(xy) < 5:
            self._fitable = False
            self._end = float(yaw0)
            return
        self._fitable = True
        # fitted once on a fine grid, then interpolated (the fit is smooth in s)
        self._g = np.linspace(0.0, self.length, max(int(np.ceil(self.length / 0.1)) + 1, 2))
        psi, kap = self._fit(self._g)
        self._g_psi, self._g_kap = np.unwrap(psi), kap
        self._end = float(psi[-1])

    def _fit(self, s: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Heading and curvature at arc lengths s inside the path (weighted local quadratic least squares)."""
        psi, kap = np.zeros(len(s)), np.zeros(len(s))
        for i, si in enumerate(s):
            d = np.abs(self.sig - si)
            scale = max(self.h, np.sort(d)[4] * 1.0001)  # at least 5 points
            w = np.clip(1 - (d / scale) ** 3, 0.0, None) ** 3
            sel = w > 0
            u, sw = self.sig[sel] - si, np.sqrt(w[sel])
            V = np.c_[np.ones_like(u), u, 0.5 * u**2] * sw[:, None]
            cx = np.linalg.lstsq(V, self.xy[sel, 0] * sw, rcond=None)[0]
            cy = np.linalg.lstsq(V, self.xy[sel, 1] * sw, rcond=None)[0]
            dx, dy, ddx, ddy = cx[1], cy[1], cx[2], cy[2]
            psi[i] = np.arctan2(dy, dx)
            kap[i] = (dx * ddy - dy * ddx) / max((dx * dx + dy * dy) ** 1.5, 1e-12)
        return psi, kap

    def heading_curvature(self, s: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        s = np.atleast_1d(np.asarray(s, float))
        psi, kap = np.full(len(s), self._end), np.zeros(len(s))
        if self._fitable:
            inside = s <= self.length
            if inside.any():
                si = np.maximum(s[inside], 0.0)
                psi[inside] = np.interp(si, self._g, self._g_psi)
                kap[inside] = np.interp(si, self._g, self._g_kap)
        return psi, kap

    def point(self, s: np.ndarray) -> np.ndarray:
        s = np.asarray(s, float)
        p = np.stack([np.interp(s, self._s, self.xy[:, 0]), np.interp(s, self._s, self.xy[:, 1])], axis=-1)
        after = np.maximum(s - self.length, 0.0)
        u1 = np.array([np.cos(self._end), np.sin(self._end)])
        return p + after[..., None] * u1


def plan_curvature_input(tau: np.ndarray, xy: np.ndarray, yaw: np.ndarray, model: TubeModel,
                         window_m: float = 4.0) -> tuple[np.ndarray, np.ndarray]:
    """From a plan (times, rear-axle positions, headings), on the model's step grid over [0, tau[-1]]:
    the speed per step and the known curvature input w_ref = u_ff(t − T_d) − κ_ref(t) − T_a κ̇_ref(t).

    The path is the curve of the positions (`PlanPath`, heading and curvature by a local fit over ±window/2);
    u_ff = 2 y_L / L² with y_L the path's lateral offset at arc distance L ahead, in the path frame.
    The goal point is placed at arc length L along the path (on a circle of radius R this asks for
    (1 − L²/(12R²))/R, a residual the tube carries through w_ref)."""
    dt, nd, lag = model.dt, model.n_delay, model.steering.lag_s
    path = PlanPath(xy, float(yaw[0]), h=window_m / 2)
    t = np.arange(0.0, tau[-1] + 1e-9, dt)
    s_t = np.interp(t, tau, path.sig)
    v = np.diff(s_t) / dt if len(t) > 1 else np.zeros(0)
    psi, kappa = path.heading_curvature(s_t)
    L = model.controller.lookahead(np.concatenate([v, v[-1:]]) if len(v) else np.zeros(1))
    p0, pl = path.point(s_t), path.point(s_t + L)
    y_L = -np.sin(psi) * (pl[:, 0] - p0[:, 0]) + np.cos(psi) * (pl[:, 1] - p0[:, 1])
    u_ff = 2.0 * y_L / L**2
    u_ff_delayed = np.concatenate([np.full(nd, u_ff[0]), u_ff])[: len(t)]
    kdot = np.diff(kappa) / dt
    w_ref = u_ff_delayed[:-1] - kappa[:-1] - lag * kdot
    return v, w_ref
