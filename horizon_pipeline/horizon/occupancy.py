"""Shared T024 occupancy formulas and snapshot API (T030).

Rectangles include body size. VRU/unknown occupancy is the intersection of two
body-inflated disks. Numerical integration and sampled angular maximisation
preserve the research prototype. They carry no continuous-time certificate.
"""

from dataclasses import asdict, dataclass
import hashlib
import json

import numpy as np
import pandas as pd

DT = 0.01
T_MAX = 16.0

def bosetti(v):
    return 5.22 / np.sqrt(1.0 + (v / 14.84) ** 4)


def make_sets(eps_psi=0.05):
    est = dict(eps_p=0.3, eps_v=0.5, eps_psi=eps_psi)
    return {
        "physical": dict(est=est, veh=dict(a_max=5.0, b_max=10.0, v_max=50.0, kappa=0.2, a_perp=lambda v: 10.0 + 0 * v, regime="turn"),
                         ped=dict(a=6.5, v_max=9.5)),
        "foreseeable": dict(est=est, veh=dict(a_max=3.5, b_max=10.0, v_max=50.0, kappa=0.2, a_perp=bosetti, regime="lane",
                                              lat=dict(rho=2.0, acc=0.2, brk=0.8, mu=0.1)),
                            ped=dict(a=0.6, v_max=2.0)),
    }


# ---------------------------------------------------------------- envelopes
def integ(f):
    return np.concatenate([np.zeros((f.shape[0], 1)), np.cumsum(0.5 * (f[:, 1:] + f[:, :-1]) * DT, axis=1)], axis=1)


def rot_dims(l, w, phi):
    """Lemma 3 (l ≥ w not required: the formula is symmetric in its saturation)."""
    diag = np.hypot(l, w)
    lp = np.where(phi >= np.arctan2(w, l), diag, l * np.cos(phi) + w * np.sin(phi))
    wp = np.where(phi >= np.arctan2(l, w), diag, w * np.cos(phi) + l * np.sin(phi))
    return lp, wp


def vehicle_envelopes(v_hat, l, w, S, max_time_s=T_MAX):
    """Propositions 1 (regime 'turn') and 3 ('lane'): L⁻, L⁺, Λ, and Λ without sideways behaviour or
    heading drift (for option A3), each (K, N) on the DT grid."""
    e, p = S["est"], S["veh"]
    t = np.arange(0, max_time_s + DT / 2, DT)[None, :]
    v, l, w = v_hat[:, None], l[:, None], w[:, None]
    v_hi = np.minimum(p["v_max"], v + e["eps_v"] + p["a_max"] * t)
    v_lo = np.maximum(0.0, v - e["eps_v"] - p["b_max"] * t)
    if p["regime"] == "lane":
        L = p["lat"]
        nu = np.where(t <= L["rho"], L["acc"] * t, np.maximum(0.0, L["acc"] * L["rho"] - L["brk"] * (t - L["rho"])))
        S_hi0 = integ(v_hi)
        behave = np.minimum(integ(np.broadcast_to(nu, v_hi.shape)), 0.5 * p["kappa"] * S_hi0**2) + L["mu"]
        se, ce = np.sin(e["eps_psi"]), np.cos(e["eps_psi"])
        lp, wp = rot_dims(l, w, np.full_like(v_hi, e["eps_psi"]))
        Lm = ce * integ(v_lo) - behave * se - lp - e["eps_p"]
        Lp = S_hi0 + behave * se + lp + e["eps_p"]
        Lam = se * S_hi0 + behave + wp + e["eps_p"]
        Lam_keep = wp + e["eps_p"] + L["mu"]  # (A3): the neighbour keeps its lane
        return Lm, Lp, Lam, np.broadcast_to(Lam_keep, Lam.shape)
    frac = np.linspace(0, 1, 40)[None, None, :]
    vv = np.maximum(v_lo[..., None] + (v_hi - v_lo)[..., None] * frac, 1e-6)
    omega = np.minimum(p["kappa"] * vv, p["a_perp"](vv) / vv).max(axis=2)
    Om = integ(omega)
    dp = e["eps_psi"] + Om
    lo_rate = np.where(dp <= np.pi / 2, v_lo * np.cos(dp), v_hi * np.cos(np.minimum(dp, np.pi)))
    lp, wp = rot_dims(l, w, np.minimum(dp, np.pi / 2))
    Lm = integ(lo_rate) - l * (1 - np.cos(np.minimum(dp, np.pi))) - lp - e["eps_p"]
    Lp = integ(v_hi) + l * (1 - np.cos(e["eps_psi"])) + lp + e["eps_p"]
    piv = l * np.minimum(2 * np.sin(np.minimum(Om, np.pi) / 2), np.sin(np.minimum(dp, np.pi / 2)) + np.sin(e["eps_psi"]))
    Lam = integ(v_hi * np.sin(np.minimum(dp, np.pi / 2))) + piv + wp + e["eps_p"]
    return Lm, Lp, Lam, Lam


class Occupancy:
    """The known objects at one tick, with their envelopes for one assumption set."""

    def __init__(self, obj, S, yield_stopped=False, *, max_time_s=T_MAX, envelope_builder=None):
        if not np.isfinite(max_time_s) or max_time_s < 0:
            raise ValueError("max_time_s must be finite and nonnegative")
        if not np.isclose(max_time_s / DT, round(max_time_s / DT), atol=1e-8, rtol=0):
            raise ValueError("max_time_s must lie on the integration grid")
        self.track_ids = obj.get("track_id", pd.Series(obj.index)).astype(str).to_numpy(copy=True)
        self.frame = "scene_world"
        self.n = len(obj)
        e = S["est"]
        c = obj[["x", "y"]].to_numpy(float)
        yaw = obj["yaw"].to_numpy(float)
        wv = obj[["vx", "vy"]].to_numpy(float)
        l, w = obj["length"].to_numpy(float) / 2, obj["width"].to_numpy(float) / 2
        grp = obj["class_group"].to_numpy()
        speed = np.linalg.norm(wv, axis=1)
        v_along = wv[:, 0] * np.cos(yaw) + wv[:, 1] * np.sin(yaw)
        yaw = np.where(v_along < 0, yaw + np.pi, yaw)  # a box heading may point backwards
        self.c, self.u = c, np.c_[np.cos(yaw), np.sin(yaw)]
        self.n_ax = np.c_[-self.u[:, 1], self.u[:, 0]]
        static = (grp == "static") | ((grp == "vehicle") & yield_stopped & (speed < 0.5))
        self.veh = (grp == "vehicle") & ~static
        self.disk = (grp == "vru") | (grp == "unknown")
        self.static = static
        N = int(round(max_time_s / DT)) + 1
        self.Lm = np.zeros((self.n, N)); self.Lp = np.zeros((self.n, N)); self.Lam = np.zeros((self.n, N))
        self.Lam_keep = np.zeros((self.n, N))
        if self.veh.any():
            i = self.veh
            if envelope_builder is None:
                out = vehicle_envelopes(np.abs(v_along[i]), l[i], w[i], S, max_time_s=max_time_s)
            else:
                out = envelope_builder(np.abs(v_along[i]), l[i], w[i], S)
            self.Lm[i], self.Lp[i], self.Lam[i], self.Lam_keep[i] = out
        for arr, val in ((self.Lm, -(l + e["eps_p"])), (self.Lp, l + e["eps_p"]), (self.Lam, w + e["eps_p"]), (self.Lam_keep, w + e["eps_p"])):
            arr[self.static] = val[self.static, None]
        # disks (pedestrians, riders, unknown): Proposition 2
        a = np.where(grp == "unknown", S["veh"]["a_max"], S["ped"]["a"])
        vmax = np.where(grp == "unknown", S["veh"]["v_max"], np.maximum(S["ped"]["v_max"], speed + 0.1))
        self.wv, self.r = wv, np.hypot(l, w)
        self.disk_par = (a, vmax, e)

    def hit(self, ego_xy, ego_yaw, tau, a_e, b_e, lane_keep=False):
        """(K, P) booleans: does the ego rectangle at each pose meet each object's region at τ?"""
        k = np.clip(np.rint(tau / DT).astype(int), 0, self.Lm.shape[1] - 1)
        ue = np.c_[np.cos(ego_yaw), np.sin(ego_yaw)]
        ne = np.c_[-ue[:, 1], ue[:, 0]]
        out = np.zeros((self.n, len(tau)), bool)
        box = ~self.disk
        if box.any():
            Lm, Lp = self.Lm[box][:, k], self.Lp[box][:, k]
            Lam = (self.Lam_keep if lane_keep else self.Lam)[box][:, k]
            uo, no = self.u[box][:, None, :], self.n_ax[box][:, None, :]
            C = self.c[box][:, None, :] + 0.5 * (Lm + Lp)[..., None] * uo
            A, B = 0.5 * (Lp - Lm), Lam
            d = C - ego_xy[None]
            sep = np.zeros(A.shape, bool)
            for ax in (ue[None], ne[None], np.broadcast_to(uo, C.shape), np.broadcast_to(no, C.shape)):
                re = a_e * np.abs((ue[None] * ax).sum(-1)) + b_e * np.abs((ne[None] * ax).sum(-1))
                ro = A * np.abs((uo * ax).sum(-1)) + B * np.abs((no * ax).sum(-1))
                sep |= np.abs((d * ax).sum(-1)) > re + ro
            out[box] = ~sep
        if self.disk.any():
            a, vmax, e = self.disk_par
            i = self.disk
            T = tau[None, :]
            r1 = e["eps_p"] + e["eps_v"] * T + 0.5 * a[i, None] * T**2 + self.r[i, None]
            r2 = e["eps_p"] + vmax[i, None] * T + self.r[i, None]
            c1 = self.c[i][:, None, :] + self.wv[i][:, None, :] * T[..., None]
            c2 = np.broadcast_to(self.c[i][:, None, :], c1.shape)

            def meets(cc, rr):
                rel = cc - ego_xy[None]
                x, y = (rel * ue[None]).sum(-1), (rel * ne[None]).sum(-1)
                dx, dy = np.maximum(np.abs(x) - a_e, 0), np.maximum(np.abs(y) - b_e, 0)
                return dx**2 + dy**2 <= rr**2

            out[i] = meets(c1, r1) & meets(c2, r2)  # the ego misses the intersection if it misses either disk
        return out



def followers(obj, ego_row, fp):
    """(A2): vehicles entirely behind the ego's rear bumper, heading within 45° of the ego's."""
    psi = float(ego_row["yaw"])
    u, n = np.array([np.cos(psi), np.sin(psi)]), np.array([-np.sin(psi), np.cos(psi)])
    rel = obj[["x", "y"]].to_numpy(float) - np.array([ego_row["x"], ego_row["y"]])
    cx = rel @ u
    yaw = obj["yaw"].to_numpy(float)
    reach = np.abs(np.cos(yaw - psi)) * obj["length"].to_numpy() / 2 + np.abs(np.sin(yaw - psi)) * obj["width"].to_numpy() / 2
    same_dir = np.cos(yaw - psi) > np.cos(np.radians(45))
    return (obj["class_group"].to_numpy() == "vehicle") & (cx + reach < fp["x_min"]) & same_dir



@dataclass(frozen=True)
class OccupancyConfig:
    """Serializable assumptions. No future observations or manoeuvre selectors."""

    model: str = "foreseeable"
    version: str = "t024-v1"
    eps_p: float = 0.3
    eps_v: float = 0.5
    eps_psi: float = 0.05
    yield_stopped: bool = False
    acceleration_mps2: float | None = None

    def parameters(self) -> dict:
        expected_version = {"acceleration_ball": "cartesian-v1", "lateral_turn": "state-v1",
                            "state_turn": "state-v1"}.get(self.model, "t024-v1")
        if self.version != expected_version:
            raise ValueError(f"unsupported occupancy version {self.version!r}")
        if self.model not in {"foreseeable", "physical", "foreseeable_turn", "acceleration_ball",
                              "lateral_turn", "state_turn"}:
            raise ValueError(f"unknown occupancy model {self.model!r}")
        if self.model == "acceleration_ball":
            if self.acceleration_mps2 is None or not np.isfinite(self.acceleration_mps2) or self.acceleration_mps2 < 0:
                raise ValueError("acceleration_ball requires a finite nonnegative acceleration_mps2")
            if self.yield_stopped:
                raise ValueError("acceleration_ball always permits stopped vehicles to move")
        elif self.acceleration_mps2 is not None:
            raise ValueError("acceleration_mps2 applies only to acceleration_ball")
        errors = np.array([self.eps_p, self.eps_v, self.eps_psi])
        if not np.isfinite(errors).all() or (errors < 0).any() or self.eps_psi > np.pi / 2:
            raise ValueError("uncertainty bounds must be finite, nonnegative, heading <= pi/2")
        key = "physical" if self.model == "physical" else "foreseeable"
        parameters = make_sets(self.eps_psi)[key]
        parameters["est"].update(eps_p=self.eps_p, eps_v=self.eps_v)
        if self.model in {"foreseeable_turn", "lateral_turn", "state_turn"}:
            parameters["veh"]["regime"] = "turn"
        return parameters

    def effective(self) -> dict:
        parameters = self.parameters()
        fields = asdict(self)
        if self.model == "acceleration_ball":
            return {**fields, "frame": "scene_world", "integration_dt_s": DT,
                    "vehicle_shape": "intersection_of_body_inflated_acceleration_and_speed_disks",
                    "velocity_reference": "measured_world_vector", "vehicle_speed_bound_mps": 50.0,
                    "body_radius": "initial_half_diagonal", "nonvehicle_parameters": "t024-v1_foreseeable"}
        # Preserve the frozen t024-v1 configuration hashes byte for byte.
        fields.pop("acceleration_mps2")
        parameters["veh"]["a_perp"] = "constant_10_mps2" if self.model == "physical" else "bosetti"
        effective = {**fields, "parameters": parameters, "integration_dt_s": DT,
                "frame": "scene_world", "initial_lateral_response_speed_mps": 0.0,
                "heading_reference": "observed_box_axis_flipped_if_reverse",
                "angular_speed_samples": 40, "stopped_threshold_mps": 0.5}
        if self.model in {"lateral_turn", "state_turn"}:
            effective["initial_lateral_response_speed_mps"] = "absolute_measured_lateral_velocity"
            effective["reverse_acceleration_mps2"] = 1.0 if self.model == "state_turn" else 0.0
            effective["signed_velocity_uncertainty"] = self.model == "state_turn"
        return effective

    @property
    def config_hash(self) -> str:
        value = json.dumps(self.effective(), sort_keys=True, allow_nan=False)
        return hashlib.sha256(value.encode()).hexdigest()


def predict_snapshot(objects: pd.DataFrame, config: OccupancyConfig, max_time_s: float = 6.4) -> Occupancy:
    """Predict from one eligible snapshot. Callers retain exclusion accounting.

    Static bodies may be supplied with zero velocity. Missing velocity is never
    silently converted. Irrelevant columns, including future evaluation tags,
    cannot affect this function.
    """
    columns = ["x", "y", "yaw", "length", "width", "vx", "vy"]
    if "tick" in objects and objects.tick.nunique() > 1:
        raise ValueError("prediction requires exactly one origin snapshot")
    values = objects[columns].to_numpy(float)
    if not np.isfinite(values).all() or (objects[["length", "width"]].to_numpy() <= 0).any():
        raise ValueError("snapshot requires finite state and positive body dimensions")
    if not objects.class_group.isin(["vehicle", "vru", "unknown", "static"]).all():
        raise ValueError("unsupported class_group")
    if "track_id" in objects and objects.track_id.duplicated().any():
        raise ValueError("duplicate track at origin")
    parameters = config.parameters()
    vehicle = objects.class_group.to_numpy() == "vehicle"
    if config.model == "acceleration_ball":
        disk_objects = objects.copy()
        disk_objects.loc[vehicle, "class_group"] = "unknown"
        prediction = Occupancy(disk_objects, parameters, max_time_s=max_time_s)
        acceleration, vmax, errors = prediction.disk_par
        acceleration[vehicle] = config.acceleration_mps2
        vmax[vehicle] = 50.0
    else:
        prediction = Occupancy(objects, parameters, config.yield_stopped, max_time_s=max_time_s)
    if config.model in {"lateral_turn", "state_turn"}:
        vehicle = prediction.veh
        time = np.arange(prediction.Lm.shape[1])[None, :] * DT
        velocity = objects[["vx", "vy"]].to_numpy(float)
        side_speed = np.abs((velocity * prediction.n_ax).sum(axis=1))[:, None]
        prediction.Lam[vehicle] += (side_speed * time)[vehicle]
        prediction.Lam_keep[vehicle] = prediction.Lam[vehicle]
        if config.model == "state_turn":
            speed = np.abs((velocity * prediction.u).sum(axis=1))[:, None]
            lower_speed = np.maximum(speed - config.eps_v, 0)
            stop_time = lower_speed / parameters["veh"]["b_max"]
            reverse_time = np.maximum(time - stop_time, 0)
            # Additional displacement allowance retains every base-model state.
            prediction.Lm[vehicle] -= (config.eps_v * time + .5 * reverse_time**2)[vehicle]
    prediction.config = config.effective()
    prediction.config_hash = config.config_hash
    return prediction
