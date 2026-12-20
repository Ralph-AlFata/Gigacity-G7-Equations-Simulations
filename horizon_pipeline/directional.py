"""Directional ego support at sampled times, without changing the occupancy model.

The exact support of a rotating footprint replaces isotropic rotation padding.
This proves separation of the supplied sets at a time sample, not between samples.
"""

import numpy as np

from horizon_pipeline.horizon.occupancy import DT


def rotation_support(dx, dy, footprint, theta):
    """max d·R(angle)vertex over four vertices and |angle| <= theta.

    For each vertex, the projection is A cos(angle) + B sin(angle).
    Its maximum is at an endpoint or atan2(B,A) (modulo 2π).
    theta >= π already covers every orientation. Directions need not be unit.
    """
    dx, dy, theta = np.broadcast_arrays(dx, dy, theta)
    if not np.isfinite(theta).all() or (theta < 0).any():
        raise ValueError("heading bounds must be finite and nonnegative")
    theta = np.minimum(theta, np.pi)
    result = np.full(dx.shape, -np.inf)
    for x in (footprint["x_min"], footprint["x_max"]):
        for y in (footprint["y_min"], footprint["y_max"]):
            a, b = dx * x + dy * y, -dx * y + dy * x
            endpoint = a * np.cos(theta) + np.abs(b) * np.sin(theta)
            peak = np.where(np.abs(np.arctan2(b, a)) <= theta, np.hypot(a, b), endpoint)
            result = np.maximum(result, peak)
    return result


def directional_hits(prediction, xy, yaw, tau, footprint, lateral, heading, longitudinal=.2):
    """Conservative sampled contact test using exact symmetric ego support.

    The ego set is {xy + R(yaw)([s,e] + R(theta)f)} with independent
    |s| <= longitudinal, |e| <= lateral, |theta| <= heading and f in footprint.
    Checking only four separating directions can retain false overlaps but cannot
    remove a true overlap. Disk objects retain the historical outer-box predicate.
    """
    lateral, heading = np.asarray(lateral), np.asarray(heading)
    if (not np.isfinite(lateral).all() or (lateral < 0).any()
            or not np.isfinite(longitudinal) or longitudinal < 0):
        raise ValueError("translation bounds must be finite and nonnegative")
    if not np.isfinite(heading).all() or (heading < 0).any():
        raise ValueError("heading bounds must be finite and nonnegative")
    tau = np.asarray(tau)
    if not np.isfinite(tau).all():
        raise ValueError("time must be finite")
    k = np.rint(tau / DT).astype(int)
    if (k < 0).any() or (k >= prediction.Lm.shape[1]).any():
        raise ValueError("time outside predicted occupancy")
    if not np.allclose(tau, k * DT, atol=1e-10, rtol=0):
        raise ValueError("time must lie on the occupancy grid")
    ue = np.c_[np.cos(yaw), np.sin(yaw)]
    ne = np.c_[-ue[:, 1], ue[:, 0]]
    radius = max(np.hypot(x, y) for x in (footprint["x_min"], footprint["x_max"])
                 for y in (footprint["y_min"], footprint["y_max"]))
    rot = 2 * radius * np.sin(np.minimum(heading, np.pi) / 2)
    cx = (footprint["x_min"] + footprint["x_max"]) / 2
    cy = (footprint["y_min"] + footprint["y_max"]) / 2
    a = (footprint["x_max"] - footprint["x_min"]) / 2
    b = (footprint["y_max"] - footprint["y_min"]) / 2
    out = prediction.hit(xy + cx * ue + cy * ne, yaw, tau,
                         a + longitudinal + rot + 1e-9, b + lateral + rot + 1e-9)
    box = ~prediction.disk
    if not box.any():
        return out
    lm, lp, width = prediction.Lm[box][:, k], prediction.Lp[box][:, k], prediction.Lam[box][:, k]
    uo, no = prediction.u[box][:, None], prediction.n_ax[box][:, None]
    center = prediction.c[box][:, None] + .5 * (lm + lp)[..., None] * uo
    delta = center - xy[None]
    half = .5 * (lp - lm)
    separated = np.zeros(half.shape, dtype=bool)
    for axis in (ue[None], ne[None], uo, no):
        dx, dy = (ue[None] * axis).sum(-1), (ne[None] * axis).sum(-1)
        translation = longitudinal * np.abs(dx) + lateral * np.abs(dy)
        upper = rotation_support(dx, dy, footprint, heading) + translation
        lower = -rotation_support(-dx, -dy, footprint, heading) - translation
        obj_radius = half * np.abs((uo * axis).sum(-1)) + width * np.abs((no * axis).sum(-1))
        offset = (delta * axis).sum(-1)
        # A positive gap larger than roundoff is needed to claim separation.
        separated |= (offset - obj_radius > upper + 1e-9) | (offset + obj_radius < lower - 1e-9)
    out[box] = ~separated
    return out
