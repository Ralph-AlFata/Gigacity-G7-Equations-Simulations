"""Full-body occupancy evaluation. Only this layer reads future labels."""

import numpy as np
import pandas as pd

from horizon_pipeline.horizon.occupancy import DT, Occupancy, followers

CORNER_SIGNS = np.array([[-1, -1], [-1, 1], [1, 1], [1, -1]])


def body_corners(xy, yaw, length, width):
    """Planar labelled body, with arbitrary leading dimensions."""
    half = np.stack([length, width], axis=-1) / 2
    local = half[..., None, :] * CORNER_SIGNS
    c, s = np.cos(yaw)[..., None], np.sin(yaw)[..., None]
    rotated = np.stack([c * local[..., 0] - s * local[..., 1],
                        s * local[..., 0] + c * local[..., 1]], axis=-1)
    return xy[..., None, :] + rotated


def body_excess(prediction: Occupancy, tau, xy, yaw, length, width):
    """Exact corner containment in rectangles or the intersection of two disks.

    Input truth arrays are (objects, offsets, ...). Negative margins become zero
    excess. Rectangle excess is measured along the origin's two axes. Disk
    excess is radial distance beyond either disk. These metrics have different
    meanings and are recorded separately.
    """
    tau = np.asarray(tau, float)
    indices = np.rint(tau / DT).astype(int)
    if (not np.isfinite(tau).all() or (tau < 0).any()
            or (indices >= prediction.Lm.shape[1]).any()
            or not np.allclose(indices * DT, tau, atol=1e-9, rtol=0)):
        raise ValueError("coverage offsets must lie within the prediction integration grid")
    corners = body_corners(xy, yaw, length, width)
    relative = corners - prediction.c[:, None, None, :]
    longitudinal = np.einsum("ktcd,kd->ktc", relative, prediction.u)
    lateral = np.einsum("ktcd,kd->ktc", relative, prediction.n_ax)
    lower, upper = prediction.Lm[:, indices], prediction.Lp[:, indices]
    side = prediction.Lam[:, indices]
    lon = np.maximum.reduce([lower - longitudinal.min(axis=2),
                             longitudinal.max(axis=2) - upper, np.zeros_like(lower)])
    lat = np.maximum(np.abs(lateral).max(axis=2) - side, 0)
    radial = np.zeros_like(lon)
    area = (upper - lower) * (2 * side)
    if prediction.disk.any():
        selected = prediction.disk
        acceleration, vmax, errors = prediction.disk_par
        time = tau[None, :]
        r1 = (errors["eps_p"] + errors["eps_v"] * time
              + .5 * acceleration[selected, None] * time**2 + prediction.r[selected, None])
        r2 = errors["eps_p"] + vmax[selected, None] * time + prediction.r[selected, None]
        center1 = prediction.c[selected, None, :] + prediction.wv[selected, None, :] * time[..., None]
        d1 = np.linalg.norm(corners[selected] - center1[:, :, None, :], axis=-1).max(axis=2)
        d2 = np.linalg.norm(relative[selected], axis=-1).max(axis=2)
        radial[selected] = np.maximum.reduce([d1 - r1, d2 - r2, np.zeros_like(r1)])
        lon[selected], lat[selected] = 0, 0
        area[selected] = np.pi * np.minimum(r1, r2)**2  # upper bound on intersection area
    return dict(longitudinal_excess_m=lon, lateral_excess_m=lat, radial_excess_m=radial,
                excess_m=np.maximum.reduce([lon, lat, radial]), area_m2=area)


def origin_accounting(objects, ego, footprint):
    """Keep every origin row and independent policy/quality flags."""
    out = objects[["tick", "track_id", "class_group", "label_class", "distance", "speed"]].copy()
    observed = objects.in_scene.fillna(False).to_numpy(bool)
    finite_geometry = np.isfinite(objects[["x", "y", "yaw", "length", "width"]].to_numpy(float)).all(axis=1)
    finite_geometry &= (objects[["length", "width"]].to_numpy(float) > 0).all(axis=1)
    velocity = np.isfinite(objects[["vx", "vy"]].to_numpy(float)).all(axis=1)
    supported_class = objects.class_group.isin(["vehicle", "vru", "unknown", "static"]).to_numpy()
    out["observed"] = observed
    out["valid_geometry"] = finite_geometry
    out["has_velocity"] = velocity
    out["supported_class"] = supported_class
    out["follower_a2"] = followers(objects, ego, footprint)
    # A diagnostic candidate, retained in the primary population.
    dx, dy = objects.x.to_numpy() - ego.x, objects.y.to_numpy() - ego.y
    longitudinal = dx * np.cos(ego.yaw) + dy * np.sin(ego.yaw)
    lateral = -dx * np.sin(ego.yaw) + dy * np.cos(ego.yaw)
    out["suspected_ego_label"] = ((objects.class_group.to_numpy() == "vehicle")
                                  & (longitudinal > footprint["x_min"])
                                  & (longitudinal < footprint["x_max"])
                                  & (np.abs(lateral) < footprint["y_max"]))
    out["status"] = np.select([~observed, ~finite_geometry, ~velocity, ~supported_class],
                               ["unobserved", "invalid_geometry", "missing_velocity", "unsupported_class"],
                               default="eligible")
    return out


def truth_at(objects_index, origins, tau, last_tick, clip_last_tick):
    """Align supplied scene truth without filling absent ticks or extrapolating."""
    ticks = origins.tick.to_numpy()[:, None] + np.rint(tau * 10).astype(int)[None, :]
    tracks = np.broadcast_to(origins.track_id.to_numpy()[:, None], ticks.shape)
    key = pd.MultiIndex.from_arrays([tracks.ravel(), ticks.ravel()], names=["track_id", "tick"])
    future = objects_index.reindex(key)
    shape = ticks.shape
    present = future.t_s.notna().to_numpy().reshape(shape)
    geometry = future[["x", "y", "yaw", "length", "width"]].to_numpy(float).reshape(*shape, 5)
    valid = np.isfinite(geometry).all(axis=2) & (geometry[..., 3:] > 0).all(axis=2)
    gap = future.gap_s.to_numpy(float).reshape(shape)
    same_class = future.class_group.to_numpy().reshape(shape) == origins.class_group.to_numpy()[:, None]
    ends = origins.track_id.map(last_tick).to_numpy()[:, None]
    reason = np.select([ticks > clip_last_tick, ~present & (ticks > ends), ~present, ~valid,
                        ~same_class, gap > 0],
                       ["clip_end", "track_end", "missing_tick", "invalid_geometry", "class_change", "label_gap"],
                       default="supported")
    return geometry, reason, gap


def window_outcomes(supported, excess, tau, horizon, tolerance):
    chosen = tau <= horizon + 1e-9
    available = supported[:, chosen]
    failed = available & (excess[:, chosen] > tolerance)
    complete = available.all(axis=1)
    known_failure = failed.any(axis=1)
    return complete, known_failure, np.where(known_failure, "failure", np.where(complete, "success", "unknown"))


def diagnose(origins, geometry, support, tau, prediction):
    """Evaluation-only motion tags and potentially overlapping failure causes.

    Tags use the contiguous supported truth prefix. They describe motion geometry
    and leave lane topology and intersection context to visual inspection.
    """
    prefix = np.logical_and.accumulate(support, axis=1)
    last = np.maximum(prefix.sum(axis=1) - 1, 0)
    row = np.arange(len(origins))
    displacement = geometry[..., :2] - prediction.c[:, None, :]
    along = np.einsum("ktd,kd->kt", displacement, prediction.u)
    across = np.einsum("ktd,kd->kt", displacement, prediction.n_ax)
    angle = np.angle(np.exp(1j * (geometry[..., 2] - origins.yaw.to_numpy()[:, None])))
    # pi-flips of box direction are a separate diagnostic, not interpreted as a U-turn.
    max_angle = np.max(np.where(prefix, np.abs(angle), 0), axis=1)
    travel = np.max(np.where(prefix, np.linalg.norm(displacement, axis=2), 0), axis=1)
    side = np.max(np.where(prefix, np.abs(across), 0), axis=1)
    final_angle = angle[row, last]
    duration = tau[last]
    tag = np.select([duration < 1, travel < .5, max_angle > np.radians(150),
                     max_angle >= np.radians(30), max_angle >= np.radians(10),
                     (side >= 1) & (travel >= 3)],
                    ["ambiguous_short", "stopped", "ambiguous_heading_flip",
                     "turn", "curve", "lateral_shift_candidate"], default="straight")
    tag = np.where(tag == "turn", np.where(final_angle >= 0, "left_turn", "right_turn"), tag)
    initial_size = origins[["length", "width"]].to_numpy()
    size_change = np.max(np.where(support[..., None],
                                 np.abs(geometry[..., 3:] / initial_size[:, None, :] - 1), 0), axis=(1, 2))
    vel = origins[["vx", "vy"]].to_numpy()
    initial_lateral = (vel * prediction.n_ax).sum(axis=1)
    return dict(manoeuvre=tag, tag_support_s=duration, max_heading_change_rad=max_angle,
                max_lateral_displacement_m=side, final_longitudinal_displacement_m=along[row, last],
                initial_lateral_velocity_mps=initial_lateral,
                size_change_over_20pct=size_change > .2, heading_flip_suspect=max_angle > np.radians(150))


def evaluate_snapshot(origins, prediction, truth_index, last_tick, clip_last_tick, protocol):
    tau = np.arange(round(protocol["max_horizon_s"] * 10) + 1) / 10
    geometry, reason, gap = truth_at(truth_index, origins, tau, last_tick, clip_last_tick)
    support = reason == "supported"
    measured = body_excess(prediction, tau, geometry[..., :2], geometry[..., 2], geometry[..., 3], geometry[..., 4])
    tolerance = protocol["numerical_tolerance_m"]
    failed = support & (measured["excess_m"] > tolerance)
    base = dict(track_id=origins.track_id.to_numpy(), origin_tick=origins.tick.to_numpy())
    offsets = pd.DataFrame({"track_id": np.repeat(base["track_id"], len(tau)),
                            "origin_tick": np.repeat(base["origin_tick"], len(tau)),
                            "tau_s": np.tile(tau, len(origins)), "truth_status": reason.ravel()})
    for name, values in measured.items():
        offsets[name] = np.where(support, values, np.nan).ravel()
    offsets["contained"] = pd.array(np.where(support, ~failed, None).ravel(), dtype="boolean")
    offsets["area_is_upper_bound"] = np.repeat(prediction.disk, len(tau))
    # Large-gap interpolation sensitivity remains explicitly separate from primary support.
    interpolation_available = np.isin(reason, ["supported", "label_gap"])
    offsets["including_gaps_excess_m"] = np.where(interpolation_available, measured["excess_m"], np.nan).ravel()
    first = np.argmax(failed, axis=1)
    has_exit = failed.any(axis=1)
    prefix = np.logical_and.accumulate(support, axis=1)
    previous = np.maximum(first - 1, 0)
    bracket_supported = prefix[np.arange(len(origins)), previous]
    summary = pd.DataFrame(base)
    summary["first_exit_upper_s"] = np.where(has_exit, tau[first], np.nan)
    summary["first_exit_lower_s"] = np.where(has_exit, np.where(bracket_supported, tau[previous], 0), np.nan)
    summary["initial_failure"] = failed[:, 0]
    summary["max_excess_m"] = np.where(support, measured["excess_m"], 0).max(axis=1)
    summary["supported_samples"] = support.sum(axis=1)
    summary["missing_samples"] = (~support).sum(axis=1)
    summary["label_gap_samples"] = (reason == "label_gap").sum(axis=1)
    summary["class_change_samples"] = (reason == "class_change").sum(axis=1)
    summary["longitudinal_departure"] = (support & (measured["longitudinal_excess_m"] > tolerance)).any(axis=1)
    summary["lateral_departure"] = (support & (measured["lateral_excess_m"] > tolerance)).any(axis=1)
    for key, values in diagnose(origins, geometry, support, tau, prediction).items():
        summary[key] = values
    summary["initial_lateral_above_eps_v"] = np.abs(summary.initial_lateral_velocity_mps) > prediction.config["eps_v"]
    for horizon in protocol["horizons_s"]:
        suffix = f"{horizon:g}s"
        complete, known_failure, outcome = window_outcomes(support, measured["excess_m"], tau, horizon, tolerance)
        summary[f"complete_{suffix}"] = complete
        summary[f"outcome_{suffix}"] = outcome
        mask = tau <= horizon + 1e-9
        summary[f"max_excess_{suffix}_m"] = np.where(support[:, mask], measured["excess_m"][:, mask], 0).max(axis=1)
        index = int(round(horizon * 10))
        summary[f"area_{suffix}_m2"] = measured["area_m2"][:, index]
    return offsets, summary
