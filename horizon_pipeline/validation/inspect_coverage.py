"""Inspect saved cases against the exact occupancy model and original scene.

    python -m horizon_pipeline.validation.inspect_coverage --run results/t019-coverage-v1/object_coverage

Matplotlib is a development dependency. Output includes PNG figures, an audit
index and one Rerun recording per selected case. Additional files live in a
separate inspection directory, preserving the completed run's artifact hashes.
"""

import argparse
from dataclasses import fields
import json
from pathlib import Path

import numpy as np
import pandas as pd
import rerun as rr

from horizon_pipeline.horizon.occupancy import DT, OccupancyConfig, predict_snapshot
from horizon_pipeline.raw.store import sha256
from horizon_pipeline.validation.coverage import body_corners
from horizon_pipeline.validation.run_coverage import replace_snapshot_velocity


def model_names(metadata):
    return [entry if isinstance(entry, str) else entry["name"] for entry in metadata["protocol"]["models"]]


def model_colors(names):
    palette = ["#2864b7", "#17846b", "#a05aa0", "#d28022", "#c44356", "#547c8e", "#78751e", "#7b4e29"]
    return {name: palette[i % len(palette)] for i, name in enumerate(names)}


def rectangle(prediction, index):
    local = np.array([[prediction.Lm[0, index], -prediction.Lam[0, index]],
                      [prediction.Lp[0, index], -prediction.Lam[0, index]],
                      [prediction.Lp[0, index], prediction.Lam[0, index]],
                      [prediction.Lm[0, index], prediction.Lam[0, index]],
                      [prediction.Lm[0, index], -prediction.Lam[0, index]]])
    return prediction.c[0] + local[:, :1] * prediction.u[0] + local[:, 1:] * prediction.n_ax[0]


def outline(prediction, index):
    """Display boundary. Circle arcs are sampled, containment uses exact radii."""
    if not prediction.disk[0]:
        return rectangle(prediction, index)
    time = index * DT
    acceleration, vmax, errors = prediction.disk_par
    radius = errors["eps_p"] + errors["eps_v"]*time + .5*acceleration[0]*time**2 + prediction.r[0]
    speed_radius = errors["eps_p"] + vmax[0]*time + prediction.r[0]
    center = prediction.c[0] + prediction.wv[0]*time
    origin = prediction.c[0]
    angle = np.linspace(0, 2*np.pi, 721)
    unit = np.c_[np.cos(angle), np.sin(angle)]
    first, second = center + radius*unit, origin + speed_radius*unit
    points = np.concatenate([first[np.linalg.norm(first-origin, axis=1) <= speed_radius+1e-9],
                             second[np.linalg.norm(second-center, axis=1) <= radius+1e-9]])
    distance = np.linalg.norm(center-origin)
    if abs(radius-speed_radius) < distance < radius+speed_radius:
        axis = (origin-center)/distance
        along = (radius**2-speed_radius**2+distance**2)/(2*distance)
        across = np.sqrt(max(0., radius**2-along**2))
        normal = np.array([-axis[1], axis[0]])
        points = np.vstack([points, center+along*axis+across*normal, center+along*axis-across*normal])
    if not len(points):
        return np.empty((0, 2))
    offset = points-points.mean(axis=0)
    points = points[np.argsort(np.arctan2(offset[:, 1], offset[:, 0]))]
    return np.vstack([points, points[0]])


def local_coordinates(points, prediction):
    delta = points - prediction.c[0]
    return np.stack([delta @ prediction.u[0], delta @ prediction.n_ax[0]], axis=-1)


def export_case(run, scene_root, case, out):
    # Reconstruct the exact frozen prediction, including velocity sensitivities.
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    clip, track, tick = str(case.clip_id), str(case.track_id), int(case.origin_tick)
    scene = scene_root / clip / "offline"
    meta = json.loads((run / "meta.json").read_text())
    objects_path = scene / "objects.parquet"
    input_hashes = {Path(key).resolve(): value for key, value in meta["inputs"].items()}
    if input_hashes.get(objects_path.resolve()) != sha256(objects_path):
        raise ValueError("scene changed since coverage run")
    objects = pd.read_parquet(objects_path)
    origin = objects[(objects.track_id == track) & (objects.tick == tick)]
    if len(origin) != 1 or origin.class_group.item() != "vehicle":
        raise ValueError("case must identify one vehicle origin")
    velocity_settings = meta["protocol"].get("velocity_sensitivity")
    if velocity_settings is not None:
        audit_path = Path(velocity_settings["audit_path"]) / "origins.parquet"
        if input_hashes.get(audit_path.resolve()) != sha256(audit_path):
            raise ValueError("velocity audit changed since coverage run")
        estimates = pd.read_parquet(audit_path)
        estimates = estimates[estimates.clip_id == clip].set_index(["track_id", "origin_tick"])
        origin, missing = replace_snapshot_velocity(origin, estimates, velocity_settings["span_s"])
        if missing.any():
            raise ValueError("case lacks the required raw velocity history")
    configs = {}
    for frozen in meta["configurations"]:
        config = OccupancyConfig(**{field.name: frozen[field.name] for field in fields(OccupancyConfig)
                                    if field.name in frozen})
        if config.config_hash != frozen["config_hash"]:
            raise ValueError("saved configuration cannot be reconstructed")
        configs[frozen.get("name", config.model)] = config
    predictions = {name: predict_snapshot(origin, config, meta["protocol"]["max_horizon_s"])
                   for name, config in configs.items()}
    anchor = next(iter(predictions.values()))
    future = objects[(objects.track_id == track) & objects.tick.between(tick, tick+64)].copy()
    future["tau_s"] = (future.tick - tick) / 10
    name = f"{clip[:8]}-{track}-{tick}"
    first_exit = float(case.first_exit_upper_s)
    display_time = first_exit if np.isfinite(first_exit) else min(2., future.tau_s.max())
    chosen = future.iloc[np.argmin(np.abs(future.tau_s - display_time))]
    polygon = body_corners(np.array([chosen.x, chosen.y]), np.array(chosen.yaw), np.array(chosen.length), np.array(chosen.width))
    polygon = np.vstack([polygon, polygon[0]])
    figure, axes = plt.subplots(1, 2, figsize=(12, 5), constrained_layout=True)
    colors = model_colors(predictions)
    for model, prediction in predictions.items():
        region = local_coordinates(outline(prediction, int(round(chosen.tau_s/DT))), anchor)
        axes[0].plot(region[:, 0], region[:, 1], color=colors[model], label=model)
        offsets = pd.read_parquet(run / f"{clip}.{model}.offsets.parquet",
                                  filters=[("track_id", "==", track), ("origin_tick", "==", tick)])
        axes[1].plot(offsets.tau_s, offsets.excess_m, color=colors[model], label=model)
    truth = local_coordinates(polygon, anchor)
    path = local_coordinates(future[["x", "y"]].to_numpy(), anchor)
    axes[0].plot(path[:, 0], path[:, 1], "--", color="#777777", linewidth=1, label="labelled centre path")
    axes[0].fill(truth[:, 0], truth[:, 1], color="#d95449", alpha=.4, label="labelled body")
    axes[0].set_aspect("equal", adjustable="datalim")
    axes[0].set(xlabel="Along origin heading (m)", ylabel="Across origin heading (m)",
                title=f"Body and envelopes at +{chosen.tau_s:.1f} s")
    axes[0].legend(fontsize=8)
    axes[1].set(xlabel="Prediction offset (s)", ylabel="Maximum body excess (m)", title="Excess outside the predicted region")
    axes[1].axvline(display_time, color="#999999", linestyle=":")
    axes[1].legend(fontsize=8)
    for ax in axes:
        ax.grid(alpha=.2)
    figure.suptitle(f"{clip[:8]} / track {track} / origin {tick/10:.1f} s / {case.manoeuvre}")
    figure.savefig(out / f"{name}.png", dpi=160)
    plt.close(figure)

    recording = rr.RecordingStream("object-envelope-coverage", recording_id=name)
    recording.save(out / f"{name}.rrd")
    recording.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    recording.log("world/truth_path", rr.LineStrips3D([np.c_[future.x, future.y, np.zeros(len(future))]],
                                                    colors=[[160, 160, 160]]), static=True)
    for state in future.itertuples():
        recording.set_time("clip_time", duration=float(state.t_s))
        body = body_corners(np.array([state.x, state.y]), np.array(state.yaw), np.array(state.length), np.array(state.width))
        body = np.vstack([body, body[0]])
        recording.log(f"world/obstacles/{track}", rr.LineStrips3D([np.c_[body, np.zeros(len(body))]], colors=[[230, 90, 70]]))
        for model, prediction in predictions.items():
            region = outline(prediction, int(round(state.tau_s / DT)))
            color = [int(colors[model][start:start+2], 16) for start in (1, 3, 5)]
            recording.log(f"world/envelopes/{model}", rr.LineStrips3D([np.c_[region, np.zeros(len(region))]], colors=[color]))
    recording.flush()
    return dict(case_id=name, clip_id=clip, track_id=track, origin_tick=tick,
                source_model=str(case.model), manoeuvre=str(case.manoeuvre), display_offset_s=float(chosen.tau_s),
                figure=f"{name}.png", recording=f"{name}.rrd", configuration_hashes={n:c.config_hash for n, c in configs.items()})


def export_camera_context(scene_root, raw_root, case, out):
    """Reuse the scene viewer's calibrated projection for review frames."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from horizon_pipeline.scene.camera import ALPAMAYO_CAMERAS, load_camera, video_frames
    from horizon_pipeline.scene.view import box_strips, state_at

    clip, track, tick = str(case.clip_id), str(case.track_id), int(case.origin_tick)
    scene = scene_root / clip / "offline"
    meta = json.loads((scene / "meta.json").read_text())
    ego = pd.read_parquet(scene / "ego.parquet")
    objects = pd.read_parquet(scene / "objects.parquet")
    requested = np.minimum(np.array([tick/10, tick/10+2, tick/10+4]), ego.t_s.max())
    figure, axes = plt.subplots(3, 3, figsize=(16, 8), constrained_layout=True)
    used_inputs = {}
    for column, name in enumerate(ALPAMAYO_CAMERAS):
        camera = load_camera(raw_root / clip, name)
        times = (camera.frame_us - meta["t0_us"]) / 1e6
        indices = [int(np.argmin(np.abs(times - time))) for time in requested]
        frames = {}
        for index, pixels in video_frames(camera.video, scale=.5):
            if index in indices:
                frames[index] = pixels
            if index >= max(indices):
                break
        for row, index in enumerate(indices):
            ax = axes[row, column]
            ax.imshow(frames[index])
            xyz, rotation, boxes = state_at(ego, objects, float(times[index]))
            selected = boxes[boxes.track_id == track]
            strips, _, _ = box_strips(camera, xyz, rotation, selected, .5)
            for strip in strips:
                ax.plot(strip[:, 0], strip[:, 1], color="#ff3c3c", linewidth=1.2)
            ax.set(xlim=(0, frames[index].shape[1]), ylim=(frames[index].shape[0], 0),
                   title=f"{name.replace('camera_', '')} at {times[index]:.2f} s")
            ax.axis("off")
        for path in (camera.video, raw_root / clip / name / "frame_timestamps.parquet"):
            used_inputs[str(path)] = sha256(path)
    figure.suptitle(f"{clip[:8]} / track {track} / red projected label")
    target = out / f"{clip[:8]}-{track}-{tick}-cameras.png"
    figure.savefig(target, dpi=140)
    plt.close(figure)
    return {"figure": target.name, "inputs": used_inputs}


def export_overview(run, out):
    """Keep a common full-length cohort when plotting rates across horizons."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    summary = json.loads((run / "summary.json").read_text())
    metadata = json.loads((run / "meta.json").read_text())
    diagnostics = {}
    figure, axes = plt.subplots(1, 2, figsize=(11, 4), constrained_layout=True)
    colors = model_colors(model_names(metadata))
    for model in model_names(metadata):
        origins = pd.concat([pd.read_parquet(path) for path in run.glob(f"*.{model}.origins.parquet")], ignore_index=True)
        vehicles = origins[origins.class_group == "vehicle"]
        common = vehicles[vehicles["complete_6.4s"]]
        failures = vehicles[vehicles.complete_2s & (vehicles.outcome_2s == "failure")]
        horizons = metadata["protocol"]["horizons_s"]
        rates = [float((common[f"outcome_{h:g}s"] == "failure").mean()) if len(common) else None for h in horizons]
        diagnostics[model] = dict(common_complete_6_4s_origins=len(common), common_cohort_failure_rates=dict(zip(map(str, horizons), rates)),
                                  initial_failures=int(vehicles.initial_failure.sum()),
                                  failed_2s_tracks=len(failures[["clip_id", "track_id"]].drop_duplicates()),
                                  failed_2s_slow_origins=int((failures.speed < .5).sum()),
                                  failed_2s_longitudinal=int(failures.longitudinal_departure.sum()),
                                  failed_2s_lateral=int(failures.lateral_departure.sum()),
                                  failed_2s_initial_lateral_above_eps_v=int(failures.initial_lateral_above_eps_v.sum()))
        axes[0].plot(horizons, 100*np.asarray(rates, dtype=float), marker="o", color=colors[model], label=model)
        records = [item for item in summary["results"] if item["model"] == model and item["population"] == "vehicle" and item["subset"] == "raw"]
        axes[1].plot([item["horizon_s"] for item in records], [item["median_area_m2"] for item in records],
                     marker="o", color=colors[model], label=model)
    axes[0].set(xlabel="Window length (s)", ylabel="Joint containment failure (%)",
                title=f"Same {len(common):,} complete vehicle windows")
    axes[1].set(xlabel="Prediction offset (s)", ylabel="Median envelope area (m²)", yscale="log",
                title=f"All {len(vehicles):,} eligible vehicle origins")
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend(fontsize=8)
    figure.savefig(out / "coverage-overview.png", dpi=160)
    plt.close(figure)
    evidence = dict(run_metadata_sha256=sha256(run / "meta.json"), split=metadata["split"],
                    code=metadata["code"], configurations=metadata["configurations"],
                    input_hashes=metadata["inputs"], accounting=summary["accounting"],
                    independent_exposure=summary["independent_exposure"], diagnostics=diagnostics,
                    vehicle_results=[item for item in summary["results"] if item["population"] == "vehicle"],
                    vehicle_breakdowns=[item for item in summary["breakdowns"] if item["population"] == "vehicle"])
    (out / "evidence.json").write_text(json.dumps(evidence, indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--scene-root", type=Path, default=Path("data/scene"))
    parser.add_argument("--cases", type=Path, help="CSV of reviewed vehicle cases; defaults to selected_cases.csv")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--limit", type=int, default=12)
    parser.add_argument("--cameras", action="store_true", help="also export calibrated camera review sheets")
    parser.add_argument("--raw-root", type=Path, default=Path("data/raw"))
    args = parser.parse_args()
    meta = json.loads((args.run / "meta.json").read_text())
    if not meta["complete"]:
        raise ValueError("inspection requires a completed run")
    cases = pd.read_csv(args.cases or args.run / "selected_cases.csv", dtype={"track_id": str})
    vehicle_keys = pd.concat([
        pd.read_parquet(path, columns=["clip_id", "track_id", "origin_tick", "class_group"])
        for path in args.run.glob(f"*.{model_names(meta)[0]}.origins.parquet")
    ], ignore_index=True)
    vehicle_keys = vehicle_keys[vehicle_keys.class_group == "vehicle"].drop(columns="class_group")
    cases = cases.merge(vehicle_keys, on=["clip_id", "track_id", "origin_tick"], validate="many_to_one")
    cases = cases.drop_duplicates(["clip_id", "track_id", "origin_tick"]).head(args.limit)
    out = args.out or args.run.parent / "inspection"
    out.mkdir(parents=True, exist_ok=False)
    export_overview(args.run, out)
    index = []
    for case in cases.itertuples():
        entry = export_case(args.run, args.scene_root, case, out)
        if args.cameras:
            entry["camera_context"] = export_camera_context(args.scene_root, args.raw_root, case, out)
        index.append(entry)
    (out / "index.json").write_text(json.dumps(index, indent=2) + "\n")
    print(out)


if __name__ == "__main__":
    main()
