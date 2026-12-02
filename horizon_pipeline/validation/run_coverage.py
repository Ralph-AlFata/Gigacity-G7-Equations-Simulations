"""Run the frozen coverage protocol with streamed per-offset artifacts.

    python -m horizon_pipeline.validation.run_coverage --out results/t019-v1
"""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path

import numpy as np
import pandas as pd
import pyarrow as pa
import pyarrow.parquet as pq

from horizon_pipeline.horizon.occupancy import OccupancyConfig, predict_snapshot
from horizon_pipeline.raw.store import sha256
from horizon_pipeline.scene.build import code_version
from horizon_pipeline.validation.coverage import evaluate_snapshot, origin_accounting


def counts(frame, horizon):
    suffix = f"{horizon:g}s"
    outcome = frame[f"outcome_{suffix}"]
    complete = frame[f"complete_{suffix}"]
    failures = outcome == "failure"
    unknown = outcome == "unknown"
    total, n_complete = len(frame), int(complete.sum())
    return dict(origins=total, complete_windows=n_complete,
                complete_failures=int((complete & failures).sum()),
                known_failures=int(failures.sum()), unknown_windows=int(unknown.sum()),
                successes=int((outcome == "success").sum()),
                complete_failure_rate=float(failures[complete].mean()) if n_complete else None,
                failure_fraction_lower=float(failures.mean()) if total else None,
                failure_fraction_upper=float((failures | unknown).mean()) if total else None,
                median_area_m2=float(frame[f"area_{suffix}_m2"].median()) if total else None,
                maximum_excess_m=float(frame[f"max_excess_{suffix}_m"].max()) if total else None)


def cluster_interval(frame, horizon, protocol):
    per_clip = [counts(group, horizon) for _, group in frame.groupby("clip_id")]
    if len(per_clip) < 2:
        return None
    numerators = np.array([entry["complete_failures"] for entry in per_clip])
    denominators = np.array([entry["complete_windows"] for entry in per_clip])
    rng = np.random.default_rng(protocol["bootstrap_seed"])
    draw = rng.integers(0, len(per_clip), (protocol["bootstrap_replicates"], len(per_clip)))
    n = denominators[draw].sum(axis=1)
    rates = numerators[draw].sum(axis=1)[n > 0] / n[n > 0]
    if not len(rates):
        return None
    return {"method": "exploratory_clip_cluster_percentile_bootstrap",
            "interval_95pct": np.quantile(rates, [.025, .975]).tolist(),
            "clusters": len(per_clip), "drive_independence": "unknown"}


def summarize(origins, accounting, protocol):
    results = []
    origins = origins.copy()
    origins["speed_band"] = pd.cut(origins.speed, [-np.inf, .5, 5, 15, np.inf],
                                    labels=["stopped_slow", "0.5-5", "5-15", "15+"]).astype(str)
    origins["distance_band"] = pd.cut(origins.distance, [-np.inf, 20, 40, 80, np.inf],
                                       labels=["0-20", "20-40", "40-80", "80+"]).astype(str)
    quality = (~origins.suspected_ego_label & ~origins.size_change_over_20pct
               & ~origins.heading_flip_suspect & (origins.label_gap_samples == 0)
               & (origins.class_change_samples == 0))
    for (model, population), frame in origins.groupby(["model", "class_group"]):
        for horizon in protocol["horizons_s"]:
            results.append(dict(model=model, population=population, horizon_s=horizon,
                                subset="raw", **counts(frame, horizon),
                                descriptive_interval=cluster_interval(frame, horizon, protocol)))
            selected = frame[quality.loc[frame.index]]
            results.append(dict(model=model, population=population, horizon_s=horizon,
                                subset="quality_sensitivity", **counts(selected, horizon)))
            for allowance in protocol["sensitivity_allowance_m"]:
                suffix = f"{horizon:g}s"
                complete = frame[f"complete_{suffix}"]
                results.append(dict(model=model, population=population, horizon_s=horizon,
                                    subset=f"allowance_{allowance:g}m", complete_windows=int(complete.sum()),
                                    complete_failure_rate=float((frame.loc[complete, f"max_excess_{suffix}_m"]
                                                                 > allowance + protocol["numerical_tolerance_m"]).mean())
                                    if complete.any() else None))
    breakdowns = []
    for dimension in ("clip_id", "manoeuvre", "speed_band", "distance_band", "follower_a2"):
        for (model, population, value), group in origins.groupby(["model", "class_group", dimension]):
            breakdowns.append(dict(model=model, population=population, dimension=dimension,
                                   value=str(value), horizon_s=2.0, **counts(group, 2)))
    return {"primary_horizon_s": 2.0, "results": results, "breakdowns": breakdowns,
            "accounting": {str(k): int(v) for k, v in accounting.status.value_counts().items()},
            "observed_missing_velocity": int((accounting.observed & ~accounting.has_velocity).sum()),
            "flag_counts": {name: int(accounting[name].sum()) for name in ("follower_a2", "suspected_ego_label")},
            "unique_clips": int(accounting.clip_id.nunique()),
            "unique_tracks": int(accounting[["clip_id", "track_id"]].drop_duplicates().shape[0]),
            "independent_exposure": "unknown; correlated origins and tracks, no drive identifier"}


def readable_summary(summary):
    lines = ["# Object-envelope coverage", "", "Development or evaluation split is recorded in meta.json.", "",
             "Primary vehicle outcomes at 2 s. Complete-window rates omit unknown truth windows.", "",
             "| Model | Complete windows | Failures | Failure rate | Unknown windows | Median area m² |",
             "|---|---:|---:|---:|---:|---:|"]
    for entry in summary["results"]:
        if entry["population"] == "vehicle" and entry["subset"] == "raw" and entry["horizon_s"] == 2:
            rate = entry["complete_failure_rate"]
            formatted = "unavailable" if rate is None else f"{100*rate:.2f}%"
            area = entry["median_area_m2"]
            area_text = "unavailable" if area is None else f"{area:.1f}"
            lines.append(f"| {entry['model']} | {entry['complete_windows']} | {entry['complete_failures']} | "
                         f"{formatted} | {entry['unknown_windows']} | {area_text} |")
    lines.extend(["", "Complete per-horizon and subgroup counts are in summary.json. Independent exposure remains unknown.",
                  "The saved predictions use the origin snapshot. Future labels supply evaluation and retrospective motion tags.", ""])
    return "\n".join(lines)


def replace_snapshot_velocity(snapshot, estimates, span_s):
    """Velocity-only sensitivity, retaining the scene's geometry and selection.

    Missing raw history excludes a vehicle explicitly. No fallback to future-
    interpolated velocity is used. Nonvehicle rows retain their baseline state.
    """
    result = snapshot.copy()
    key = pd.MultiIndex.from_frame(snapshot[["track_id", "tick"]].rename(columns={"tick": "origin_tick"}))
    aligned = estimates.reindex(key)
    vehicle = snapshot.class_group.to_numpy() == "vehicle"
    prefix = f"raw_{span_s:g}s"
    missing = vehicle & ~aligned[f"{prefix}_available"].fillna(False).to_numpy(bool)
    for target in ("vx", "vy"):
        result.loc[vehicle, target] = aligned.loc[vehicle, f"{prefix}_{target}"].to_numpy()
    result.loc[vehicle, "speed"] = np.hypot(result.loc[vehicle, "vx"], result.loc[vehicle, "vy"])
    return result, missing


def run(protocol_path: Path, scene_root: Path, out: Path, split="development"):
    protocol = json.loads(protocol_path.read_text())
    if protocol["rate_hz"] != 10 or protocol["origin_stride_ticks"] < 1:
        raise ValueError("coverage currently requires a 10 Hz scene and positive origin stride")
    clips = protocol["development_clips" if split == "development" else "reserved_evaluation_clips"]
    if not clips or len(set(clips)) != len(clips):
        raise ValueError("the cohort must contain unique clip IDs")
    if set(protocol["development_clips"]) & set(protocol["reserved_evaluation_clips"]):
        raise ValueError("development and reserved evaluation cohorts overlap")
    models = [(entry, OccupancyConfig(model=entry)) if isinstance(entry, str)
              else (entry["name"], OccupancyConfig(**entry["config"])) for entry in protocol["models"]]
    names = [name for name, _ in models]
    if len(names) != len(set(names)) or any(not name.replace("_", "").isalnum() for name in names):
        raise ValueError("model names must be unique alphanumeric identifiers with optional underscores")
    for _, config in models:
        config.parameters()
    inputs = {str(protocol_path): sha256(protocol_path)}
    for clip in clips:
        for name in ("meta.json", "ego.parquet", "objects.parquet"):
            path = scene_root / clip / "offline" / name
            inputs[str(path)] = sha256(path)  # fail before creating a partial run if data is absent
    velocity_audit = None
    velocity_settings = protocol.get("velocity_sensitivity")
    if velocity_settings is not None:
        audit_root = Path(velocity_settings["audit_path"])
        audit_meta = json.loads((audit_root / "meta.json").read_text())
        if not audit_meta["complete"] or velocity_settings["span_s"] not in (.1, .3, .5, 1.):
            raise ValueError("velocity sensitivity requires a completed audit and supported span")
        for name, expected in audit_meta["artifacts"].items():
            if sha256(audit_root / name) != expected:
                raise ValueError("velocity audit artifact hash mismatch")
        for path, expected in audit_meta["inputs"].items():
            if sha256(Path(path)) != expected:
                raise ValueError("velocity audit source changed")
        for path, expected in inputs.items():
            if path.endswith("objects.parquet") and audit_meta["inputs"].get(path) != expected:
                raise ValueError("velocity audit does not match evaluation scene")
        for name in ("meta.json", "origins.parquet"):
            inputs[str(audit_root / name)] = sha256(audit_root / name)
        velocity_audit = pd.read_parquet(audit_root / "origins.parquet")
    out.mkdir(parents=True, exist_ok=False)
    source_root = Path(__file__).resolve().parents[2]
    code_files = sorted((source_root / "horizon_pipeline").rglob("*.py"))
    metadata = dict(complete=False, split=split, cohort=clips, protocol=protocol, inputs=inputs,
                    code=code_version(), source_hashes={str(p.relative_to(source_root)): sha256(p) for p in code_files},
                    started_utc=datetime.now(timezone.utc).isoformat(),
                    configurations=[config.effective() | {"config_hash": config.config_hash, "name": name}
                                    for name, config in models])
    (out / "meta.json").write_text(json.dumps(metadata, indent=2) + "\n")
    (out / "config_used.json").write_text(json.dumps(protocol, indent=2) + "\n")
    all_origins, all_accounting = [], []
    for clip in clips:
        scene = scene_root / clip / "offline"
        meta = json.loads((scene / "meta.json").read_text())
        if meta["rate_hz"] != 10 or meta["clip_id"] != clip:
            raise ValueError("scene metadata does not match the cohort/grid")
        ego = pd.read_parquet(scene / "ego.parquet").set_index("tick")
        objects = pd.read_parquet(scene / "objects.parquet")
        if objects.duplicated(["track_id", "tick"]).any():
            raise ValueError("duplicate object identity at a tick")
        truth = objects.set_index(["track_id", "tick"])
        last_tick = objects.groupby("track_id").tick.max()
        by_tick = list(objects.groupby("tick", sort=True))
        eligible = {}
        accounting_parts = []
        estimates = None
        if velocity_audit is not None:
            estimates = velocity_audit[velocity_audit.clip_id == clip].set_index(["track_id", "origin_tick"])
        for tick, snapshot in by_tick:
            if tick % protocol["origin_stride_ticks"]:
                continue
            missing_raw = np.zeros(len(snapshot), bool)
            if estimates is not None:
                snapshot, missing_raw = replace_snapshot_velocity(snapshot, estimates, velocity_settings["span_s"])
            accounting = origin_accounting(snapshot, ego.loc[tick], meta["ego"]["footprint"])
            accounting.loc[missing_raw & (accounting.status == "missing_velocity"), "status"] = "missing_raw_velocity"
            accounting["clip_id"] = clip
            accounting_parts.append(accounting)
            eligible[tick] = snapshot[accounting.status.to_numpy() == "eligible"].copy()
        accounting = pd.concat(accounting_parts, ignore_index=True)
        accounting.to_parquet(out / f"{clip}.accounting.parquet", index=False)
        all_accounting.append(accounting)
        for name, config in models:
            target = out / f"{clip}.{name}.offsets.parquet"
            writer = None
            parts = []
            try:
                for tick, snapshot in eligible.items():
                    if snapshot.empty:
                        continue
                    prediction = predict_snapshot(snapshot, config, protocol["max_horizon_s"])
                    offsets, origins = evaluate_snapshot(snapshot, prediction, truth, last_tick, int(ego.index.max()), protocol)
                    for frame in (offsets, origins):
                        frame["clip_id"] = clip
                        frame["model"] = name
                        frame["config_hash"] = config.config_hash
                    table = pa.Table.from_pandas(offsets, preserve_index=False)
                    if writer is None:
                        writer = pq.ParquetWriter(target, table.schema, compression="zstd")
                    writer.write_table(table)
                    parts.append(origins)
            finally:
                if writer is not None:
                    writer.close()
            if parts:
                origins = pd.concat(parts, ignore_index=True).merge(
                    accounting.rename(columns={"tick": "origin_tick"}), on=["clip_id", "track_id", "origin_tick"],
                    validate="one_to_one")
                origins.to_parquet(out / f"{clip}.{name}.origins.parquet", index=False)
                all_origins.append(origins)
            print(f"{clip} {name} complete", flush=True)
    if not all_origins:
        raise ValueError("no evaluable origins; see accounting files, run remains incomplete")
    origins = pd.concat(all_origins, ignore_index=True)
    accounting = pd.concat(all_accounting, ignore_index=True)
    summary = summarize(origins, accounting, protocol)
    (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    (out / "summary.md").write_text(readable_summary(summary))
    case_columns = ["clip_id", "track_id", "origin_tick", "model", "config_hash", "manoeuvre",
                    "first_exit_lower_s", "first_exit_upper_s", "max_excess_m", "initial_lateral_velocity_mps",
                    "max_heading_change_rad", "suspected_ego_label", "size_change_over_20pct", "follower_a2"]
    cases = origins[origins.first_exit_upper_s.notna()].sort_values("max_excess_m", ascending=False)
    # Keep the full failure index. Repeated origins remain linked to the same track.
    cases[case_columns].to_parquet(out / "failure_cases.parquet", index=False)
    selected = cases.groupby(["model", "manoeuvre"], sort=True).head(3)
    selected[case_columns].to_csv(out / "selected_cases.csv", index=False)
    metadata["completed_utc"] = datetime.now(timezone.utc).isoformat()
    metadata["artifacts"] = {p.name: sha256(p) for p in sorted(out.iterdir()) if p.name != "meta.json"}
    metadata["complete"] = True
    temporary = out / "meta.json.tmp"
    temporary.write_text(json.dumps(metadata, indent=2, allow_nan=False) + "\n")
    temporary.replace(out / "meta.json")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, default=Path("configs/object_coverage_v1.json"))
    parser.add_argument("--scene-root", type=Path, default=Path("data/scene"))
    parser.add_argument("--out", type=Path, required=True, help="new run directory; object_coverage is created within it")
    parser.add_argument("--split", choices=["development", "reserved_evaluation"], default="development")
    args = parser.parse_args()
    run(args.protocol, args.scene_root, args.out / "object_coverage", args.split)


if __name__ == "__main__":
    main()
