"""Audit scene interpolation and past-only raw-label velocity estimates (T048).

Offline ego poses and labels remain reconstruction inputs. The raw observation
cutoff here prevents future object sightings from entering the estimator.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from horizon_pipeline.raw.store import sha256
from horizon_pipeline.scene.build import code_version, load_ego, load_sightings, world_tracks
from horizon_pipeline.validation.coverage import origin_accounting


def past_velocity(track, cutoff_us, span_s):
    """Secant ending at the latest available sighting, over at least span_s.

    Earlier duplicate sightings cannot replace the newest available sighting.
    Missing history and gaps above 0.5 s produce explicit unavailable results.
    """
    end = np.searchsorted(track.t, cutoff_us, side="right") - 1
    if end < 0:
        return None
    start = np.searchsorted(track.t, track.t[end] - span_s * 1e6, side="right") - 1
    if start < 0 or np.diff(track.t[start:end + 1]).max(initial=0) > 500_000:
        return None
    duration = (track.t[end] - track.t[start]) / 1e6
    velocity = (track.xyz[end, :2] - track.xyz[start, :2]) / duration
    age = (cutoff_us - track.t[end]) / 1e6
    return dict(vx=float(velocity[0]), vy=float(velocity[1]), age_s=float(age),
                span_s=float(duration), last_sighting_us=int(track.t[end]),
                x=float(track.xyz[end, 0] + velocity[0] * age),
                y=float(track.xyz[end, 1] + velocity[1] * age))


def run(protocol_path, raw_root, scene_root, out):
    protocol = json.loads(protocol_path.read_text())
    out.mkdir(parents=True, exist_ok=False)
    inputs = {str(protocol_path): sha256(protocol_path)}
    rows = []
    for clip in protocol["development_clips"]:
        raw, scene = raw_root / clip, scene_root / clip / "offline"
        for path in (raw / "obstacle.offline.parquet", raw / "egomotion.offline.parquet",
                     scene / "objects.parquet", scene / "ego.parquet", scene / "meta.json"):
            inputs[str(path)] = sha256(path)
        poses = load_ego(raw, "offline")
        sightings = load_sightings(raw)
        sightings = sightings[sightings.timestamp_us.between(poses.start, poses.end)]
        # Keep the original timestamps. Global deduplication can remove a row
        # because of a later sighting, violating a raw-sighting cutoff.
        tracks = world_tracks(sightings, poses)
        objects = pd.read_parquet(scene / "objects.parquet")
        ego = pd.read_parquet(scene / "ego.parquet").set_index("tick")
        meta = json.loads((scene / "meta.json").read_text())
        for tick, snapshot in objects.groupby("tick"):
            accounting = origin_accounting(snapshot, ego.loc[tick], meta["ego"]["footprint"])
            eligible = snapshot[(accounting.status.to_numpy() == "eligible") & (snapshot.class_group == "vehicle")]
            for row in eligible.itertuples():
                track = tracks[row.track_id]
                cutoff = int(ego.loc[tick, "timestamp_us"])
                next_index = np.searchsorted(track.t, cutoff, side="left")
                next_time = int(track.t[next_index]) if next_index < len(track.t) else None
                item = dict(clip_id=clip, track_id=row.track_id, origin_tick=int(tick),
                            speed=float(row.speed), scene_vx=float(row.vx), scene_vy=float(row.vy),
                            future_sighting_used=next_time is not None and next_time > cutoff,
                            next_sighting_delay_s=(next_time-cutoff)/1e6 if next_time is not None else None,
                            lateral_velocity_mps=float(-row.vx*np.sin(row.yaw)+row.vy*np.cos(row.yaw)))
                for span in (.1, .3, .5, 1.0):
                    estimate = past_velocity(track, cutoff, span)
                    key = f"raw_{span:g}s"
                    item[f"{key}_available"] = estimate is not None
                    if estimate is not None:
                        item.update({f"{key}_{k}": v for k, v in estimate.items()})
                        item[f"{key}_velocity_difference_mps"] = float(np.hypot(estimate["vx"]-row.vx, estimate["vy"]-row.vy))
                        item[f"{key}_position_difference_m"] = float(np.hypot(estimate["x"]-row.x, estimate["y"]-row.y))
                rows.append(item)
        print(f"audited raw timestamps {clip}", flush=True)
    frame = pd.DataFrame(rows)
    frame.to_parquet(out / "origins.parquet", index=False)
    summary = dict(vehicle_origins=len(frame), future_sighting_used=int(frame.future_sighting_used.sum()),
                   absolute_lateral_above_half_mps=int((frame.lateral_velocity_mps.abs() > .5).sum()),
                   estimates=[])
    for span in (.1, .3, .5, 1.0):
        key = f"raw_{span:g}s"
        summary["estimates"].append(dict(span_s=span, available=int(frame[f"{key}_available"].sum()),
            velocity_difference_quantiles=frame[f"{key}_velocity_difference_mps"].quantile([.5, .9, .99]).to_dict(),
            position_difference_quantiles=frame[f"{key}_position_difference_m"].quantile([.5, .9, .99]).to_dict()))
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    metadata = dict(complete=True, code=code_version(), inputs=inputs,
                    source_sha256=sha256(Path(__file__)),
                    limitation="Past-only object timestamps in offline reconstructed world coordinates; label-assisted selection.")
    metadata["artifacts"] = {p.name: sha256(p) for p in out.iterdir()}
    (out / "meta.json").write_text(json.dumps(metadata, indent=2) + "\n")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--protocol", type=Path, default=Path("configs/object_coverage_v1.json"))
    parser.add_argument("--raw-root", type=Path, default=Path("data/raw"))
    parser.add_argument("--scene-root", type=Path, default=Path("data/scene"))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    run(args.protocol, args.raw_root, args.scene_root, args.out)


if __name__ == "__main__":
    main()
