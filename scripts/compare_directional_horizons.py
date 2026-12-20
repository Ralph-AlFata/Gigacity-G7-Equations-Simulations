"""Isolate ego geometry conservatism on the frozen five-clip development cohort."""

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from horizon_pipeline.directional import directional_hits
from horizon_pipeline.horizon.occupancy import OccupancyConfig, followers, predict_snapshot
from horizon_pipeline.raw.store import sha256
from horizon_pipeline.scene.build import code_version
from scripts import t028_ego_tube as experiment


def horizon(hit, grid, cap):
    indices = np.flatnonzero(hit.any(axis=0))
    return float(grid[max(0, indices[0] - 1)]) if len(indices) else float(cap)


def run(out):
    out.mkdir(parents=True, exist_ok=False)
    config_path = Path("configs/object_coverage_candidate_v1.json")
    protocol = json.loads(config_path.read_text())
    config = OccupancyConfig(**protocol["models"][0]["config"])
    model = experiment.models()["PP k 1.0 s (Snider), Xu steering"]
    metadata = {"complete": False, "code": code_version(), "occupancy": config.effective(),
                "protocol_sha256": sha256(config_path), "contact_grid_s": .05, "follower_a2": True,
                "claim": "sampled planning utility only; no continuous-time or real-world safety certificate",
                "source_hashes": {str(p): sha256(p) for root in ("horizon_pipeline", "scripts")
                                  for p in sorted(Path(root).rglob("*.py"))}, "inputs": {}}
    (out / "meta.json").write_text(json.dumps(metadata, indent=2) + "\n")
    rows = []
    for clip, meta, ego, by_tick, reference, empty in experiment.t25.load_clips():
        if clip not in protocol["development_clips"]:
            continue
        for root in (Path("data/scene") / clip / "offline", Path("data/reference") / clip / "offline/recorded"):
            for path in root.iterdir():
                if path.is_file():
                    metadata["inputs"][str(path)] = sha256(path)
        fp = meta["footprint"]
        radius = max(np.hypot(x, y) for x in (fp["x_min"], fp["x_max"])
                     for y in (fp["y_min"], fp["y_max"]))
        for (tick, sample), plan in reference.groupby(["tick", "sample"]):
            objects = by_tick.get(tick, empty)
            following = followers(objects, ego.loc[tick], fp) if len(objects) else np.zeros(0, bool)
            prediction = predict_snapshot(objects[~following], config, 6.4)
            inputs = experiment.plan_inputs(plan, model)
            row = dict(clip_id=clip, tick=int(tick), sample=int(sample), n_followers=int(following.sum()))
            if inputs is None:
                row.update(old_s=0., corrected_radius_s=0., directional_s=0., perfect_tracking_s=0.)
                rows.append(row)
                continue
            bounds = model.tube(inputs[3], inputs[4])
            lat = bounds["e_bound"] * experiment.LIN_E
            heading = bounds["theta_bound"] * experiment.LIN_THETA
            rot = 2 * experiment.R_F * np.sin(np.minimum(heading, np.pi) / 2)
            old = experiment.hc_with_inflation(plan, prediction, fp, experiment.RHO_LON + rot, lat + rot)[0]
            corrected_rotation = 2 * radius * np.sin(np.minimum(heading, np.pi) / 2)
            corrected = experiment.hc_with_inflation(plan, prediction, fp,
                          experiment.RHO_LON + corrected_rotation, lat + corrected_rotation)[0]
            tau = plan.tau_s.to_numpy()
            cap = min(tau[-1], 6.4)
            grid = np.arange(0, cap + .025, .05)
            xy = np.c_[np.interp(grid, tau, plan.x), np.interp(grid, tau, plan.y)]
            yaw = np.interp(grid, tau, np.unwrap(plan.yaw))
            k = np.minimum(np.rint(grid / .05).astype(int), len(lat) - 1)
            hit = directional_hits(prediction, xy, yaw, grid, fp, lat[k], heading[k], experiment.RHO_LON)
            perfect = directional_hits(prediction, xy, yaw, grid, fp, np.zeros(len(grid)), np.zeros(len(grid)), 0.)
            row.update(old_s=float(old), corrected_radius_s=float(corrected), directional_s=horizon(hit, grid, cap),
                       perfect_tracking_s=horizon(perfect, grid, cap))
            rows.append(row)
        print(f"finished {clip}", flush=True)
    frame = pd.DataFrame(rows)
    frame.to_parquet(out / "horizons.parquet", index=False)
    summary = {}
    for name in ("old_s", "corrected_radius_s", "directional_s", "perfect_tracking_s"):
        values = frame[name]
        gain = values - frame.old_s
        summary[name] = dict(plans=len(values), median_s=float(values.median()), mean_s=float(values.mean()),
                             zero_fraction=float((values == 0).mean()), at_least_2s=float((values >= 2).mean()),
                             improved=int((gain > 1e-8).sum()), worsened=int((gain < -1e-8).sum()),
                             mean_gain_s=float(gain.mean()), max_gain_s=float(gain.max()))
    gain = frame.directional_s - frame.corrected_radius_s
    summary["directional_vs_corrected"] = dict(improved=int((gain > 1e-8).sum()),
        worsened=int((gain < -1e-8).sum()), mean_gain_s=float(gain.mean()), max_gain_s=float(gain.max()))
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    metadata.update(complete=True, artifacts={p.name: sha256(p) for p in out.iterdir() if p.name != "meta.json"})
    (out / "meta.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    run(parser.parse_args().out)
