"""Compare development occupancy revisions using T028's recorded plans and ego tube.

This retains T028's A2 follower exclusion and 0.05-second nominal contact grid.
The resulting H_c values are planning-utility measurements.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from horizon_pipeline.horizon.occupancy import OccupancyConfig, followers, predict_snapshot
from horizon_pipeline.raw.store import sha256
from horizon_pipeline.scene.build import code_version
from scripts import t028_ego_tube as tube_experiment


def run(out):
    out.mkdir(parents=True, exist_ok=False)
    protocol_paths = [Path("configs/object_coverage_v1.json"), Path("configs/object_coverage_revision_v1.json"),
                      Path("configs/object_coverage_state_uncertainty_v1.json")]
    protocol = json.loads(protocol_paths[0].read_text())
    configurations = {name: OccupancyConfig(name) for name in protocol["models"]}
    for path in protocol_paths[1:]:
        for entry in json.loads(path.read_text())["models"]:
            if entry["name"] in {"state_turn", "state_turn_v1", "state_turn_p0p5_v1", "ball_a3p5_v0p5", "ball_a10_v0p5"}:
                configurations[entry["name"]] = OccupancyConfig(**entry["config"])
    inputs = {str(p): sha256(p) for p in protocol_paths}
    for clip in protocol["development_clips"]:
        for path in (Path("data/scene") / clip / "offline").glob("*"):
            if path.suffix in {".parquet", ".json"}:
                inputs[str(path)] = sha256(path)
        for path in (Path("data/reference") / clip / "offline/recorded").glob("*"):
            if path.is_file():
                inputs[str(path)] = sha256(path)
    metadata = dict(complete=False, code=code_version(), inputs=inputs, follower_a2=True,
                    controller="PP k 1.0 s (Snider), Xu steering", contact_grid_s=.05,
                    configurations={name: config.effective() for name, config in configurations.items()},
                    source_hashes={str(p): sha256(p) for folder in ("scripts", "horizon_pipeline")
                                   for p in sorted(Path(folder).rglob("*.py"))})
    (out / "meta.json").write_text(json.dumps(metadata, indent=2) + "\n")
    model = tube_experiment.models()[metadata["controller"]]
    rows = []
    for clip, meta, ego, by_tick, reference, empty in tube_experiment.t25.load_clips():
        if clip not in protocol["development_clips"]:
            continue
        footprint = meta["footprint"]
        for tick, plan in reference.groupby("tick"):
            objects = by_tick.get(tick, empty)
            following = followers(objects, ego.loc[tick], footprint) if len(objects) else np.zeros(0, bool)
            objects = objects[~following]
            inputs_plan = tube_experiment.plan_inputs(plan, model)
            if inputs_plan is not None:
                bounds = model.tube(inputs_plan[3], inputs_plan[4])
                rotation = 2*tube_experiment.R_F*np.sin(np.minimum(bounds["theta_bound"]*tube_experiment.LIN_THETA, np.pi)/2)
                lateral = np.where(np.isfinite(bounds["e_bound"]), bounds["e_bound"]*tube_experiment.LIN_E, 1e6)
            for name, config in configurations.items():
                horizon = 0.
                if inputs_plan is not None:
                    prediction = predict_snapshot(objects, config, 6.4)
                    horizon = tube_experiment.hc_with_inflation(plan, prediction, footprint,
                        tube_experiment.RHO_LON+rotation, lateral+rotation)[0]
                rows.append(dict(clip_id=clip, tick=int(tick), model=name, horizon_s=float(horizon)))
        print(f"horizon comparison {clip}", flush=True)
    frame = pd.DataFrame(rows)
    frame.to_parquet(out / "horizons.parquet", index=False)
    summary = {name: dict(plans=len(group), median_s=float(group.horizon_s.median()),
                         mean_s=float(group.horizon_s.mean()), zero_fraction=float((group.horizon_s == 0).mean()),
                         below_1p2_fraction=float((group.horizon_s < 1.2).mean()),
                         below_2_fraction=float((group.horizon_s < 2).mean()))
               for name, group in frame.groupby("model")}
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    metadata["complete"] = True
    metadata["artifacts"] = {p.name: sha256(p) for p in out.iterdir() if p.name != "meta.json"}
    (out / "meta.json").write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    run(parser.parse_args().out)
