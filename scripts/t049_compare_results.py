"""Create the reproducible development comparison and figures from completed runs."""

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from horizon_pipeline.raw.store import sha256
from horizon_pipeline.validation.run_coverage import counts

RUNS = dict(baseline="t019-coverage-v1", revision="t049-revision-v1", uncertainty="t049-state-uncertainty-v1",
            raw_short="t049-raw-short-v1", raw_long="t049-raw-long-v1", state_raw_short="t049-state-raw-short-v1")


def run(results_root, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out.mkdir(parents=True, exist_ok=False)
    evidence, frames = dict(runs={}, primary=[], matched_velocity=[], cases=[], fixed_cohort=[]), {}
    cases = pd.read_csv("docs/validation/object_coverage_cases.csv", dtype={"track_id": str})
    keys = ["clip_id", "track_id", "origin_tick"]
    for label, directory in RUNS.items():
        root = results_root / directory / "object_coverage"
        meta = json.loads((root / "meta.json").read_text())
        if not meta["complete"]:
            raise ValueError(f"incomplete run {root}")
        summary = json.loads((root / "summary.json").read_text())
        if sha256(root / "summary.json") != meta["artifacts"]["summary.json"]:
            raise ValueError(f"summary changed {root}")
        evidence["runs"][label] = dict(meta_sha256=sha256(root / "meta.json"), code=meta["code"],
                                     configurations=meta["configurations"], inputs=meta["inputs"],
                                     accounting=summary["accounting"])
        for record in summary["results"]:
            if record["population"] == "vehicle" and record["subset"] == "raw" and record["horizon_s"] == 2:
                evidence["primary"].append(dict(run=label, **record))
                model = record["model"]
                paths = list(root.glob(f"*.{model}.origins.parquet"))
                for path in paths:
                    if sha256(path) != meta["artifacts"][path.name]:
                        raise ValueError(f"origin artifact changed {path}")
                frame = pd.concat([pd.read_parquet(p) for p in paths], ignore_index=True)
                frame = frame[frame.class_group == "vehicle"].set_index(keys)
                frames[(label, model)] = frame
                common = frame[frame["complete_6.4s"]]
                evidence["fixed_cohort"].append(dict(run=label, model=model, origins=len(common),
                    rates={f"{h:g}": float((common[f"outcome_{h:g}s"] == "failure").mean())
                           for h in meta["protocol"]["horizons_s"]}))
                for case in cases.itertuples():
                    key = (case.clip_id, case.track_id, case.origin_tick)
                    if key in frame.index:
                        row = frame.loc[key]
                        evidence["cases"].append(dict(run=label, model=model, clip_id=case.clip_id,
                            track_id=case.track_id, origin_tick=int(case.origin_tick),
                            outcome_2s=row.outcome_2s, max_excess_2s_m=float(row.max_excess_2s_m),
                            outcome_6p4s=row["outcome_6.4s"], max_excess_6p4s_m=float(row["max_excess_6.4s_m"])))
    for (label, model), frame in frames.items():
        if "raw" not in label:
            continue
        scene_label = "uncertainty" if label == "state_raw_short" else "revision"
        original = frames[(scene_label, model)]
        common = original.index.intersection(frame.index)
        evidence["matched_velocity"].append(dict(run=label, model=model, common_origins=len(common),
            scene_velocity=counts(original.loc[common], 2), raw_velocity=counts(frame.loc[common], 2)))
    horizon_root = results_root / "t049-horizons-v1"
    horizon_meta = json.loads((horizon_root / "meta.json").read_text())
    if not horizon_meta["complete"]:
        raise ValueError("horizon comparison incomplete")
    for name, expected in horizon_meta["artifacts"].items():
        if sha256(horizon_root / name) != expected:
            raise ValueError("horizon artifact changed")
    evidence["horizons"] = json.loads((horizon_root / "summary.json").read_text())
    evidence["horizon_metadata_sha256"] = sha256(horizon_root / "meta.json")
    evidence["source_sha256"] = sha256(Path(__file__))
    (out / "comparison.json").write_text(json.dumps(evidence, indent=2, allow_nan=False) + "\n")
    main = [x for x in evidence["primary"] if x["run"] in {"baseline", "revision", "uncertainty"}]
    names = {"foreseeable": "Heading-line", "physical": "Physical turning", "foreseeable_turn": "Original turning",
             "state_turn": "State-aware", "state_turn_v1": "State-aware, velocity ±1",
             "state_turn_p0p5_v1": "State-aware, position ±0.5 / velocity ±1"}
    figure, axes = plt.subplots(1, 2, figsize=(12, 5), constrained_layout=True)
    for record in main:
        name = record["model"]
        color = "#177a65" if name.startswith("state_turn") else "#526b90"
        axes[0].scatter(record["median_area_m2"], 100*record["complete_failure_rate"], color=color, s=45)
        if name in names:
            axes[0].annotate({"state_turn_v1": "Larger velocity bound", "state_turn_p0p5_v1": "Larger position bound"}.get(name, names[name]), (record["median_area_m2"], 100*record["complete_failure_rate"]),
                             xytext=(5, 5), textcoords="offset points", fontsize=8)
    axes[0].set(xlabel="Median region area at 2 s (m²)", ylabel="Joint failure through 2 s (%)",
                yscale="log", xscale="log", title="42,888 complete development windows", xlim=(45, 3000))
    chosen = ["foreseeable", "foreseeable_turn", "physical", "state_turn", "state_turn_v1", "state_turn_p0p5_v1"]
    for name in chosen:
        entry = next(x for x in evidence["fixed_cohort"] if x["model"] == name and x["run"] in {"baseline", "revision", "uncertainty"})
        horizons = [float(h) for h in entry["rates"]]
        axes[1].plot(horizons, [100*v for v in entry["rates"].values()], marker="o", label=names[name])
    axes[1].set(xlabel="Window duration (s)", ylabel="Joint failure (%)", yscale="symlog", ylim=(0, 30),
                title="Same 24,559 complete 6.4-second windows")
    axes[1].legend(fontsize=8)
    for axis in axes:
        axis.grid(alpha=.2)
    figure.savefig(out / "revision-tradeoff.png", dpi=170)
    plt.close(figure)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results-root", type=Path, default=Path("results"))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    run(args.results_root, args.out)
