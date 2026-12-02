"""Recompute window outcomes from saved offset records and verify artifact hashes.

    python -m horizon_pipeline.validation.audit_coverage results/t019-coverage-v1/object_coverage
"""

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

from horizon_pipeline.raw.store import sha256


def audit(root: Path) -> dict:
    metadata = json.loads((root / "meta.json").read_text())
    if not metadata["complete"]:
        raise ValueError("cannot audit an incomplete run")
    for name, expected in metadata["artifacts"].items():
        if sha256(root / name) != expected:
            raise ValueError(f"artifact hash mismatch for {name}")
    comparisons, samples = 0, 0
    for path in sorted(root.glob("*.offsets.parquet")):
        offsets = pd.read_parquet(path, columns=["track_id", "origin_tick", "tau_s", "truth_status", "excess_m"])
        origins = pd.read_parquet(path.with_name(path.name.replace(".offsets.", ".origins.")))
        origins = origins.set_index(["track_id", "origin_tick"])
        samples += len(offsets)
        for horizon in metadata["protocol"]["horizons_s"]:
            part = offsets[offsets.tau_s <= horizon + 1e-9].copy()
            part["support"] = part.truth_status == "supported"
            part["failure"] = part.support & (part.excess_m > metadata["protocol"]["numerical_tolerance_m"])
            group = part.groupby(["track_id", "origin_tick"])
            complete = group.support.all().reindex(origins.index)
            failure = group.failure.any().reindex(origins.index)
            outcome = np.where(failure, "failure", np.where(complete, "success", "unknown"))
            np.testing.assert_array_equal(origins[f"complete_{horizon:g}s"], complete)
            np.testing.assert_array_equal(origins[f"outcome_{horizon:g}s"], outcome)
            comparisons += len(origins)
    return dict(all_artifact_hashes_match=True, offset_records=samples,
                origin_horizon_comparisons=comparisons, source_run_meta_sha256=sha256(root / "meta.json"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.run), indent=2))


if __name__ == "__main__":
    main()
