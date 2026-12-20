"""Exercise the workflow with real reference import and solver, including failed runs."""

import json

import numpy as np
import pandas as pd
import pytest

from horizon_pipeline.pipeline import main
from horizon_pipeline.reference.alpamayo import loader_frame, write_snapshot
from test_alpamayo import CLIP, run_dir, scene_dir, synthetic_ego


def inputs(tmp_path):
    ego = synthetic_ego()
    scene = scene_dir(tmp_path, ego, "offline")
    meta = json.loads((scene / "meta.json").read_text())
    meta["ego"] = {"footprint": {"x_min": -1., "x_max": 3.6, "y_min": -1., "y_max": 1.}}
    (scene / "meta.json").write_text(json.dumps(meta))
    pd.DataFrame({"tick": ego.tick, "track_id": "car", "x": ego.x + 30., "y": ego.y,
                  "vx": 0., "vy": 0., "length": 4., "width": 2., "in_scene": True}).to_parquet(scene / "objects.parquet")
    return ego, scene


def arguments(tmp_path):
    return ["--clips", CLIP, "--scenes", str(tmp_path / "scene"), "--out", str(tmp_path / "output")]


@pytest.mark.parametrize("import_model", [False, True])
def test_reference_to_horizons_and_manifest(tmp_path, import_model):
    ego, scene = inputs(tmp_path)
    args = arguments(tmp_path)
    expected = len(ego)
    if import_model:
        snapshots = run_dir(tmp_path, ego_source="offline")
        xyz, rot = loader_frame(ego, 20)
        write_snapshot(snapshots, CLIP, 2_000_000,
                       np.repeat(xyz[None], 3, axis=0), np.repeat(rot[None], 3, axis=0))
        args += ["--alpamayo-from", str(snapshots.parent)]
        expected = 3
    assert main(args) == 0
    manifest = json.loads((tmp_path / "output/manifest.json").read_text())
    assert manifest["complete"] and manifest["status"] == "complete"
    assert manifest["source_hashes"] and manifest["runs"][0]["artifacts"]
    result = pd.read_parquet(manifest["runs"][0]["results"] + "/horizons.parquet")
    assert len(result) == expected
    assert (result.n_in_scene == 1).all()
    assert (result.H_s < result.T_cap_s).any()
    if import_model:
        assert list(result["sample"]) == [0, 1, 2]
    before = (tmp_path / "output/manifest.json").read_bytes()
    assert main(args) == 1  # refuses overwrite, preserving original evidence
    assert (tmp_path / "output/manifest.json").read_bytes() == before


def test_missing_visibility_is_a_failed_run_not_an_empty_scene(tmp_path):
    _, scene = inputs(tmp_path)
    objects = pd.read_parquet(scene / "objects.parquet")
    objects["in_scene"] = pd.NA
    objects.to_parquet(scene / "objects.parquet")
    assert main(arguments(tmp_path)) == 1
    manifest = json.loads((tmp_path / "output/manifest.json").read_text())
    assert not manifest["complete"] and manifest["status"] == "failed"
    assert "visibility" in manifest["error"]
    assert manifest["runs"][0]["stage"] == "scene"


def test_missing_raw_inputs_record_the_failed_stage(tmp_path):
    assert main(["--clips", CLIP, "--raw", str(tmp_path / "missing"),
                 "--out", str(tmp_path / "output")]) == 1
    manifest = json.loads((tmp_path / "output/manifest.json").read_text())
    assert not manifest["complete"] and manifest["runs"][0]["stage"] == "scene"


def test_mismatched_model_ego_source_fails_import(tmp_path):
    inputs(tmp_path)
    run_dir(tmp_path, ego_source="online")
    assert main(arguments(tmp_path) + ["--alpamayo-from", str(tmp_path / "alpamayo")]) == 1
    manifest = json.loads((tmp_path / "output/manifest.json").read_text())
    assert not manifest["complete"] and manifest["runs"][0]["stage"] == "reference"
