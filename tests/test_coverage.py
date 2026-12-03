"""Known body-containment, truth-censoring and artifact-regression cases."""

import json

import numpy as np
import pandas as pd
import pytest

from horizon_pipeline.horizon.occupancy import OccupancyConfig, predict_snapshot
from horizon_pipeline.validation.coverage import body_excess, evaluate_snapshot, origin_accounting, window_outcomes
from horizon_pipeline.validation.run_coverage import counts, run


def scene_track(kind="straight", count=65):
    t = np.arange(count) / 10
    velocity = 5.0
    x = velocity * t
    y = np.zeros(count)
    yaw = np.zeros(count)
    if kind == "accelerating":
        x = velocity*t + .5*3*t**2
    if kind == "braking":
        stopped = np.minimum(t, 1)
        x = velocity*stopped - .5*5*stopped**2
    if kind == "turning":
        yaw = .5*t
        x, y = 10*np.sin(yaw), 10*(1-np.cos(yaw))
    return pd.DataFrame(dict(tick=np.arange(count), t_s=t, track_id="car", class_group="vehicle",
                             label_class="automobile", x=x, y=y, yaw=yaw, length=4., width=2., vx=velocity,
                             vy=0., speed=velocity, distance=10., gap_s=0., in_scene=True))


def protocol():
    return dict(max_horizon_s=6.4, numerical_tolerance_m=1e-6, horizons_s=[0, .5, 1, 2, 6.4])


def evaluate(objects, model="foreseeable"):
    origin = objects[objects.tick == 0]
    prediction = predict_snapshot(origin, OccupancyConfig(model))
    return evaluate_snapshot(origin, prediction, objects.set_index(["track_id", "tick"]),
                             objects.groupby("track_id").tick.max(), 64, protocol())


@pytest.mark.parametrize("motion", ["straight", "accelerating", "braking"])
def test_analytic_longitudinal_motion_is_contained(motion):
    offsets, origins = evaluate(scene_track(motion))
    assert offsets.contained.all()
    assert origins.outcome_2s.item() == "success"
    assert pd.isna(origins.first_exit_upper_s.item())


def test_turn_exits_heading_line_but_fits_physical_envelope():
    _, lane = evaluate(scene_track("turning"))
    _, physical = evaluate(scene_track("turning"), "physical")
    assert lane.outcome_2s.item() == "failure"
    assert lane.first_exit_upper_s.item() < 2
    assert physical.outcome_2s.item() == "success"
    assert lane.manoeuvre.item() == "ambiguous_heading_flip"  # >150 degrees over full 6.4s


def test_center_inside_with_protruding_corner_fails():
    origin = scene_track().iloc[:1].assign(vx=0., class_group="static")
    prediction = predict_snapshot(origin, OccupancyConfig(), 0)
    result = body_excess(prediction, [0], np.array([[[0., 0.]]]), np.array([[np.pi/4]]),
                         np.array([[4.]]), np.array([[2.]]))
    assert result["lateral_excess_m"].item() > .8


def test_disk_body_must_be_in_both_disks():
    origin = scene_track().iloc[:1].assign(class_group="vru", vx=0.)
    prediction = predict_snapshot(origin, OccupancyConfig(), 1)
    result = body_excess(prediction, [1], np.array([[[2., 0.]]]), np.array([[0.]]),
                         np.array([[4.]]), np.array([[2.]]))
    assert result["radial_excess_m"].item() > 0
    assert result["longitudinal_excess_m"].item() == 0


def test_missing_gap_and_track_ending_remain_unknown():
    objects = scene_track(count=21).drop(index=5)
    objects.loc[objects.tick == 10, "gap_s"] = .3
    offsets, origins = evaluate(objects)
    assert offsets.loc[offsets.tau_s == .5, "truth_status"].item() == "missing_tick"
    assert offsets.loc[offsets.tau_s == 1, "truth_status"].item() == "label_gap"
    assert offsets.loc[offsets.tau_s == 2.1, "truth_status"].item() == "track_end"
    assert origins.outcome_2s.item() == "unknown"
    assert not origins.complete_2s.item()
    assert offsets.loc[offsets.tau_s == 1, "including_gaps_excess_m"].notna().item()


def test_missing_earlier_truth_cannot_hide_later_failure():
    objects = scene_track("turning").drop(index=1)
    _, origins = evaluate(objects)
    assert origins.outcome_2s.item() == "failure"
    assert origins.first_exit_lower_s.item() == 0
    assert not origins.complete_2s.item()


def test_future_changes_affect_outcome_without_changing_prediction():
    original = scene_track()
    changed = original.copy()
    changed.loc[changed.tick > 0, "y"] += 5
    a = predict_snapshot(original.iloc[:1], OccupancyConfig())
    b = predict_snapshot(changed.iloc[:1], OccupancyConfig())
    np.testing.assert_array_equal(a.Lam, b.Lam)
    assert evaluate(original)[1].outcome_2s.item() == "success"
    assert evaluate(changed)[1].outcome_2s.item() == "failure"


def test_origin_accounting_retains_independent_flags():
    objects = scene_track(count=3).assign(tick=0)
    objects.loc[0, "vx"] = np.nan
    objects.loc[1, "in_scene"] = False
    objects.loc[2, "length"] = -1
    fp = dict(x_min=-1, x_max=3, y_max=1)
    result = origin_accounting(objects, pd.Series(dict(x=0., y=0., yaw=0.)), fp)
    assert result.status.tolist() == ["missing_velocity", "unobserved", "invalid_geometry"]
    assert len(result) == 3


def test_no_truth_is_unknown_and_known_failure_is_retained():
    support = np.array([[False, False], [False, True], [True, True]])
    excess = np.array([[np.nan, np.nan], [np.nan, 1], [0, 0]])
    complete, failed, outcome = window_outcomes(support, excess, np.array([0, .1]), .1, 1e-6)
    assert outcome.tolist() == ["unknown", "failure", "success"]
    assert complete.tolist() == [False, False, True]


@pytest.mark.parametrize("model_entry", ["foreseeable", {"name": "ball_trial", "config": {
    "model": "acceleration_ball", "version": "cartesian-v1", "acceleration_mps2": 5.}}])
def test_end_to_end_saved_records_reproduce_summary(tmp_path, model_entry):
    root = tmp_path / "scene" / "example" / "offline"
    root.mkdir(parents=True)
    objects = scene_track(count=21)
    objects.to_parquet(root / "objects.parquet", index=False)
    ego = objects[["tick", "t_s", "x", "y", "yaw"]].copy()
    ego.x = -20
    ego.to_parquet(root / "ego.parquet", index=False)
    (root / "meta.json").write_text(json.dumps(dict(rate_hz=10, clip_id="example",
        ego=dict(footprint=dict(x_min=-1, x_max=3, y_max=1)))))
    config = protocol() | dict(development_clips=["example"], reserved_evaluation_clips=[],
                              rate_hz=10, origin_stride_ticks=1, models=[model_entry],
                              bootstrap_seed=1, bootstrap_replicates=10, sensitivity_allowance_m=[.1, .3])
    config_path = tmp_path / "protocol.json"
    config_path.write_text(json.dumps(config))
    output = tmp_path / "output"
    summary = run(config_path, tmp_path / "scene", output)
    meta = json.loads((output / "meta.json").read_text())
    assert meta["complete"] and meta["artifacts"]
    model_name = model_entry if isinstance(model_entry, str) else model_entry["name"]
    origins = pd.read_parquet(output / f"example.{model_name}.origins.parquet")
    expected = counts(origins, 2)
    actual = next(x for x in summary["results"] if x["horizon_s"] == 2 and x["subset"] == "raw")
    for key, value in expected.items():
        assert actual[key] == value
    assert actual["complete_windows"] == 1
    assert actual["unknown_windows"] == 20
    offsets = pd.read_parquet(output / f"example.{model_name}.offsets.parquet")
    assert len(offsets) == 21*65
    assert offsets.truth_status.value_counts()["clip_end"] > 0
    from horizon_pipeline.validation.audit_coverage import audit
    assert audit(output)["origin_horizon_comparisons"] == 21 * len(config["horizons_s"])
    from horizon_pipeline.validation.inspect_coverage import export_case
    inspection = tmp_path / "inspection"
    inspection.mkdir()
    selected = origins.iloc[0]
    # The exporter compares the models present in the frozen run configuration.
    item = export_case(output, tmp_path / "scene", selected, inspection)
    assert (inspection / item["figure"]).stat().st_size > 1000
    assert (inspection / item["recording"]).stat().st_size > 1000
    with pytest.raises(FileExistsError):
        run(config_path, tmp_path / "scene", output)
