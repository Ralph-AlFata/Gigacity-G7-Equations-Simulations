"""Regression protection for extracting the T024 API, including T025 injection."""

import numpy as np
import pandas as pd
import pytest

from horizon_pipeline.horizon.occupancy import OccupancyConfig, predict_snapshot, vehicle_envelopes
from scripts import t024_real_data_horizons as prototype


def snapshot(**changes):
    row = dict(tick=10, track_id="car", x=0.0, y=0.0, yaw=0.0,
               length=4.0, width=2.0, vx=5.0, vy=0.0, class_group="vehicle")
    row.update(changes)
    return pd.DataFrame([row])


@pytest.mark.parametrize("model", ["foreseeable", "physical", "foreseeable_turn"])
def test_origin_and_short_window(model):
    config = OccupancyConfig(model)
    prediction = predict_snapshot(snapshot(), config, 0.0)
    assert prediction.Lm.shape == (1, 1)
    assert prediction.Lm[0, 0] <= -2 and prediction.Lp[0, 0] >= 2
    assert prediction.Lam[0, 0] >= 1
    assert prediction.config_hash == config.config_hash
    assert prediction.track_ids.tolist() == ["car"]


def test_reverse_axis_and_stopped_vehicle():
    forward = predict_snapshot(snapshot(), OccupancyConfig())
    reverse = predict_snapshot(snapshot(yaw=np.pi), OccupancyConfig())
    np.testing.assert_allclose(forward.u, reverse.u, atol=1e-14)
    np.testing.assert_allclose(forward.Lm, reverse.Lm)
    stopped = snapshot(vx=0.0)
    moving_allowed = predict_snapshot(stopped, OccupancyConfig())
    yielding = predict_snapshot(stopped, OccupancyConfig(yield_stopped=True))
    assert moving_allowed.Lp[0, -1] > yielding.Lp[0, -1]
    assert yielding.static.item()


def test_prototype_injection_is_preserved(monkeypatch):
    calls = []

    def custom(v, l, w, parameters):
        calls.append(len(v))
        return vehicle_envelopes(v, l, w, parameters)

    monkeypatch.setattr(prototype, "vehicle_envelopes", custom)
    old = prototype.Scene(snapshot(), prototype.make_sets()["foreseeable"])
    new = predict_snapshot(snapshot(), OccupancyConfig())
    assert calls == [1]
    np.testing.assert_allclose(old.Lam[:, :641], new.Lam)


def test_future_tags_are_unused_and_multiple_origins_rejected():
    config = OccupancyConfig()
    original = predict_snapshot(snapshot(), config)
    changed = predict_snapshot(snapshot(future_x=100000.0, manoeuvre="turn"), config)
    np.testing.assert_array_equal(original.Lp, changed.Lp)
    with pytest.raises(ValueError, match="one origin"):
        predict_snapshot(pd.concat([snapshot(), snapshot(tick=11)]), config)
    with pytest.raises(ValueError, match="finite state"):
        predict_snapshot(snapshot(vx=np.nan), config)
    with pytest.raises(ValueError, match="integration grid"):
        predict_snapshot(snapshot(), config, 0.005)


def test_frozen_straight_reference_values():
    # Analytic acceleration upper displacement is v_hi(0)*t + .5*a*t².
    cfg = OccupancyConfig(eps_p=0, eps_v=0, eps_psi=0)
    region = predict_snapshot(snapshot(), cfg, 2.0)
    assert region.Lp[0, -1] == pytest.approx(2 + 5*2 + .5*3.5*4)
    assert region.Lm[0, -1] == pytest.approx(5**2/(2*10) - 2)
    assert region.Lam[0, -1] == pytest.approx(1 + .5*.2*4 + .1)
