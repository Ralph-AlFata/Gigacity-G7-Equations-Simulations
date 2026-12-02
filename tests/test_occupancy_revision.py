"""Regressions for vector velocity, reverse motion, and raw observation cutoffs."""

import numpy as np
import pandas as pd
import pytest
from scipy.spatial.transform import Rotation

from horizon_pipeline.horizon.occupancy import OccupancyConfig, predict_snapshot
from horizon_pipeline.scene.build import Track
from horizon_pipeline.validation.coverage import body_excess
from horizon_pipeline.validation.snapshot_audit import past_velocity


def car(**changes):
    row = dict(track_id="car", tick=0, x=0., y=0., yaw=0., length=4., width=2.,
               vx=0., vy=2., class_group="vehicle")
    return pd.DataFrame([row | changes])


def test_acceleration_ball_contains_vector_motion_rotation_and_reverse():
    config = OccupancyConfig(model="acceleration_ball", version="cartesian-v1", acceleration_mps2=3.5)
    prediction = predict_snapshot(car(), config, 2.)
    time = np.arange(21) / 10
    # Accelerating backwards while retaining measured lateral velocity.
    xy = np.stack([-.5 * 3.5 * time**2, 2*time], axis=-1)[None]
    shape = (1, len(time))
    result = body_excess(prediction, time, xy, time[None], np.full(shape, 4.), np.full(shape, 2.))
    assert not result["excess_m"].any()
    assert prediction.hit(np.array([[0., 4.]]), np.array([0.]), np.array([2.]), 2., 1.).item()
    assert not prediction.hit(np.array([[100., 100.]]), np.array([0.]), np.array([2.]), 2., 1.).item()
    # Arbitrary future-only columns cannot influence the prediction.
    changed = predict_snapshot(car(future_vx=1000), config, 2.)
    np.testing.assert_array_equal(prediction.wv, changed.wv)


def test_revision_adds_lateral_and_reverse_allowances_without_shrinking():
    base = predict_snapshot(car(vx=.1), OccupancyConfig(model="foreseeable_turn"), 2.)
    lateral = predict_snapshot(car(vx=.1), OccupancyConfig(model="lateral_turn", version="state-v1"), 2.)
    revised = predict_snapshot(car(vx=.1), OccupancyConfig(model="state_turn", version="state-v1"), 2.)
    np.testing.assert_allclose(lateral.Lam[0, -1] - base.Lam[0, -1], 4.)
    np.testing.assert_allclose(revised.Lm[0, -1] - base.Lm[0, -1], -3.)
    assert (revised.Lm <= base.Lm).all()
    assert (revised.Lam >= base.Lam).all()


def test_raw_velocity_cutoff_and_missing_history():
    times = np.array([0, 100_000, 200_000, 300_000])
    points = np.c_[times / 1e6, np.zeros((4, 2))]
    track = Track(times, points, Rotation.identity(4), np.ones((4, 3)), np.full(4, "automobile"))
    estimate = past_velocity(track, 250_000, .1)
    assert estimate["vx"] == pytest.approx(1.)
    assert estimate["last_sighting_us"] == 200_000
    assert estimate["x"] == pytest.approx(.25)
    track.xyz[-1] = 1e9
    assert past_velocity(track, 250_000, .1) == estimate
    assert past_velocity(track, 50_000, .1) is None


@pytest.mark.parametrize("value", [None, -1., float("nan"), float("inf")])
def test_invalid_acceleration_bound_rejected(value):
    with pytest.raises(ValueError, match="acceleration"):
        OccupancyConfig(model="acceleration_ball", version="cartesian-v1", acceleration_mps2=value).effective()
