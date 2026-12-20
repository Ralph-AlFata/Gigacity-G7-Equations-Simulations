import numpy as np
import pytest

from horizon_pipeline.directional import directional_hits, rotation_support
from horizon_pipeline.horizon.occupancy import OccupancyConfig, predict_snapshot
from test_occupancy import snapshot

FP = dict(x_min=-1., x_max=3.6, y_min=-1., y_max=1.)


def test_support_encloses_dense_rotations_and_attains_the_maximum():
    rng = np.random.default_rng(51)
    directions = rng.normal(size=(100, 2))
    for theta in (0., .01, .4, 1.7, np.pi, 4.):
        angles = np.linspace(-theta, theta, 10001)
        points = np.concatenate([np.c_[x * np.cos(angles) - y * np.sin(angles),
                                       x * np.sin(angles) + y * np.cos(angles)]
                                 for x in (-1., 3.6) for y in (-1., 1.)])
        truth = (directions @ points.T).max(axis=1)
        support = rotation_support(*directions.T, FP, theta)
        assert (support >= truth - 1e-12).all()
        np.testing.assert_allclose(support, truth, atol=2e-6)


def test_directional_padding_removes_a_false_forward_overlap():
    prediction = predict_snapshot(snapshot(x=6.4, class_group="static", vx=0.), OccupancyConfig(), 0.)
    xy, yaw, tau = np.zeros((1, 2)), np.zeros(1), np.zeros(1)
    assert prediction.hit(xy + [1.3, 0], yaw, tau, 2.3 + .8, 1.8).item()
    assert not directional_hits(prediction, xy, yaw, tau, FP, [0.], [.2], 0.).item()


def test_no_sampled_true_overlap_is_removed():
    rng = np.random.default_rng(52)
    theta, lateral, longitudinal = .3, .4, .2
    for _ in range(80):
        x, y = rng.uniform(-4, 7), rng.uniform(-4, 4)
        pred = predict_snapshot(snapshot(x=x, y=y, yaw=rng.uniform(-np.pi, np.pi),
                                         class_group="static", vx=0.), OccupancyConfig(), 0.)
        hit = directional_hits(pred, np.zeros((1, 2)), np.zeros(1), np.zeros(1), FP,
                               [lateral], [theta], longitudinal).item()
        angles = rng.uniform(-theta, theta, 500)
        rear = np.c_[rng.uniform(-longitudinal, longitudinal, 500), rng.uniform(-lateral, lateral, 500)]
        center = rear + 1.3 * np.c_[np.cos(angles), np.sin(angles)]
        sampled = pred.hit(center, angles, np.zeros(500), 2.3, 1.)
        if sampled.any():
            assert hit


def test_touching_is_contact_and_negative_uncertainty_is_rejected():
    pred = predict_snapshot(snapshot(x=5.9, class_group="static", vx=0.), OccupancyConfig(), 0.)
    args = pred, np.zeros((1, 2)), np.zeros(1), np.zeros(1), FP
    assert directional_hits(*args, [0.], [0.], 0.).item()
    with pytest.raises(ValueError):
        directional_hits(*args, [-1.], [0.])


@pytest.mark.parametrize("group", ["static", "vru"])
def test_invalid_heading_and_off_grid_times_are_rejected(group):
    pred = predict_snapshot(snapshot(class_group=group), OccupancyConfig(), .1)
    with pytest.raises(ValueError, match="heading"):
        directional_hits(pred, np.zeros((1, 2)), np.zeros(1), np.zeros(1), FP, [0.], [np.nan])
    with pytest.raises(ValueError, match="grid"):
        directional_hits(pred, np.zeros((1, 2)), np.zeros(1), np.array([.015]), FP, [0.], [0.])
