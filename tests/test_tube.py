"""T028: the ego's tracking tube (horizon_pipeline/horizon/tube.py)."""

import numpy as np
import pytest

from horizon_pipeline.horizon.tube import Disturbances, PurePursuit, Steering, TubeModel, plan_curvature_input

PP = PurePursuit(k_s=1.0, L_min=3.0, L_max=25.0)
XU = Steering(delay_s=0.2, lag_s=0.2)
DIST = Disturbances(n_e=0.1, n_theta=0.01, w_a=0.001)


def test_plant_at_standstill_only_the_lag_acts():
    m = TubeModel(PP, XU, DIST, dt=0.05)
    Ad, Bd = m.plant(0.0)
    a = np.exp(-0.05 / 0.2)
    assert np.allclose(Ad, np.diag([1.0, 1.0, a]))
    assert np.allclose(Bd, [0.0, 0.0, 1.0 - a])


def test_delay_line_delays_by_whole_steps():
    m = TubeModel(PP, XU, DIST, dt=0.05)
    assert m.n_delay == 4 and m.n_state == 7
    assert TubeModel(PP, Steering(0.24, 0.27), DIST).n_delay == 5  # rounded up: conservative


def test_no_disturbance_no_error():
    m = TubeModel(PP, XU, Disturbances(0.0, 0.0, 0.0))
    out = m.tube(np.full(100, 8.0))
    assert np.allclose(out["e_bound"], 0) and np.allclose(out["theta_bound"], 0)


@pytest.mark.parametrize("v0", [3.0, 8.0, 13.0])
def test_bound_contains_every_simulated_linear_trajectory(v0):
    """Random admissible initial errors and disturbance sequences never leave the bound."""
    rng = np.random.default_rng(0)
    m = TubeModel(PP, XU, DIST)
    K = 128
    v = v0 + 2.0 * np.sin(np.linspace(0, 3, K))  # a varying speed profile
    w_ref = 0.002 * np.cos(np.linspace(0, 5, K))
    out = m.tube(v, w_ref)
    d, n, nd = DIST, m.n_state, m.n_delay
    for _ in range(200):
        X = np.zeros(n)
        X[:3] = rng.uniform(-1, 1, 3) * [d.n_e, d.n_theta, d.w_a]
        for k in range(K):
            A, En, Ew = m.step(v[k])
            noise = rng.choice([-1.0, 1.0], 2) * [d.n_e, d.n_theta]
            X = A @ X + En @ noise + Ew * (w_ref[k] + rng.uniform(-1, 1) * d.w_a)
            assert abs(X[0]) <= out["e_bound"][k + 1] + 1e-12
            assert abs(X[1]) <= out["theta_bound"][k + 1] + 1e-12


def test_bound_is_attained():
    """The bound is tight: the disturbance with the signs of the generators reaches it."""
    m = TubeModel(PP, XU, DIST)
    K, v = 60, np.full(60, 8.0)
    out = m.tube(v)
    # rebuild the generators of e at step K and drive every disturbance to the matching sign
    mats = [m.step(v[k]) for k in range(K)]
    n, nd, d = m.n_state, m.n_delay, DIST
    def response(noise_seq, wa_seq, x0):
        X = x0.copy()
        for k, (A, En, Ew) in enumerate(mats):
            X = A @ X + En @ noise_seq[k] + Ew * wa_seq[k]
        return X[0]
    # sensitivities by finite superposition (the system is linear)
    base = np.zeros(n)
    sens_n = np.zeros((K, 2)); sens_w = np.zeros(K); sens_x = np.zeros(n)
    for k in range(K):
        for j in range(2):
            z = np.zeros((K, 2)); z[k, j] = 1.0
            sens_n[k, j] = response(z, np.zeros(K), base)
        z = np.zeros(K); z[k] = 1.0
        sens_w[k] = response(np.zeros((K, 2)), z, base)
    for i in range(n):
        x0 = np.zeros(n); x0[i] = 1.0
        sens_x[i] = response(np.zeros((K, 2)), np.zeros(K), x0)
    box0 = np.concatenate([[d.n_e, d.n_theta, d.w_a], np.zeros(nd)])
    worst = (np.abs(sens_n) * [d.n_e, d.n_theta]).sum() + np.abs(sens_w).sum() * d.w_a + (np.abs(sens_x) * box0).sum()
    assert out["e_bound"][K] == pytest.approx(worst, rel=1e-9)


def test_short_lookahead_with_delay_is_unstable():
    """T025's negative control: k = 0.46 s with a 0.2 s delay and 0.2 s lag oscillates at 10 m/s."""
    m = TubeModel(PurePursuit(0.46, 3.0, 25.0), XU, DIST)
    assert m.gain_table([10.0])[0]["spectral_radius"] > 1.0
    stable = TubeModel(PP, XU, DIST).gain_table([10.0])[0]
    assert stable["spectral_radius"] < 1.0 and np.isfinite(stable["e_n_e"])


def test_curvature_input_vanishes_on_a_circle():
    """On a constant-curvature path, pure pursuit's feed-forward asks for exactly the path's curvature."""
    m = TubeModel(PP, XU, DIST)
    R, v = 20.0, 5.0
    tau = np.arange(0, 6.41, 0.1)
    ang = v * tau / R
    xy = np.c_[R * np.sin(ang), R * (1 - np.cos(ang))]
    vv, w = plan_curvature_input(tau, xy, ang, m)
    assert np.allclose(vv, v, rtol=1e-4)  # chords are a hair shorter than the arc
    inner = slice(m.n_delay + 1, len(w) - 60)  # away from the start (delay) and the end (straight extension)
    # the goal sits at arc length L (not chord length L): u_ff = (2/L²) R (1 − cos(L/R)) ≈ (1 − L²/(12R²))/R,
    # a 0.5 % residual; the curvature is estimated from the points to about 1 %
    assert np.abs(w[inner]).max() < 0.02 / R


def test_band_limited_noise_bound_contains_simulations_and_is_smaller():
    """Band-limited localisation error: the bound still contains every admissible trajectory, and it is
    smaller than the white (worst-case) one, because the error can no longer flip every step."""
    rng = np.random.default_rng(1)
    slow = Disturbances(DIST.n_e, DIST.n_theta, DIST.w_a, noise_time_constant_s=1.0)
    m, mw = TubeModel(PP, XU, slow), TubeModel(PP, XU, DIST)
    K, v = 128, np.full(128, 8.0)
    out = m.tube(v)
    assert out["e_bound"][-1] < mw.tube(v)["e_bound"][-1]
    n, nd = m.n_state, m.n_delay
    for _ in range(200):
        X = np.zeros(n)
        n0 = rng.uniform(-1, 1, 2) * [slow.n_e, slow.n_theta]
        X[:2] = -n0  # true error = measured (0) − localisation error
        X[2] = rng.uniform(-1, 1) * slow.w_a
        X[3 + nd:] = n0
        for k in range(K):
            A, En, Ew = m.step(v[k])
            xi = rng.choice([-1.0, 1.0], 2) * [slow.n_e, slow.n_theta]
            X = A @ X + En @ xi + Ew * rng.uniform(-1, 1) * slow.w_a
            assert abs(X[0]) <= out["e_bound"][k + 1] + 1e-12
            assert abs(X[3 + nd]) <= slow.n_e + 1e-12  # the filtered error never leaves its box
