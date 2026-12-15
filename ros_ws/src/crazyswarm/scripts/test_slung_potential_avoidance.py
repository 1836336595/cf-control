"""Null-space potential and transport yaw-integral regressions."""

from dataclasses import replace
import math

import numpy as np
import pytest

from slung_load_controller import SlungLoadController
from slung_potential_avoidance import (
    NullSpacePotentialFilter, independent_repulsion_acceleration,
)
from test_slung_reference_cascade import _config, _rotation


def _controller(mode="potential_ch7", **potential):
    cfg = replace(_config(), null_space_mode=mode,
                  potential_avoidance=dict(
                      r_min_m=.22, r_max_m=.98, r_act_m=.55,
                      gain_nm=.007, repulsive_gain=3.e-4,
                      tau_null_s=.25, zeta_null=1.0,
                      max_null_rms_n=.070, barrier_epsilon_m=.005,
                      max_filter_dt_s=.10, **potential))
    return SlungLoadController(cfg)


def _positions(distance):
    return np.array([[math.sqrt(.6**2 - (distance / 2)**2), 0., .2],
                     [0., .5 * distance, .2],
                     [0., -.5 * distance, .2]])


def test_random_potential_targets_and_filter_states_stay_in_wrench_null_space():
    rng = np.random.default_rng(20261215)
    filt = _controller().null_space_potential
    for _ in range(50):
        positions = rng.normal(size=(3, 3)) * .3
        rotation = _rotation(rng.normal(size=3))
        target = filt.target(positions, rotation)
        assert np.max(np.abs(filt.P @ target)) < 1.e-12
        assert float(filt.last_raw_body @ target) >= -1.e-12
        filt.reset()
        filt.update(target, .014)
        for dt in rng.uniform(.005, .05, size=200):
            state = filt.update(filt.target(positions + rng.normal(size=(3, 3))*.002,
                                            rotation), dt)
            assert state["null_space_wrench_residual_inf"] < 1.e-12
            assert np.max(np.abs(filt.P @ filt.rate)) < 1.e-12


def test_coplanar_attachment_null_force_has_no_vertical_components():
    filt = _controller().null_space_potential
    target = filt.target(np.array([[0., 0., 0.], [.30, .02, .1], [-.20, .1, -.2]]),
                         np.eye(3))
    np.testing.assert_allclose(target.reshape(3, 3)[:, 2], 0., atol=1.e-12)


def test_close_pair_increases_barrier_force_and_respects_rms_cap():
    filt = _controller().null_space_potential
    norms = [float(np.sqrt(np.mean(np.sum(
        filt.target(_positions(d), np.eye(3)).reshape(3, 3)**2, axis=1))))
        for d in np.linspace(.50, .28, 20)]
    assert all(b > a for a, b in zip(norms, norms[1:]))
    assert norms[-1] <= filt.max_null_rms_n
    assert norms[-1] > norms[0]


def test_exact_critical_filter_step_is_monotone_and_reuse_freezes_state():
    filt = _controller().null_space_potential
    desired = filt.N[:, 0] * .04
    filt.update(np.zeros(9), .01)
    values = [float(desired @ filt.update(desired, .01)["null_space_force_body"])
              / float(desired @ desired)]
    for _ in range(500):
        filt.update(desired, .014)
        values.append(float(desired @ filt.force) / float(desired @ desired))
    assert all(b >= a - 1.e-13 for a, b in zip(values, values[1:]))
    assert values[-1] == pytest.approx(1., abs=1.e-6)
    force, rate = filt.force.copy(), filt.rate.copy()
    filt.update(np.zeros(9), .05, reused=True)
    np.testing.assert_array_equal(filt.force, force)
    np.testing.assert_array_equal(filt.rate, rate)
    filt.update(np.zeros(9), 0.)
    np.testing.assert_array_equal(filt.force, force)


def test_potential_equilibrium_fixed_point_is_self_consistent_and_safe():
    c = _controller()
    q = c.equilibrium_link_units(np.eye(3))
    rho = c.config.attachment_points_m
    positions = (rho - c.config.link_lengths_m[None, :]*q).T
    distances = [np.linalg.norm(positions[i]-positions[j])
                 for i, j in ((0, 1), (0, 2), (1, 2))]
    assert min(distances) > .40
    assert c._potential_equilibrium_residual < 1.e-7
    np.testing.assert_allclose(c._potential_equilibrium_cache_force,
        c.null_space_potential.target(positions, np.eye(3)), atol=1.e-7)
    np.testing.assert_allclose(c.null_space_potential.P @ c._potential_equilibrium_cache_force,
                               0., atol=1.e-12)


@pytest.mark.parametrize("mode", ["reference_cascade", "coupled", "pos_fast"])
def test_velocity_free_potential_is_independent_of_mocap_twist_fields(mode):
    from test_slung_pos_fast import _case
    cfg, payload, vehicles, target = _case(mode, null_space_mode="potential_ch7")
    baseline = SlungLoadController(cfg).compute(payload, vehicles, target, .01)
    changed = dict(payload, velocity=np.full(3, 1.e6),
                   body_rate=np.full(3, -1.e6), acceleration=np.full(3, 5.e5))
    actual = SlungLoadController(cfg).compute(changed, vehicles, target, .01)
    np.testing.assert_array_equal(baseline["null_space_force_body"], actual["null_space_force_body"])
    np.testing.assert_array_equal(baseline["desired_force"], actual["desired_force"])
    for a, b in zip(baseline["vehicles"], actual["vehicles"]):
        np.testing.assert_array_equal(a["force"], b["force"])


def test_independent_repulsion_is_gated_bounded_and_directional():
    own = np.array([0., 0., .5])
    peers = np.array([[.25, 0., .5], [0., 2., .5]])
    kwargs = dict(enabled=True, flight_phase="takeup", r_min_m=.20,
                  r_act_m=.34, gain=1.e-3, max_accel_mps2=1.2)
    accel, active, raw_norm = independent_repulsion_acceleration(own, peers, **kwargs)
    assert active and raw_norm > 0. and accel[0] < 0.
    assert np.linalg.norm(accel) <= 1.2 + 1.e-12
    for phase in ("pre_takeoff_hold", "landed", "hover"):
        gated, on, _ = independent_repulsion_acceleration(
            own, peers, enabled=True, flight_phase=phase)
        np.testing.assert_array_equal(gated, np.zeros(3))
        assert not on
    far, on, _ = independent_repulsion_acceleration(
        own, np.array([[.5, 0., .5]]), **kwargs)
    np.testing.assert_array_equal(far, np.zeros(3))
    assert not on


def test_potential_models_remain_finite_at_and_outside_barrier_edges():
    for mode in ("potential_ch7", "potential_repulsive"):
        filt = _controller(mode).null_space_potential
        for distance in (0., filt.r_min_m, filt.r_max_m, 2.):
            target = filt.target(np.array([[0., 0., 0.], [distance, 0., 0.],
                                          [0., 1., 0.]]), np.eye(3))
            assert np.all(np.isfinite(target))
            assert np.all(np.isfinite(filt.last_raw_world))
            assert math.isfinite(filt.last_energy)
            assert np.max(np.abs(filt.P @ target)) < 1.e-12


def test_independent_adds_repulsion_once_before_feedback_clamp():
    from test_ctbr_controller_v2 import _controller_module, _config as vehicle_config, _state, _target
    module = _controller_module()
    cfg = vehicle_config(module, independent_max_feedback_acceleration=np.array([2., 2., 2.]))
    state = _state()
    target = dict(_target(), independent_mode=True, flight_phase="takeoff",
                  independent_potential_avoidance=dict(enabled=True),
                  independent_peer_positions=[[.25, 0., 0.]])
    def evaluate(**kwargs):
        return module.GeometricCtbrController(cfg).compute(
            state, dict(target, **kwargs), .01)["raw_desired_force"][0]/cfg.mass
    assert evaluate() == pytest.approx(-1.2)
    assert evaluate(transport_mode=True, transport_blend=.1) == 0.
    assert evaluate(flight_phase="landing") == 0.
    assert evaluate(flight_phase="landing",
                    flight_validation_landing_stage="vehicle_descent") == pytest.approx(-1.2)
    assert evaluate(independent_peer_positions=[[0., 0., 0.]]) == 0.


def test_fleet_supplies_peers_at_takeoff_without_a_takeup_override(tmp_path):
    from test_ctbr_controller_v2 import _controller_module, _slung_manager
    m, _ = _slung_manager(_controller_module(), tmp_path, {"slung_payload": {
        "independent_potential_avoidance": {"enabled": True}}})
    try:
        captures = []
        m.fleet_gate_open = True
        for v in m.vehicles:
            v.trajectory.phase = "takeoff"
            v._timer_callback = lambda *args, **kwargs: captures.append(kwargs["transport_override"])
        m._run_fleet_tick(None, .01)
        for i, t in enumerate(captures):
            np.testing.assert_array_equal(t["independent_peer_positions"],
                [v.latest_state["position"] for j, v in enumerate(m.vehicles) if j != i])
        assert len(captures) == 3
    finally:
        m.logger.close()


@pytest.mark.parametrize("mode", ["potential_ch7", "potential_repulsive"])
def test_equilibrium_recomputes_when_lengths_change(mode):
    c = _controller(mode)
    for lengths in ([.859,.862,.86], [.88,.87,.86]):
        c.config.link_lengths_m = np.array(lengths)
        q = c.equilibrium_link_units(np.eye(3))
        positions = (c.config.attachment_points_m - q*np.array(lengths)).T
        np.testing.assert_allclose(c._potential_equilibrium_cache_force,
            c.null_space_potential.target(positions, np.eye(3)), atol=1.e-7)


def test_filter_initial_and_duplicate_ticks_freeze_all_derivatives():
    filt = _controller().null_space_potential
    z = filt.N[:, 0]*.03
    filt.update(z, 0.)
    assert not filt.initialized
    filt.update(z, .01)
    state = filt.update(-z, .08)
    for dt, reused in [(0., False), (-.1, False), (.03, True)]:
        frozen = filt.update(z, dt, reused)
        for key in ("null_space_force_body", "null_space_rate_body",
                    "null_space_acceleration_body"):
            np.testing.assert_array_equal(frozen[key], state[key])


def test_hold_sync_zero_at_handoff_and_tracks_compression(tmp_path):
    from test_ctbr_controller_v2 import _controller_module, _slung_manager
    from test_slung_handoff_safety import prepare
    def replay(sync):
        m, _ = _slung_manager(_controller_module(), tmp_path, {"slung_payload": {
            "transport_force_mode": "reference_cascade", "null_space_mode": "potential_ch7",
            "potential_avoidance": {"sync_potential_to_hold_reference": sync}}})
        try:
            c = m.slung_controller.config
            anchors = (m.latest_payload_state["position"] +
                       (c.attachment_points_m - c.link_lengths_m*
                        m.slung_controller.equilibrium_link_units(np.eye(3))).T)
            for v, p in zip(m.vehicles, anchors):
                v.latest_state["position"] = p.copy()
            prepare(m, anchors, 0.)
            m.payload_control_dt = .01
            first = m._transport_overrides(0.)
            base = first[id(m.vehicles[1])]["position_hold_position"]
            prepare(m, anchors, 18.)
            for v in m.vehicles[1:]:
                v.latest_state["position"][1] *= .72
            second = m._transport_overrides(18.)[id(m.vehicles[1])]
            return base, second["position_hold_position"], second["position_hold_velocity"]
        finally:
            m.logger.close()
    on, off = replay(True), replay(False)
    np.testing.assert_array_equal(on[0], off[0])
    assert on[1][1] > off[1][1]
    assert on[2][1] > off[2][1]


def test_nominal_force_derivatives_match_symmetric_samples():
    from test_slung_pos_fast import _case
    cfg, _, _, _ = _case(null_space_mode="potential_ch7")
    c = SlungLoadController(cfg)
    bias = c.equilibrium_bias(np.eye(3))
    sample = dict(rotation=np.eye(3), acceleration=np.zeros(3),
                  body_rate=np.zeros(3), body_rate_dot=np.zeros(3))
    def evaluate(target):
        return c._nominal_link_kinematics(
            target, **sample, dt=.01, internal_bias=bias,
            bias_rate=.005*c.null_space_potential.N[:, 0],
            bias_acceleration=.002*c.null_space_potential.N[:, 1])
    a = evaluate(dict(sample, jerk=np.zeros(3), snap=np.zeros(3)))
    b = evaluate(dict(sample, nominal_reference_samples=dict(
        dt_s=.001, plus=sample, minus=sample, plus2=sample, minus2=sample)))
    assert np.linalg.norm(a[1]) > 1.e-3 and np.linalg.norm(a[3]) > 1.e-3
    for x, y in zip(a, b):
        np.testing.assert_allclose(x, y, atol=1.e-7)


def test_mode_none_zero_and_static_matches_uncached_svd():
    from test_slung_pos_fast import _case
    cfg, payload, vehicles, target = _case()
    c = SlungLoadController(cfg)
    matrix = c._allocation_matrix()
    _, singular, vh = np.linalg.svd(matrix)
    basis = vh[np.sum(singular > cfg.tension_pinv_tolerance):].T
    rho = cfg.attachment_points_m.copy()
    rho[2, :] = 0.
    level = cfg.outward_bias_fraction*cfg.payload_mass_kg*cfg.gravity_mps2/math.sqrt(3.)
    radial = np.stack([level*v/np.linalg.norm(v) for v in rho.T])
    bias = basis @ (basis.T @ radial.ravel())
    rms = np.sqrt(np.mean(np.sum(bias.reshape(3, 3)**2, axis=0)))
    bias *= min(level, cfg.outward_bias_max_n)/rms
    np.testing.assert_allclose(c.compute(payload, vehicles, target, .01)[
        "null_space_force_body"], bias, atol=5.e-18)
    off = SlungLoadController(replace(cfg, null_space_mode="none"))
    np.testing.assert_array_equal(off.compute(payload, vehicles, target, .01)[
        "null_space_force_body"], np.zeros(9))


def test_duplicate_controller_time_and_missing_states_do_not_advance():
    from test_slung_pos_fast import _case
    cfg, payload, vehicles, target = _case(null_space_mode="potential_ch7")
    c = SlungLoadController(cfg)
    out = c.compute(payload, vehicles, dict(target, potential_tick=5.), .02)
    vehicles[1]["position"][1] *= .4
    for dt, changes in [(0., {}), (.01, {"potential_tick": 5.}),
                        (.01, {"payload_control_reused": True})]:
        later = c.compute(payload, vehicles, dict(target, **changes), dt)
        np.testing.assert_array_equal(later["null_space_force_body"], out["null_space_force_body"])
        np.testing.assert_array_equal(later["null_space_rate_body"], out["null_space_rate_body"])
    del vehicles[1]["position"]
    assert c.compute(payload, vehicles, target, .01) is None


@pytest.mark.parametrize("override", [
    {"potential_avoidance": {"r_min_m": .14}},
    {"potential_avoidance": {"max_filter_dt_s": .11}},
    {"potential_avoidance": {"gain_nn": .01}},
    {"potential_avoidance": {"zeta_null": .95}},
    {"independent_potential_avoidance": {"enabled": "false"}},
    {"independent_potential_avoidance": {"enabled": True, "r_act_m": .6}},
])
def test_malformed_potential_settings_are_rejected(tmp_path, override):
    from test_ctbr_controller_v2 import _controller_module, _slung_manager
    with pytest.raises(RuntimeError):
        _slung_manager(_controller_module(), tmp_path,
                       {"slung_payload": dict(override, null_space_mode="potential_ch7")})


def test_none_is_only_available_to_an_offline_replay(tmp_path):
    from test_ctbr_controller_v2 import _controller_module, _slung_manager
    module = _controller_module()
    m, _ = _slung_manager(module, tmp_path, {"slung_payload":{"null_space_mode":"none"}})
    try:
        assert m.slung_controller.config.null_space_mode == "none"
        with pytest.raises(RuntimeError, match="none"):
            module.MultiCtbrControllerNode()
    finally:
        m.logger.close()


def _yaw_bias_case(enabled=True):
    from test_slung_pos_fast import _case
    cfg, payload, vehicles, target = _case("pos_fast")
    cfg.transport_yaw_integral_enabled = enabled
    cfg.transport_yaw_integral_gain_nm_per_rad_s = 1.e-3
    cfg.transport_yaw_integral_limit_nm = 1.2e-3
    cfg.transport_yaw_integral_rate_limit_nmps = 1.5e-4
    cfg.se3_moment_limit_nm = .0025
    cfg.se3_kx = .001
    cfg.se3_kxtilde = 0.
    theta = math.radians(21.)
    rotation = np.array([[math.cos(theta), -math.sin(theta), 0.],
                         [math.sin(theta), math.cos(theta), 0.],
                         [0., 0., 1.]])
    payload.update(rotation=rotation, beta_body=np.zeros(6),
                   auxiliary_rotation=rotation.copy(),
                   auxiliary_position=payload["position"].copy())
    target.update(rotation=np.eye(3), body_rate=np.zeros(3),
                  body_rate_dot=np.zeros(3), acceleration=np.zeros(3),
                  payload_yaw_enabled=True, transport_blend=1., potential_tick=0)
    return cfg, payload, vehicles, target


def test_yaw_integral_is_slow_bounded_rate_limited_and_duplicate_safe():
    cfg, payload, vehicles, target = _yaw_bias_case()
    core = SlungLoadController(cfg)
    out = core.compute(payload, vehicles, target, 1./70.)
    assert out["desired_moment"][2] < 0.
    assert out["payload_yaw_integral_active"]
    assert out["payload_yaw_integral_moment_nm"] < 0.
    for tick in range(1, 800):
        out = core.compute(payload, vehicles, dict(target, potential_tick=tick), 1./70.)
        assert abs(out["payload_yaw_integral_moment_nm"]) <= 1.2e-3+1.e-15
        assert abs(out["payload_yaw_integral_rate_nmps"]) <= 1.5e-4+1.e-12
        assert abs(out["desired_moment"][2]) <= cfg.se3_moment_limit_nm
    assert core._transport_yaw_integral_moment_nm == pytest.approx(-1.2e-3)
    stored = core._transport_yaw_integral_moment_nm
    core.compute(payload, vehicles, dict(target, potential_tick=800,
        payload_control_reused=True), 1./70.)
    assert core._transport_yaw_integral_moment_nm == stored
    core.compute(payload, vehicles, dict(target, potential_tick=800), 1./70.)
    assert core._transport_yaw_integral_moment_nm == stored


def test_yaw_integral_freezes_before_handoff_fades_on_landing_and_resets():
    cfg, payload, vehicles, target = _yaw_bias_case()
    c = SlungLoadController(cfg)
    c.compute(payload, vehicles, target, .01)
    stored = c._transport_yaw_integral_moment_nm
    before = c.compute(payload, vehicles, dict(target, potential_tick=2,
        transport_blend=.5), .01)
    assert not before["payload_yaw_integral_active"]
    assert c._transport_yaw_integral_moment_nm == stored
    fade = c.compute(payload, vehicles, dict(target, potential_tick=3,
        payload_landing_active=True, payload_yaw_integral_weight=.5,
        payload_yaw_integral_weight_rate_nmps=-.01), .01)
    assert fade["payload_yaw_integral_moment_nm"] == pytest.approx(.5*stored)
    assert fade["payload_yaw_integral_rate_nmps"] == pytest.approx(-.01*stored)
    c.compute(payload, vehicles, dict(target, potential_tick=4,
        payload_landing_active=True, payload_yaw_integral_weight=0.), .01)
    assert c._transport_yaw_integral_moment_nm == 0.


def test_yaw_integral_is_beta_only_yaw_only_and_gated_by_configuration():
    cfg, payload, vehicles, target = _yaw_bias_case(enabled=False)
    off = SlungLoadController(cfg).compute(payload, vehicles, target, .01)
    assert not off["payload_yaw_integral_active"]
    cfg.transport_yaw_integral_enabled = True
    c = SlungLoadController(cfg)
    pose = dict(payload, feedback_mode="pose_observer")
    pose.pop("beta_body")
    assert not c.compute(pose, vehicles, target, .01)["payload_yaw_integral_active"]
    yaw_off = c.compute(payload, vehicles, dict(target, potential_tick=2,
        payload_yaw_enabled=False), .01)
    assert not yaw_off["payload_yaw_integral_active"]
    assert yaw_off["payload_yaw_integral_moment_nm"] == 0.
    assert c._transport_yaw_integral_moment_nm == 0.


def test_yaw_integral_conditional_anti_windup_allows_only_inward_updates():
    cfg, _, _, _ = _yaw_bias_case()
    c = SlungLoadController(cfg)
    state = {"feedback_mode":"velocity_free_beta"}
    out = c._update_transport_yaw_integral(
        state, {"transport_blend":1., "potential_tick":1}, -.5, .0024999, .01)
    assert out["payload_yaw_integral_saturated"]
    assert c._transport_yaw_integral_moment_nm == 0.
    out = c._update_transport_yaw_integral(
        state, {"transport_blend":1., "potential_tick":2}, .5, -.0024, .01)
    assert not out["payload_yaw_integral_saturated"]
    assert c._transport_yaw_integral_moment_nm < 0.
