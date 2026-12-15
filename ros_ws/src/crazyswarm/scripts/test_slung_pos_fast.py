"""Regression and acceptance tests for coupled and pos_fast transport modes."""

from dataclasses import replace
import math

import numpy as np
import pytest

from slung_circle_reference import CircleTrajectoryConfig, PayloadFigureEightReference
from slung_load_controller import SlungLoadController
from test_ctbr_controller_v2 import _controller_module, _slung_manager
from test_slung_handoff_safety import prepare
from test_slung_reference_cascade import _config, _rotation
from test_slung_transport_integral_integration import fresh


def _case(mode="pos_fast", **config_overrides):
    config = replace(
        _config(),
        transport_force_mode=mode,
        link_lengths_m=np.array([.865, .863, .860]),
        link_kq=8.0,
        link_komega=5.0,
        link_integral_gain=0.0,
        pos_fast_kp=np.full(3, 8.0),
        pos_fast_kv=np.full(3, 5.0),
        nominal_link_feedforward_enabled=True,
        **config_overrides,
    )
    position = np.array([.04, -.10, .40])
    rotation = _rotation([.04, .06, -.12])
    beta = np.array([.20, -.35, .13, -.08, .09, .035])
    payload = dict(
        valid=True,
        position=position,
        rotation=rotation,
        velocity=np.full(3, 1.0e6),
        body_rate=np.full(3, 1.0e6),
        acceleration=np.full(3, 1.0e6),
        auxiliary_position=position,
        auxiliary_rotation=rotation,
        feedback_mode="velocity_free_beta",
        beta_body=beta,
    )
    equilibrium = SlungLoadController(config).equilibrium_link_units(rotation)
    vehicles = [
        dict(
            position=position + rotation @ rho - length * direction,
            velocity=np.array([.03 * index, -.10, .02 * index]),
            mass=.042 + .001 * index,
        )
        for index, (rho, length, direction) in enumerate(zip(
            config.attachment_points_m.T, config.link_lengths_m, equilibrium.T))
    ]
    target = dict(
        position=position + [.02, .03, -.04],
        velocity=np.zeros(3),
        acceleration=np.array([.30, .20, -.10]),
        rotation=rotation,
        body_rate=np.array([.02, -.01, .03]),
        body_rate_dot=np.array([.01, .02, -.01]),
        payload_attitude_gain=np.full(3, 2.0e-4),
        payload_rate_gain=np.full(3, 7.0e-5),
        link_gain_scale=.6,
    )
    return config, payload, vehicles, target


# Assertion 1: ENU static hover sign and force balance check across all 3 modes.
@pytest.mark.parametrize("mode", ["reference_cascade", "coupled", "pos_fast"])
@pytest.mark.parametrize("feedback_mode", ["pose_observer", "velocity_free_beta"])
def test_enu_static_hover_sign_and_total_force_balance(mode, feedback_mode):
    config = replace(
        _config(),
        transport_force_mode=mode,
        link_lengths_m=np.array([.865, .863, .860]),
        link_kq=8.0,
        link_komega=5.0,
        pos_fast_kp=np.full(3, 8.0),
        pos_fast_kv=np.full(3, 5.0),
        se3_force_limit_n=1.0e9,
        se3_moment_limit_nm=1.0e9,
    )
    controller = SlungLoadController(config)
    rotation = np.eye(3)
    position = np.array([0.0, 0.0, 0.60])
    eq_units = controller.equilibrium_link_units(rotation)
    payload = dict(
        valid=True,
        position=position.copy(),
        rotation=rotation.copy(),
        velocity=np.zeros(3),
        body_rate=np.zeros(3),
        acceleration=np.zeros(3),
        auxiliary_position=position.copy(),
        auxiliary_rotation=rotation.copy(),
        feedback_mode=feedback_mode,
        beta_body=np.zeros(6),
    )
    masses = [0.0434, 0.0440, 0.0424]
    vehicles = [
        dict(
            position=position + rotation @ rho - length * direction,
            velocity=np.zeros(3),
            mass=mass,
        )
        for rho, length, direction, mass in zip(
            config.attachment_points_m.T, config.link_lengths_m, eq_units.T, masses)
    ]
    target = dict(
        position=position.copy(),
        velocity=np.zeros(3),
        acceleration=np.zeros(3),
        rotation=rotation.copy(),
        body_rate=np.zeros(3),
        body_rate_dot=np.zeros(3),
        payload_attitude_gain=np.full(3, 2.0e-4),
        payload_rate_gain=np.full(3, 7.0e-5),
        link_gain_scale=1.0,
    )
    result = controller.compute(payload, vehicles, target, 1.0 / 70.0)
    gravity = np.array([0.0, 0.0, config.gravity_mps2])
    np.testing.assert_allclose(
        result["desired_force"], config.payload_mass_kg * gravity, atol=1.0e-9)
    np.testing.assert_allclose(result["desired_moment"], np.zeros(3), atol=1.0e-9)
    total_force = np.zeros(3)
    for index, output in enumerate(result["vehicles"]):
        assert output["desired_link_direction"][2] < 0.0
        np.testing.assert_allclose(
            output["desired_link_direction"], output["nominal_link_direction"], atol=1.0e-9)
        np.testing.assert_allclose(
            output["kinematic_specific_acceleration"], gravity, atol=1.0e-9)
        total_force += output["force"]
    expected_total = (config.payload_mass_kg + sum(masses)) * gravity
    np.testing.assert_allclose(total_force, expected_total, atol=1.0e-9)


# Assertion 2: Open-loop nominal feedforward is zero at hover and smooth on figure-eight.
def test_nominal_link_feedforward_zero_at_hover_and_smooth_on_figure_eight():
    config = replace(_config(), transport_force_mode="pos_fast",
                     link_lengths_m=np.array([.865, .863, .860]),
                     nominal_link_feedforward_enabled=True)
    controller = SlungLoadController(config)
    hover_target = dict(
        rotation=np.eye(3),
        payload_yaw_enabled=True,
        nominal_reference_samples=dict(
            dt_s=0.001,
            minus=dict(rotation=np.eye(3), acceleration=np.zeros(3),
                       body_rate=np.zeros(3), body_rate_dot=np.zeros(3)),
            plus=dict(rotation=np.eye(3), acceleration=np.zeros(3),
                      body_rate=np.zeros(3), body_rate_dot=np.zeros(3)),
        ),
    )
    q_nom, q_dot, omega_nom, q_ddot, omega_dot = controller._nominal_link_kinematics(
        hover_target, np.eye(3), np.zeros(3), np.zeros(3), np.zeros(3), 1.0 / 70.0)
    assert np.all(q_nom[2, :] < 0.0)
    np.testing.assert_allclose(q_dot, np.zeros((3, 3)), atol=1.0e-12)
    np.testing.assert_allclose(omega_nom, np.zeros((3, 3)), atol=1.0e-12)
    np.testing.assert_allclose(q_ddot, np.zeros((3, 3)), atol=1.0e-12)
    np.testing.assert_allclose(omega_dot, np.zeros((3, 3)), atol=1.0e-12)

    # Smoothness across a full figure-eight trajectory with 1 ms central differences.
    fe_cfg = CircleTrajectoryConfig(
        mode="figure_eight", radius_m=0.5, speed_mps=0.20, revolutions=1.0, ramp_s=5.0)
    ref = PayloadFigureEightReference(np.array([0.0, 0.0, 0.6]), 0.0, fe_cfg)
    h = 0.001
    prev_q_dot = None
    max_rate = 0.0
    max_accel = 0.0
    for now in np.linspace(0.0, ref.duration, 200):
        cur = ref.evaluate(now)
        minus = ref.evaluate(now - h)
        plus = ref.evaluate(now + h)
        t_dict = dict(
            rotation=cur["rotation"],
            payload_yaw_enabled=True,
            nominal_reference_samples=dict(
                dt_s=h,
                minus=dict(rotation=minus["rotation"], acceleration=minus["acceleration"],
                           body_rate=np.array([0.0, 0.0, minus["yaw_rate"]]),
                           body_rate_dot=np.array([0.0, 0.0, minus["yaw_acceleration"]])),
                plus=dict(rotation=plus["rotation"], acceleration=plus["acceleration"],
                          body_rate=np.array([0.0, 0.0, plus["yaw_rate"]]),
                          body_rate_dot=np.array([0.0, 0.0, plus["yaw_acceleration"]])),
            ),
        )
        q_n, q_d, w_n, q_dd, w_dd = controller._nominal_link_kinematics(
            t_dict, cur["rotation"], cur["acceleration"],
            np.array([0.0, 0.0, cur["yaw_rate"]]),
            np.array([0.0, 0.0, cur["yaw_acceleration"]]), 1.0 / 70.0)
        for arr in (q_n, q_d, w_n, q_dd, w_dd):
            assert np.all(np.isfinite(arr))
        max_rate = max(max_rate, float(np.max(np.linalg.norm(q_d, axis=0))))
        max_accel = max(max_accel, float(np.max(np.linalg.norm(q_dd, axis=0))))
        if prev_q_dot is not None:
            assert np.max(np.abs(q_d - prev_q_dot)) < 0.5
        prev_q_dot = q_d.copy()
    assert max_rate > 1.0e-3
    assert max_rate < 2.0
    assert max_accel < 10.0

    # Analytic path matches 1 ms central difference on a smooth rotating/accelerating signal.
    t0 = 1.25
    w_sig = 0.6

    def sample(t):
        ang = 0.25 * math.sin(w_sig * t)
        ang_d = 0.25 * w_sig * math.cos(w_sig * t)
        ang_dd = -0.25 * w_sig**2 * math.sin(w_sig * t)
        ang_ddd = -0.25 * w_sig**3 * math.cos(w_sig * t)
        ang_dddd = 0.25 * w_sig**4 * math.sin(w_sig * t)
        return dict(
            rotation=_rotation([0.0, 0.0, ang]),
            acceleration=np.array([0.5 * math.sin(w_sig * t), 0.3 * math.cos(w_sig * t), 0.0]),
            jerk=np.array([0.5 * w_sig * math.cos(w_sig * t), -0.3 * w_sig * math.sin(w_sig * t), 0.0]),
            snap=np.array([-0.5 * w_sig**2 * math.sin(w_sig * t), -0.3 * w_sig**2 * math.cos(w_sig * t), 0.0]),
            body_rate=np.array([0.0, 0.0, ang_d]),
            body_rate_dot=np.array([0.0, 0.0, ang_dd]),
            body_rate_ddot=np.array([0.0, 0.0, ang_ddd]),
            body_rate_dddot=np.array([0.0, 0.0, ang_dddd]),
        )

    s0, sm, sp = sample(t0), sample(t0 - h), sample(t0 + h)
    analytic_out = controller._nominal_link_kinematics(
        dict(s0, payload_yaw_enabled=True), s0["rotation"], s0["acceleration"],
        s0["body_rate"], s0["body_rate_dot"], 1.0 / 70.0)
    central_out = controller._nominal_link_kinematics(
        dict(rotation=s0["rotation"], payload_yaw_enabled=True,
             nominal_reference_samples=dict(dt_s=h, minus=sm, plus=sp)),
        s0["rotation"], s0["acceleration"], s0["body_rate"], s0["body_rate_dot"], 1.0 / 70.0)
    np.testing.assert_allclose(analytic_out[0], central_out[0], atol=1.0e-12)
    np.testing.assert_allclose(analytic_out[1], central_out[1], atol=1.0e-5)
    np.testing.assert_allclose(analytic_out[2], central_out[2], atol=1.0e-5)
    np.testing.assert_allclose(analytic_out[3], central_out[3], atol=1.0e-4)
    np.testing.assert_allclose(analytic_out[4], central_out[4], atol=1.0e-4)


# Assertion 3: Strictly velocity-free (bitwise invariant to garbage mocap twist/accel).
@pytest.mark.parametrize("mode", ["coupled", "pos_fast"])
@pytest.mark.parametrize("use_cl_alpha", [False, True])
def test_pos_fast_and_coupled_ignore_mocap_twist_in_velocity_free_mode(mode, use_cl_alpha):
    config, payload, vehicles, target = _case(
        mode, use_closed_loop_angular_accel_in_ai=use_cl_alpha)
    first = SlungLoadController(config).compute(payload, vehicles, target, .01)
    payload["velocity"] = np.full(3, -1.0e6)
    payload["body_rate"] = np.full(3, -1.0e6)
    payload["acceleration"] = np.full(3, -1.0e6)
    second = SlungLoadController(config).compute(payload, vehicles, target, .01)
    np.testing.assert_array_equal(first["desired_force"], second["desired_force"])
    np.testing.assert_array_equal(first["desired_moment"], second["desired_moment"])
    for before, after in zip(first["vehicles"], second["vehicles"]):
        np.testing.assert_array_equal(before["force"], after["force"])


# Assertion 4: Tangent-space algebraic equivalence between coupled and pos_fast (< 1e-9 N).
@pytest.mark.parametrize("link_gain_scale", [0.4, 1.0])
def test_coupled_and_pos_fast_are_algebraically_equivalent_on_tangent_plane(link_gain_scale):
    kp, kv = 18.0, 10.0
    common = dict(
        link_lengths_m=np.array([.865, .863, .860]),
        link_kq=kp,
        link_komega=kv,
        link_integral_gain=0.0,
        link_force_correction_limit_n=1.0e6,
        link_force_correction_rate_limit_nps=1.0e6,
        pos_fast_kp=np.full(3, kp),
        pos_fast_kv=np.full(3, kv),
        pos_fast_max_perp_force_n=1.0e6,
        pos_fast_max_perp_force_rate_nps=1.0e6,
        use_closed_loop_angular_accel_in_ai=True,
        nominal_link_feedforward_enabled=True,
    )
    cfg_coupled = replace(_config(), transport_force_mode="coupled", **common)
    cfg_pos_fast = replace(_config(), transport_force_mode="pos_fast", **common)
    ctrl_coupled = SlungLoadController(cfg_coupled)
    ctrl_pos_fast = SlungLoadController(cfg_pos_fast)

    position = np.array([.05, -.08, .55])
    rotation = _rotation([.05, -.04, .18])
    beta = np.array([.12, -.15, .09, .20, -.14, .06])
    target = dict(
        position=position + np.array([.03, -.02, .02]),
        velocity=np.array([.15, -.10, .02]),
        acceleration=np.array([.40, -.25, .10]),
        jerk=np.array([.25, .30, -.05]),
        snap=np.array([-.15, .20, .08]),
        rotation=_rotation([.02, .03, .22]),
        body_rate=np.array([.05, -.04, .12]),
        body_rate_dot=np.array([.02, .03, -.06]),
        body_rate_ddot=np.array([-.01, .02, .03]),
        body_rate_dddot=np.array([.01, -.01, .02]),
        payload_attitude_gain=np.full(3, 2.0e-4),
        payload_rate_gain=np.full(3, 7.0e-5),
        link_gain_scale=link_gain_scale,
    )
    # Place each aircraft at exact nominal cable length L_i along q_i = q_nom so
    # q_i == q_nom (matching the tangent-plane equivalence premise in §5.3).
    q_nom, _, _, _, _ = ctrl_coupled._nominal_link_kinematics(
        target, target["rotation"], target["acceleration"],
        target["body_rate"], target["body_rate_dot"], 0.01)
    payload = dict(
        valid=True,
        position=position,
        rotation=rotation,
        velocity=rotation @ beta[3:],
        body_rate=beta[:3],
        acceleration=np.zeros(3),
        auxiliary_position=position - np.array([.002, -.001, .001]),
        auxiliary_rotation=rotation @ _rotation([.01, -.01, .005]),
        feedback_mode="velocity_free_beta",
        beta_body=beta,
    )
    vehicles = [
        dict(
            position=position + rotation @ rho - length * q_nom[:, index],
            velocity=np.array([.08 * (index - 1), -.06, .03 * index]),
            mass=.042 + .001 * index,
        )
        for index, (rho, length) in enumerate(zip(
            cfg_coupled.attachment_points_m.T, cfg_coupled.link_lengths_m))
    ]

    res_coupled = ctrl_coupled.compute(payload, vehicles, target, 0.01)
    res_pos_fast = ctrl_pos_fast.compute(payload, vehicles, target, 0.01)
    for out_c, out_p in zip(res_coupled["vehicles"], res_pos_fast["vehicles"]):
        np.testing.assert_allclose(out_c["link_force"], out_p["pos_fast_perp_force"], atol=1.0e-9)
        np.testing.assert_allclose(out_c["perpendicular_force"], out_p["perpendicular_force"], atol=1.0e-9)
        np.testing.assert_allclose(out_c["force"], out_p["force"], atol=1.0e-9)


# Assertion 5: Static vehicle PID / attitude trim isolation in coupled and pos_fast.
@pytest.mark.parametrize("mode", ["coupled", "pos_fast"])
def test_static_vehicle_pid_and_attitude_trim_are_isolated_in_dynamic_modes(tmp_path, mode):
    module = _controller_module()
    overrides = {
        "slung_payload": {
            "transport_force_mode": mode,
            "state_feedback_mode": "velocity_free_beta",
            "transport_feedback_controller": "native_position_pid",
            "transport_attitude_trim_enabled": True,
            "coupled_link_controller": {
                "kq": 8.0, "komega": 5.0, "kq_integral": 0.0,
                "max_link_force_n": 0.40, "max_link_force_rate_nps": 20.0,
                "use_closed_loop_angular_accel_in_ai": False,
                "disable_static_vehicle_pid": True, "keep_support_trim": True,
            },
        }
    }
    manager, anchors = _slung_manager(
        module, tmp_path, overrides, use_live_payload_trajectory=True)
    try:
        assert not manager.payload_attitude_trim_enabled
        assert manager.payload_transport_feedback_controller != "native_position_pid"
        assert manager.payload_disable_static_transport_feedback is True
        prepare(manager, anchors, 0.0)
        manager.payload_control_dt = 1.0 / 70.0
        fresh(module, manager, anchors, 18.0, np.tile([0.05, -0.04, 0.03], (3, 1)))
        # Perturb payload position strongly to prove static reference PID stays 0.
        manager.latest_payload_state.update(
            position=np.array([0.10, -0.08, 0.55]),
            auxiliary_position=np.array([0.10, -0.08, 0.55]),
            auxiliary_rotation=np.eye(3),
            feedback_mode="velocity_free_beta",
            beta_body=np.zeros(6),
        )
        transport_targets = manager._transport_overrides(18.0)
        assert len(transport_targets) == 3
        for vehicle in manager.vehicles:
            target = transport_targets[id(vehicle)]
            assert target["disable_static_transport_feedback"] is True
            assert target["native_pid_active"] is False
            assert target["effective_transport_link_gain_scale"] == pytest.approx(1.0)
            state = vehicle._build_ekf_control_state(vehicle.latest_state, 18.0)
            full_target = vehicle._target_for(state, 18.0)
            full_target.update(target)
            cmd = vehicle.controller.compute(state, full_target, 1.0 / 70.0)
            np.testing.assert_array_equal(cmd["transport_position_hold_force"], np.zeros(3))
            np.testing.assert_array_equal(cmd["transport_full_pid_pd_force"], np.zeros(3))
            np.testing.assert_array_equal(cmd["transport_full_pid_force"], np.zeros(3))
    finally:
        manager.logger.close()


# Assertion 6: Smooth handoff ramp and unilateral slack-cable protection.
@pytest.mark.parametrize("mode", ["coupled", "pos_fast"])
def test_ramp_continuity_and_slack_cable_protection(mode):
    config, payload, vehicles, target = _case(mode)
    # Continuous ramp across sigma in [0, 1] without jumps.
    prev_forces = None
    controller = SlungLoadController(config)
    for sigma in np.linspace(0.0, 1.0, 21):
        step_target = dict(target, link_gain_scale=float(sigma))
        res = controller.compute(payload, vehicles, step_target, 0.01)
        forces = np.asarray([out["force"] for out in res["vehicles"]], dtype=float)
        assert np.all(np.isfinite(forces))
        if prev_forces is not None:
            assert float(np.max(np.linalg.norm(forces - prev_forces, axis=1))) < 0.05
        prev_forces = forces

    # Force negative signed tension on cable 0: must produce finite outputs, T=0, q_id=q.
    slack_ctrl = SlungLoadController(config)
    slack_ctrl._internal_bias = lambda *_args: np.array(
        [0.0, 0.0, -5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    res_slack = slack_ctrl.compute(payload, vehicles, dict(target, link_gain_scale=1.0), 0.01)
    first = res_slack["vehicles"][0]
    assert first["desired_tension_signed"] < 0.0
    assert first["desired_tension"] == 0.0
    np.testing.assert_allclose(first["desired_link_direction"], first["link_direction"])
    for out in res_slack["vehicles"]:
        assert np.all(np.isfinite(out["force"]))
        assert np.all(np.isfinite(out["pos_fast_perp_force"]))
        assert np.all(np.isfinite(out["link_force"]))


def test_pos_fast_keeps_per_vehicle_anchor_and_beta_velocity_indices():
    config, payload, vehicles, target = _case()
    result = SlungLoadController(config).compute(payload, vehicles, target, .01)
    for index, output in enumerate(result["vehicles"]):
        rho = config.attachment_points_m[:, index]
        length = config.link_lengths_m[index]
        attachment = payload["position"] + payload["rotation"] @ rho
        expected_position = attachment - length * output["desired_link_direction"]
        beta = payload["beta_body"]
        expected_velocity = payload["rotation"] @ (
            beta[3:] + np.cross(beta[:3], rho)
        ) - length * output["nominal_link_rate"]
        np.testing.assert_allclose(output["pos_fast_position_hold"], expected_position)
        np.testing.assert_allclose(output["pos_fast_velocity_hold"], expected_velocity)
        np.testing.assert_allclose(output["attachment_velocity_beta"],
                                   expected_velocity + length * output["nominal_link_rate"])


def test_pos_fast_reports_finite_limited_perpendicular_force():
    config, payload, vehicles, target = _case()
    result = SlungLoadController(config).compute(payload, vehicles, target, .01)
    for output in result["vehicles"]:
        force = output["pos_fast_perp_force"]
        assert np.all(np.isfinite(force))
        assert np.linalg.norm(force) <= config.pos_fast_max_perp_force_n + 1.0e-12


def test_pos_fast_and_coupled_yaml_options_are_parsed_and_effective(tmp_path):
    module = _controller_module()
    manager, anchors = _slung_manager(module, tmp_path, {
        "slung_payload": {
            "transport_force_mode": "pos_fast",
            "link_gain_ramp": {"scale_with_transport_blend": False},
            "pos_fast_controller": {
                "kp": [7.5, 7.5, 7.5],
                "kv": [4.5, 4.5, 4.5],
                "perp_only": False,
                "use_se3_ai": False,
                "use_closed_loop_angular_accel_in_ai": False,
                "use_beta_vel": False,
                "use_formation_ff": False,
                "max_perp_force_n": 0.35,
                "max_perp_force_rate_nps": 15.0,
                "disable_static_vehicle_pid": True,
                "keep_support_trim": False,
            },
        }
    }, use_live_payload_trajectory=True)
    try:
        cfg = manager.slung_controller.config
        np.testing.assert_allclose(cfg.pos_fast_kp, [7.5, 7.5, 7.5])
        np.testing.assert_allclose(cfg.pos_fast_kv, [4.5, 4.5, 4.5])
        assert cfg.pos_fast_perp_only is False
        assert cfg.pos_fast_use_se3_ai is False
        assert cfg.pos_fast_use_beta_vel is False
        assert cfg.pos_fast_use_formation_ff is False
        assert cfg.use_closed_loop_angular_accel_in_ai is False
        assert cfg.pos_fast_max_perp_force_n == pytest.approx(0.35)
        assert cfg.pos_fast_max_perp_force_rate_nps == pytest.approx(15.0)
        assert manager.payload_link_gain_scale_with_blend is False
        assert manager.payload_keep_support_trim is False
        # Verify keep_support_trim=False zeroes trim and scale_with_blend=False keeps lgs=1 at blend=0.
        manager.payload_transport_active = True
        manager.payload_transport_start_time = 0.0
        manager.payload_transport_start_position = manager.latest_payload_state["position"].copy()
        manager.payload_transport_vehicle_start_positions = anchors.copy()
        manager.payload_handoff_reference_positions = anchors.copy()
        manager.payload_handoff_forces = np.tile([0.0, 0.0, 0.80], (3, 1))
        manager.latest_payload_state["received_time"] = 0.0
        manager.latest_payload_state["sample_time"] = 0.0
        manager.latest_payload_state["auxiliary_position"] = manager.latest_payload_state["position"].copy()
        manager.latest_payload_state["auxiliary_rotation"] = np.eye(3)
        manager.latest_payload_state["feedback_mode"] = "velocity_free_beta"
        manager.latest_payload_state["beta_body"] = np.zeros(6)
        for vehicle in manager.vehicles:
            vehicle.latest_state["received_time"] = 0.0
            vehicle.latest_state["mocap_sample_time_s"] = 0.0
        targets = manager._transport_overrides(0.0)
        for target in targets.values():
            assert target["effective_transport_link_gain_scale"] == pytest.approx(1.0)
            assert target["transport_support_trim_n"] == pytest.approx(0.0)
    finally:
        manager.logger.close()


def test_qid_conditioning_cone_bound_prevents_upward_flip_and_preserves_small_angles():
    config = replace(
        _config(),
        transport_force_mode="pos_fast",
        qid_max_deviation_deg=20.0,
        qid_tension_blend_n=0.0,
        qid_filter_tau_s=0.0,
    )
    controller = SlungLoadController(config)
    q_nom = np.array([0.20, 0.0, -math.sqrt(1.0 - 0.04)])
    q_meas = q_nom.copy()
    # Extreme upward-pointing allocated q_id (as observed in real flight when T -> 0).
    q_upward = np.array([0.98, 0.0, 0.198997487421324])
    q_cond = controller._condition_desired_link_direction(
        q_upward, q_meas, q_nom, signed_tension=0.05, dt=1.0 / 70.0, index=0)
    angle_deg = math.degrees(math.acos(np.clip(float(q_nom @ q_cond), -1.0, 1.0)))
    assert angle_deg < 20.0 + 1.0e-9
    assert q_cond[2] < -0.5

    # Small deviation (2 deg) is preserved to second order (tanh(x) = x + O(x^3)).
    small_angle = math.radians(2.0)
    q_small = np.array([0.0, math.sin(small_angle), -math.cos(small_angle)])
    q_nom_vert = np.array([0.0, 0.0, -1.0])
    q_small_cond = controller._condition_desired_link_direction(
        q_small, q_nom_vert, q_nom_vert, signed_tension=0.05, dt=1.0 / 70.0, index=0)
    out_angle = math.acos(np.clip(float(q_nom_vert @ q_small_cond), -1.0, 1.0))
    assert abs(out_angle - small_angle) < math.radians(0.02)


def test_qid_tension_smoothstep_eliminates_zero_crossing_chattering():
    config = replace(
        _config(),
        transport_force_mode="pos_fast",
        qid_max_deviation_deg=20.0,
        qid_tension_blend_n=0.025,
        qid_filter_tau_s=0.0,
    )
    controller = SlungLoadController(config)
    q_nom = np.array([0.0, 0.0, -1.0])
    q_meas = np.array([0.1, 0.0, -math.sqrt(0.99)])
    q_alloc = np.array([-0.5, 0.0, -math.sqrt(0.75)])

    # Negative/zero tension holds measured q.
    for tension in (-0.02, 0.0):
        qid = controller._condition_desired_link_direction(
            q_alloc, q_meas, q_nom, signed_tension=tension, dt=1.0 / 70.0, index=0)
        np.testing.assert_allclose(qid, q_meas, atol=1.0e-12)

    # Fine sweep across 0..0.03 N has no step discontinuity (eliminating 35 Hz chattering).
    tensions = np.linspace(-0.005, 0.030, 71)
    qids = [
        controller._condition_desired_link_direction(
            q_alloc, q_meas, q_nom, signed_tension=float(t), dt=1.0 / 70.0, index=0)
        for t in tensions
    ]
    max_step = max(float(np.linalg.norm(qids[i + 1] - qids[i])) for i in range(len(qids) - 1))
    assert max_step < 0.02


def test_qid_deviation_filter_has_zero_lag_on_nominal_and_attenuates_noise():
    config = replace(
        _config(),
        transport_force_mode="coupled",
        qid_max_deviation_deg=20.0,
        qid_tension_blend_n=0.025,
        qid_filter_tau_s=0.035,
    )
    controller = SlungLoadController(config)
    dt = 1.0 / 70.0
    # Moving open-loop nominal direction passes through with zero lag when allocated == q_nom.
    for step in range(20):
        ang = 0.02 * step
        q_nom = np.array([math.sin(ang), 0.0, -math.cos(ang)])
        qid = controller._condition_desired_link_direction(
            q_nom, q_nom, q_nom, signed_tension=0.08, dt=dt, index=0)
        np.testing.assert_allclose(qid, q_nom, atol=1.0e-12)

    # High-frequency alternating noise in allocated_qid is strongly attenuated.
    controller.reset()
    q_nom = np.array([0.0, 0.0, -1.0])
    # Initialize at q_nom on tick 0 for all three vehicles independently.
    for idx in range(3):
        qid0 = controller._condition_desired_link_direction(
            q_nom, q_nom, q_nom, signed_tension=0.08, dt=dt, index=idx)
        np.testing.assert_allclose(qid0, q_nom, atol=1.0e-12)
    amp = 0.25
    peaks = []
    for step in range(1, 30):
        sign = 1.0 if step % 2 == 1 else -1.0
        q_noisy = np.array([sign * amp, 0.0, -math.sqrt(1.0 - amp * amp)])
        qid = controller._condition_desired_link_direction(
            q_noisy, q_nom, q_nom, signed_tension=0.08, dt=dt, index=0)
        peaks.append(abs(qid[0]))
    assert max(peaks) < 0.4 * amp


def test_live_yaml_loads_qid_conditioning_and_tension_budget_moment_limit(tmp_path):
    module = _controller_module()
    manager, _ = _slung_manager(module, tmp_path, {}, use_live_payload_trajectory=True)
    try:
        cfg = manager.slung_controller.config
        assert cfg.qid_max_deviation_deg == pytest.approx(20.0)
        assert cfg.qid_tension_blend_n == pytest.approx(0.025)
        assert cfg.qid_filter_tau_s == pytest.approx(0.035)
        assert cfg.se3_moment_limit_nm == pytest.approx(0.0025)
        assert cfg.outward_bias_fraction > 0.0
        assert manager.payload_support_trim.lower_limit_n == pytest.approx(-0.12)
        assert manager.payload_support_trim.attitude_integral_gain == pytest.approx(0.025)
    finally:
        manager.logger.close()


@pytest.mark.parametrize("mode", ["coupled", "pos_fast"])
def test_open_loop_angular_kinematics_in_ai_blocks_centripetal_2x_harmonic_pulse(mode):
    config, payload, vehicles, target = _case(
        mode, use_closed_loop_angular_accel_in_ai=False)
    target["body_rate"] = np.zeros(3)
    target["body_rate_dot"] = np.zeros(3)
    payload_calm = dict(payload, beta_body=np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]))
    payload_swing = dict(payload, beta_body=np.array([2.5, -1.2, 4.1, 0.0, 0.0, 0.0]))
    out_calm = SlungLoadController(config).compute(payload_calm, vehicles, target, 1.0 / 70.0)
    out_swing = SlungLoadController(config).compute(payload_swing, vehicles, target, 1.0 / 70.0)
    for v_calm, v_swing in zip(out_calm["vehicles"], out_swing["vehicles"]):
        np.testing.assert_allclose(
            v_swing["kinematic_specific_acceleration"],
            v_calm["kinematic_specific_acceleration"],
            atol=1.0e-12,
        )


def test_signed_support_trim_preserves_negative_residuals_and_levels_attitude():
    from slung_transport_guard import SlungSupportTrim

    trim = SlungSupportTrim(
        limit_n=0.25, integral_gain=0.20, rate_limit_nps=0.03,
        lower_limit_n=-0.12, attitude_integral_gain=0.025,
        attitude_rate_limit_nps=0.010,
    )
    # CF3 needs +0.040 N more than model; CF4/CF5 need -0.025 / -0.020 N less.
    init = trim.initialize([0.54, 0.475, 0.48], [0.50, 0.50, 0.50], [1.0, 1.0, 1.0])
    np.testing.assert_allclose(init, [0.04, -0.025, -0.020], atol=1.0e-12)
    assert not np.any(trim.initialization_clipped)

    # Common negative update (overshoot) preserves per-vehicle differences instead of wiping at 0.
    bias, _ = trim.update(-0.20, 1.0)
    np.testing.assert_allclose(bias - bias[0], init - init[0], atol=1.0e-12)

    # Zero-sum attitude differential Z-trim: positive pitch (nose down) lifts CF3, lowers CF4/5.
    rho = np.array([[0.04, -0.04, -0.04], [0.0, 0.03, -0.03], [0.025, 0.025, 0.025]])
    prev = trim.bias.copy()
    after_pitch, deriv = trim.update(
        0.0, 1.0,
        attitude_error_world=np.array([0.0, 0.40, 0.0]),
        attachment_world=rho,
        attitude_learning=True,
    )
    delta = after_pitch - prev
    assert delta[0] > 0.0 and delta[1] < 0.0 and delta[2] < 0.0
    assert abs(float(np.sum(delta))) < 1.0e-12
    assert np.max(np.abs(deriv)) <= 0.010 + 1.0e-12

    # Positive roll (+y side up) lowers CF4 (+y) and lifts CF5 (-y), leaves CF3 ~0.
    prev2 = trim.bias.copy()
    after_roll, _ = trim.update(
        0.0, 1.0,
        attitude_error_world=np.array([0.20, 0.0, 0.0]),
        attachment_world=rho,
        attitude_learning=True,
    )
    delta_r = after_roll - prev2
    assert abs(delta_r[0]) < 1.0e-12
    assert delta_r[1] < 0.0 and delta_r[2] > 0.0
    assert abs(float(np.sum(delta_r))) < 1.0e-12

