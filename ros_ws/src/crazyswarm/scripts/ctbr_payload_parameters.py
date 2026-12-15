"""Payload parameter loading and runtime state initialization."""

from collections import deque
from ctbr_parameters import GLOBAL_CTBR_PARAMETER_ROOT
from ctbr_parameters import PAYLOAD_PARAMETER_ROOT
from ctbr_parameters import TRAJECTORY_PARAMETER_ROOT
from nav_msgs.msg import Path
from slung_attitude_trim import SlungAttitudeReferenceTrim, SlungDynamicAttitudeReferenceTrim
from slung_circle_reference import CircleTrajectoryConfig
from slung_circle_reference import PayloadCircleReference
from slung_circle_reference import PayloadFigureEightReference
from slung_attitude_cone_reference import PayloadConeReference
from slung_landing import PayloadTouchdownDetector
from slung_link_calibration import SlungLinkCalibrator
from slung_link_length_report import SlungLinkLengthReporter
from slung_load_controller import PayloadStateObserver
from slung_velocity_free import VelocityFreePayloadObserver
from slung_load_controller import SecondOrderVelocityFilter as PayloadVelocityFilter
from slung_load_controller import SlungLoadConfig
from slung_load_controller import SlungLoadController
from slung_load_controller import attachment_points_from_yaml
from slung_load_controller import link_lengths_vector
from slung_load_controller import takeup_target_distance
from slung_prelift_trajectory import SlungPreliftTrajectory
from slung_potential_avoidance import pair_distances
from slung_transport_guard import SlungSupportTrim
from slung_transport_guard import SlungTransportGuard
from slung_transport_integral import SlungDifferentialHoldIntegral
from ctbr_transport_vehicle_controller import validate_landing_feedforward_settings
import math
import numpy as np
import rospy
import threading


class PayloadParametersMixin:
    """Validate and initialize load control, geometry and mission parameters."""

    def _initialize_payload_parameters(self):
        self.payload_lock = threading.Lock()
        self.latest_payload_state = None
        self.payload_accepted_pose = None
        self.payload_prelift_accepted_state = None
        self.payload_prelift_confirmation_waiting = False
        self.last_valid_payload_geometry = None
        self.payload_link_length_reporter = None
        self.payload_link_length_report_history = None
        self.payload_topic = str(rospy.get_param(
            GLOBAL_CTBR_PARAMETER_ROOT + "/payload_mocap_topic",
            "/load/mocap_state",
        ))
        self.slung_controller = None
        self.payload_height_m = None
        self.payload_hold_s = 0.20
        self.payload_emergency_land_after_s = 0.30
        self.payload_activation_hold_s = 1.0
        self.payload_tension_ramp_s = 2.0
        self.payload_reference_lift_s = 4.0
        self.payload_target_height_m = math.nan
        self.payload_circle_config = CircleTrajectoryConfig()
        self.payload_circle_reference = None
        self.payload_endpoint_sent = False
        self.payload_circle_state = None
        self.payload_circle_landing_yaw = None
        self.payload_circle_previous_correction = None
        self.payload_flight_validation_enabled = False
        self.payload_flight_validation_transport_s = 10.0
        # One-shot mission state: intentionally survives _reset_payload_handoff.
        self.payload_validation_handoff_time = None
        self.payload_validation_landing_started_time = None
        self.payload_validation_landing_stage = ""
        self.payload_validation_ground_since = None
        self.payload_controlled_exit_reason = ""
        self.payload_ground_reference_samples = deque(maxlen=100)
        self.payload_ground_center_z = math.nan
        self.payload_ground_clearance_reference_m = 0.0
        self.payload_landing_profile = None
        self.payload_landing_failure_count = 0
        self.payload_landing_failure_reason = ""
        self.payload_landing_failure_snapshot = None
        self.payload_landing_retry_since = None
        self.payload_landing_retry_count = 0
        self.payload_landing_retry_tick = None
        self.fleet_numerical_fault_reason = ""
        self.fleet_numerical_fault_since = None
        self.fleet_tick_completed_vehicles = set()
        self.fleet_tick_initial_commands = {}
        self.payload_last_reference = None
        self.payload_landing_gain_snapshot = None
        self.payload_landing_rope_directions = None
        self.payload_landing_rope_distances = None
        self.payload_payload_aware_emergency = False
        self.payload_landing_max_speed_mps = .12
        self.payload_landing_max_acceleration_mps2 = .15
        self.payload_landing_gain_transition_s = 2.0
        self.payload_landing_unload_s = 2.0
        self.payload_touchdown_detector = None
        self.payload_unload_start_time = None
        self.payload_landing_trim_at_unload = None
        self.payload_emergency_support = {}
        # Session-level effective geometry survives per-handoff resets.
        self.payload_nominal_link_lengths = np.full(3, np.nan)
        self.payload_link_calibrator = None
        self.payload_link_calibration_enabled = False
        self.payload_link_calibration_applied = False
        self.payload_link_calibration_pending = None
        self.payload_link_calibration_max_relative_speed_mps = .08
        self.payload_link_calibration_hold_reference = None
        self.payload_link_measured_distances = np.full(3, np.nan)
        self.payload_takeup_outward_offset_m = 0.12
        self.payload_takeup_pre_tension_slack_m = 0.05
        self.payload_takeup_distance_tolerance_m = 0.03
        self.payload_takeup_confirm_s = 0.30
        self.payload_takeup_position_tolerance_m = 0.03
        self.payload_takeup_link_angle_tolerance_rad = math.radians(10.0)
        self.payload_transport_link_gain_scale = 0.0
        self.payload_transport_steady_link_gain_scale = 1.0
        self.payload_link_gain_scale_with_blend = True
        self.payload_use_direct_link_gain_ramp = False
        self.payload_disable_static_transport_feedback = False
        self.payload_keep_support_trim = True
        self.payload_ramp_position_hold_gain_scale = 2.0
        self.payload_transport_position_hold_gain_scale = 0.0
        self.payload_transport_feedback_controller = "differential_integral"
        self.payload_transport_pid_integral_gain_scale = 1.0
        self.payload_transport_pid_integral_limit_scale = 1.0
        self.payload_transport_pid_integral_gate_m = 0.20
        self.payload_transport_pid_integral_velocity_weight = 1.0
        self.payload_transport_pid_force_limit_n = 0.06
        self.payload_transport_pid_force_rate_limit_nps = 0.004
        self.payload_attitude_trim_enabled = False
        self.payload_attitude_trim_dynamic_enabled = False
        self.payload_attitude_trim_during_lift_enabled = False
        self.payload_attitude_trim_feedback_max_rate_rps = .5
        self.payload_attitude_trim_feedback_pose_jump_deg = 1.
        self.payload_attitude_trim_feedback_recovery_s = .5
        self._reset_dynamic_attitude_trim_feedback()
        self.payload_attitude_trim_parameters = {}
        self.payload_attitude_trim = None
        self.payload_attitude_trim_landing_bridge = None
        self.payload_yaw_enabled = True
        self.payload_velocity_limit_mps = np.ones(3)
        self.payload_velocity_jump_limit_mps = np.ones(3)
        self.payload_landing_approach_fraction = 0.55
        self.payload_landing_feedforward_parameters = {}
        self.payload_landing_attitude_feedback_scale = 1.
        self.payload_landing_feedforward_gain = 1.
        self.payload_velocity_filter = None
        self.payload_velocity_filter_lock = threading.Lock()
        self.payload_state_observer = None
        self.payload_state_observer_lock = threading.Lock()
        self.payload_velocity_free_W = None
        self.payload_velocity_free_d = None
        self.payload_velocity_free_force_limit_n = 7.060788
        self.payload_fault_since = None
        self.last_transport_overrides = {}
        self.payload_transport_active = False
        self.payload_ready_since = None
        self.payload_transport_start_time = None
        self.payload_transport_start_position = None
        self.payload_transport_start_rotation = None
        self.payload_transport_goal_rotation = None
        self.payload_attitude_reference_enabled = False
        self.payload_attitude_reference_s = 12.0
        self.payload_equilibrium_reference_enabled = False
        self.payload_transport_initial_link_units = None
        self.payload_transport_initial_link_distances = None
        self.payload_transport_goal_link_units = None
        self.payload_transport_vehicle_start_positions = None
        self.payload_takeup_start_time = None
        self.payload_takeup_start_positions = None
        self.payload_takeup_target_positions = None
        self.payload_takeup_ready_since = None
        self.payload_prelift_ready_since = None
        self.payload_prelift_clearance_m = 0.10
        self.payload_prelift_parameters = {}
        self.payload_prelift_integral_parameters = {}
        self.payload_landing_integral_parameters = {}
        self.payload_prelift_reference = None
        self.payload_last_takeup_reference = None
        self.payload_geometry_ready_since = None
        self.payload_mission_hold_time = None
        self.payload_handoff_reference_positions = None
        self.payload_handoff_forces = None
        self.payload_transport_guard = SlungTransportGuard()
        self.payload_support_trim = SlungSupportTrim()
        self.payload_transport_integral = SlungDifferentialHoldIntegral()
        self.payload_transport_integral_enabled = False
        self.payload_independent_potential_avoidance = {
            "enabled": False, "r_min_m": .20, "r_act_m": .34,
            "gain": 1.e-3, "max_accel_mps2": 1.2,
            "barrier_epsilon_m": .005,
        }
        self.payload_transport_integral_last_time = None
        self.payload_safety_reason = ""
        self.payload_minimum_vehicle_distance_m = math.nan
        self.payload_predicted_vehicle_distance_m = math.nan
        self.payload_prelift_confirm_s = 0.50
        self.payload_prelift_vertical_velocity_tolerance_mps = 0.05
        self.payload_ground_clearance_m = math.nan
        self.payload_prelift_ready = False
        self.payload_takeup_taut_latched = False
        self.payload_takeup_diagnostic_interval_s = 1.0
        self.payload_takeup_diagnostic_last_time = None
        self.payload_landing_start_time = None
        self.payload_landing_start_position = None
        self.payload_path_publisher = rospy.Publisher(
            "/load/path", Path, queue_size=1, latch=True
        )
        self.payload_path_message = Path()
        self.payload_path_message.header.frame_id = str(rospy.get_param(
            GLOBAL_CTBR_PARAMETER_ROOT + "/path_frame_id", "world"
        ))
        self.payload_path_last_publish_time = 0.0
        self.payload_path_publish_interval_s = float(rospy.get_param(
            GLOBAL_CTBR_PARAMETER_ROOT + "/path_publish_interval_s", 0.1))
        self.payload_path_max_poses = int(rospy.get_param(
            GLOBAL_CTBR_PARAMETER_ROOT + "/path_max_poses", 1000))
        if (not math.isfinite(self.payload_path_publish_interval_s)
                or self.payload_path_publish_interval_s <= 0):
            raise rospy.ROSInitException("path_publish_interval_s 必须为正的有限数")
        if self.payload_path_max_poses <= 0:
            raise rospy.ROSInitException("path_max_poses 必须为正整数")
        if self.transport_mode == "slung_load":
            try:
                payload = rospy.get_param(PAYLOAD_PARAMETER_ROOT)
                size = np.asarray(payload["size_m"], dtype=float).reshape(3)
                attachment_points = attachment_points_from_yaml(
                    payload["attachment_points_m"]
                )
                report_enabled = payload.get("link_length_report_enabled", True)
                if not isinstance(report_enabled, bool):
                    raise ValueError("link_length_report_enabled 必须为布尔值")
                if report_enabled:
                    self.payload_link_length_reporter = SlungLinkLengthReporter(
                        attachment_points.T,
                        window_s=payload.get("link_length_report_window_s", 3.),
                        level_tolerance_deg=payload.get("link_length_report_level_tolerance_deg", 3.))
                attitude_bandwidth = np.asarray(
                    payload["attitude_bandwidth_hz"], dtype=float
                ).reshape(3)
                link_lengths = link_lengths_vector(
                    payload.get("link_lengths_m", payload.get("link_length_m")),
                    "link_lengths_m",
                )
                self.payload_nominal_link_lengths = link_lengths.copy()
                pos_fast_parameters = payload.get("pos_fast_controller", {})
                coupled_parameters = payload.get("coupled_link_controller", None)
                nominal_link_parameters = payload.get("nominal_link_feedforward", {})
                link_gain_ramp_parameters = payload.get("link_gain_ramp", {})
                yaw_integral_parameters = payload.get("transport_yaw_integral", {})
                if not isinstance(yaw_integral_parameters, dict):
                    raise ValueError("transport_yaw_integral 必须为映射")
                yaw_integral_unknown = set(yaw_integral_parameters) - {
                    "enabled", "gain_nm_per_rad_s", "limit_nm", "rate_limit_nmps"}
                if yaw_integral_unknown:
                    raise ValueError("transport_yaw_integral 参数名无效 %s" %
                                     sorted(yaw_integral_unknown))
                potential_parameters = payload.get("potential_avoidance", {})
                independent_potential_parameters = payload.get(
                    "independent_potential_avoidance", {})
                if not isinstance(pos_fast_parameters, dict):
                    raise ValueError("pos_fast_controller 必须为映射")
                if coupled_parameters is not None and not isinstance(coupled_parameters, dict):
                    raise ValueError("coupled_link_controller 必须为映射")
                if not isinstance(nominal_link_parameters, dict):
                    raise ValueError("nominal_link_feedforward 必须为映射")
                if not isinstance(link_gain_ramp_parameters, dict):
                    raise ValueError("link_gain_ramp 必须为映射")
                if not isinstance(potential_parameters, dict):
                    raise ValueError("potential_avoidance 必须为映射")
                if not isinstance(independent_potential_parameters, dict):
                    raise ValueError("independent_potential_avoidance 必须为映射")

                def _bool_option(mapping, key, default, label):
                    value = mapping.get(key, default)
                    if not isinstance(value, (bool, np.bool_)):
                        raise ValueError("%s 必须为布尔值" % label)
                    return bool(value)

                def _nonneg_float_option(mapping, key, default, label):
                    value = mapping.get(key, default)
                    if isinstance(value, (bool, np.bool_, str, bytes)):
                        raise ValueError("%s 必须为非负有限数" % label)
                    numeric = float(value)
                    if not math.isfinite(numeric) or numeric < 0.0:
                        raise ValueError("%s 必须为非负有限数" % label)
                    return numeric

                def _pos_float_option(mapping, key, default, label):
                    value = mapping.get(key, default)
                    if isinstance(value, (bool, np.bool_, str, bytes)):
                        raise ValueError("%s 必须为正有限数" % label)
                    numeric = float(value)
                    if not math.isfinite(numeric) or numeric <= 0.0:
                        raise ValueError("%s 必须为正有限数" % label)
                    return numeric

                yaw_integral_enabled = _bool_option(
                    yaw_integral_parameters, "enabled", False,
                    "transport_yaw_integral.enabled")
                yaw_integral_gain = _nonneg_float_option(
                    yaw_integral_parameters, "gain_nm_per_rad_s", 1.e-3,
                    "transport_yaw_integral.gain_nm_per_rad_s")
                yaw_integral_limit = _pos_float_option(
                    yaw_integral_parameters, "limit_nm", 1.2e-3,
                    "transport_yaw_integral.limit_nm")
                yaw_integral_rate = _pos_float_option(
                    yaw_integral_parameters, "rate_limit_nmps", 1.5e-4,
                    "transport_yaw_integral.rate_limit_nmps")
                nominal_enabled = _bool_option(
                    nominal_link_parameters, "enabled", True,
                    "nominal_link_feedforward.enabled")
                nominal_method = str(nominal_link_parameters.get(
                    "method", "analytic_or_central_diff"))
                nominal_central_diff_dt_s = _pos_float_option(
                    nominal_link_parameters, "central_diff_dt_s", 0.001,
                    "nominal_link_feedforward.central_diff_dt_s")
                null_space_mode = str(payload.get("null_space_mode", "static_radial"))
                if null_space_mode not in (
                        "static_radial", "potential_ch7", "potential_repulsive", "none"):
                    raise ValueError("null_space_mode 必须是 static_radial/potential_ch7/potential_repulsive/none")
                if null_space_mode == "none" and not getattr(self, "offline_replay", False):
                    raise ValueError("null_space_mode=none 仅供离线回放")
                potential_options = dict(
                    r_min_m=_pos_float_option(potential_parameters, "r_min_m", .22,
                                              "potential_avoidance.r_min_m"),
                    r_max_m=_pos_float_option(potential_parameters, "r_max_m", .98,
                                              "potential_avoidance.r_max_m"),
                    r_act_m=_pos_float_option(potential_parameters, "r_act_m", .55,
                                              "potential_avoidance.r_act_m"),
                    gain_nm=_nonneg_float_option(potential_parameters, "gain_nm", .007,
                                                 "potential_avoidance.gain_nm"),
                    repulsive_gain=_nonneg_float_option(
                        potential_parameters, "repulsive_gain", 3.e-4,
                        "potential_avoidance.repulsive_gain"),
                    tau_null_s=_pos_float_option(potential_parameters, "tau_null_s", .25,
                                                 "potential_avoidance.tau_null_s"),
                    zeta_null=_pos_float_option(potential_parameters, "zeta_null", 1.0,
                                                "potential_avoidance.zeta_null"),
                    max_null_rms_n=_pos_float_option(
                        potential_parameters, "max_null_rms_n", .070,
                        "potential_avoidance.max_null_rms_n"),
                    barrier_epsilon_m=_pos_float_option(
                        potential_parameters, "barrier_epsilon_m", .005,
                        "potential_avoidance.barrier_epsilon_m"),
                    max_filter_dt_s=_pos_float_option(
                        potential_parameters, "max_filter_dt_s", .10,
                        "potential_avoidance.max_filter_dt_s"),
                    sync_potential_to_hold_reference=_bool_option(
                        potential_parameters, "sync_potential_to_hold_reference", True,
                        "potential_avoidance.sync_potential_to_hold_reference"),
                )
                independent_enabled = _bool_option(
                    independent_potential_parameters, "enabled", False,
                    "independent_potential_avoidance.enabled")
                self.payload_independent_potential_avoidance = dict(
                    enabled=independent_enabled,
                    r_min_m=_pos_float_option(
                        independent_potential_parameters, "r_min_m", .20,
                        "independent_potential_avoidance.r_min_m"),
                    r_act_m=_pos_float_option(
                        independent_potential_parameters, "r_act_m", .34,
                        "independent_potential_avoidance.r_act_m"),
                    gain=_nonneg_float_option(
                        independent_potential_parameters, "gain", 1.e-3,
                        "independent_potential_avoidance.gain"),
                    max_accel_mps2=_pos_float_option(
                        independent_potential_parameters, "max_accel_mps2", 1.2,
                        "independent_potential_avoidance.max_accel_mps2"),
                    barrier_epsilon_m=_pos_float_option(
                        independent_potential_parameters, "barrier_epsilon_m", .005,
                        "independent_potential_avoidance.barrier_epsilon_m"),
                )
                ind = self.payload_independent_potential_avoidance
                unknown = ((set(potential_parameters) - set(potential_options))
                           | (set(independent_potential_parameters) - set(ind)))
                if unknown:
                    raise ValueError("势函数参数名无效 %s" % sorted(unknown))
                if min(ind["r_min_m"], potential_options["r_min_m"]) <= .14:
                    raise ValueError("势函数 r_min_m 必须大于 0.14 m")
                if ind["r_act_m"] - ind["r_min_m"] <= ind["barrier_epsilon_m"]:
                    raise ValueError("独立段 r_act_m 与 r_min_m 的间隔必须大于 barrier_epsilon_m")
                if potential_options["zeta_null"] != 1.0:
                    raise ValueError("potential_avoidance.zeta_null 必须为 1.0（临界阻尼）")
                self.payload_link_gain_scale_with_blend = _bool_option(
                    link_gain_ramp_parameters, "scale_with_transport_blend", True,
                    "link_gain_ramp.scale_with_transport_blend")

                pos_fast_perp_only = _bool_option(
                    pos_fast_parameters, "perp_only", True,
                    "pos_fast_controller.perp_only")
                pos_fast_use_se3_ai = _bool_option(
                    pos_fast_parameters, "use_se3_ai", True,
                    "pos_fast_controller.use_se3_ai")
                pos_fast_use_beta_vel = _bool_option(
                    pos_fast_parameters, "use_beta_vel", True,
                    "pos_fast_controller.use_beta_vel")
                pos_fast_use_formation_ff = _bool_option(
                    pos_fast_parameters, "use_formation_ff", True,
                    "pos_fast_controller.use_formation_ff")
                pos_fast_disable_static_pid = _bool_option(
                    pos_fast_parameters, "disable_static_vehicle_pid", True,
                    "pos_fast_controller.disable_static_vehicle_pid")
                pos_fast_keep_support_trim = _bool_option(
                    pos_fast_parameters, "keep_support_trim", True,
                    "pos_fast_controller.keep_support_trim")
                pos_fast_use_closed_loop_alpha = _bool_option(
                    pos_fast_parameters, "use_closed_loop_angular_accel_in_ai", False,
                    "pos_fast_controller.use_closed_loop_angular_accel_in_ai")

                transport_force_mode = str(payload.get("transport_force_mode", "coupled"))
                link_kq = float(payload["link_kq"])
                link_komega = float(payload["link_komega"])
                link_integral_gain = float(payload["link_integral_gain"])
                link_force_limit = float(payload.get("link_force_correction_limit_n", 0.12))
                link_force_rate_limit = float(payload.get(
                    "link_force_correction_rate_limit_nps", 5.0))
                if transport_force_mode == "pos_fast":
                    self.payload_disable_static_transport_feedback = pos_fast_disable_static_pid
                    self.payload_keep_support_trim = pos_fast_keep_support_trim
                    self.payload_use_direct_link_gain_ramp = True
                    use_closed_loop_alpha_in_ai = pos_fast_use_closed_loop_alpha
                elif transport_force_mode == "coupled" and coupled_parameters is not None:
                    link_kq = _nonneg_float_option(
                        coupled_parameters, "kq", link_kq, "coupled_link_controller.kq")
                    link_komega = _nonneg_float_option(
                        coupled_parameters, "komega", link_komega,
                        "coupled_link_controller.komega")
                    link_integral_gain = _nonneg_float_option(
                        coupled_parameters, "kq_integral", link_integral_gain,
                        "coupled_link_controller.kq_integral")
                    link_force_limit = _pos_float_option(
                        coupled_parameters, "max_link_force_n", link_force_limit,
                        "coupled_link_controller.max_link_force_n")
                    link_force_rate_limit = _pos_float_option(
                        coupled_parameters, "max_link_force_rate_nps", link_force_rate_limit,
                        "coupled_link_controller.max_link_force_rate_nps")
                    self.payload_disable_static_transport_feedback = _bool_option(
                        coupled_parameters, "disable_static_vehicle_pid", True,
                        "coupled_link_controller.disable_static_vehicle_pid")
                    self.payload_keep_support_trim = _bool_option(
                        coupled_parameters, "keep_support_trim", True,
                        "coupled_link_controller.keep_support_trim")
                    self.payload_use_direct_link_gain_ramp = True
                    use_closed_loop_alpha_in_ai = _bool_option(
                        coupled_parameters, "use_closed_loop_angular_accel_in_ai", False,
                        "coupled_link_controller.use_closed_loop_angular_accel_in_ai")
                else:
                    self.payload_disable_static_transport_feedback = False
                    self.payload_keep_support_trim = True
                    self.payload_use_direct_link_gain_ramp = False
                    use_closed_loop_alpha_in_ai = True
                qid_conditioning = payload.get("qid_conditioning")
                if qid_conditioning is not None and not isinstance(qid_conditioning, dict):
                    raise ValueError("qid_conditioning 必须为字典")
                qid_conditioning = qid_conditioning or {}
                qid_max_deviation_deg = _nonneg_float_option(
                    qid_conditioning, "max_deviation_deg",
                    payload.get("qid_max_deviation_deg", 0.0),
                    "qid_conditioning.max_deviation_deg")
                qid_tension_blend_n = _nonneg_float_option(
                    qid_conditioning, "tension_blend_n",
                    payload.get("qid_tension_blend_n", 0.0),
                    "qid_conditioning.tension_blend_n")
                qid_filter_tau_s = _nonneg_float_option(
                    qid_conditioning, "filter_tau_s",
                    payload.get("qid_filter_tau_s", 0.0),
                    "qid_conditioning.filter_tau_s")
                enabled = payload.get("link_calibration_enabled", False)
                if not isinstance(enabled, bool):
                    raise ValueError("link_calibration_enabled 必须为布尔值")
                self.payload_link_calibration_enabled = enabled
                try:
                    self.payload_link_calibrator = SlungLinkCalibrator(
                        link_lengths,
                        window_s=float(payload.get("link_calibration_window_s", 5.)),
                        max_adjustment_m=float(payload.get("link_calibration_max_adjustment_m", .03)),
                        max_spread_m=float(payload.get("link_calibration_max_spread_m", .006)),
                        max_drift_mps=float(payload.get("link_calibration_max_drift_mps", .003)),
                        max_sample_gap_s=float(payload.get("link_calibration_max_sample_gap_s", .10)),
                        min_samples=payload.get("link_calibration_min_samples", 100),
                    )
                    self.payload_link_calibration_max_relative_speed_mps = float(
                        payload.get("link_calibration_max_relative_speed_mps", .08))
                    if (not math.isfinite(self.payload_link_calibration_max_relative_speed_mps)
                            or self.payload_link_calibration_max_relative_speed_mps <= 0):
                        raise ValueError("max_relative_speed_mps 必须为正的有限数")
                except (TypeError, ValueError) as error:
                    raise ValueError("link_calibration 参数无效：%s" % error)
                load_cfg = SlungLoadConfig(
                    payload_mass_kg=float(payload["mass_kg"]),
                    gravity_mps2=float(rospy.get_param(
                        GLOBAL_CTBR_PARAMETER_ROOT + "/gravity_mps2", 9.80665
                    )),
                    payload_size_m=size,
                    payload_inertia_kgm2=payload["inertia_diag_kgm2"],
                    attachment_points_m=attachment_points,
                    link_length_m=float(np.mean(link_lengths)),
                    link_lengths_m=link_lengths,
                    position_gain=np.asarray(payload["position_gain"], dtype=float),
                    velocity_gain=np.asarray(payload["velocity_gain"], dtype=float),
                    integral_gain=np.asarray(payload["integral_gain"], dtype=float),
                    integral_limit=np.asarray(payload["integral_limit"], dtype=float),
                    c1=float(payload["c1"]),
                    force_norm_epsilon=float(payload["force_norm_epsilon"]),
                    tension_pinv_tolerance=float(payload["tension_pinv_tolerance"]),
                    link_kq=link_kq,
                    link_komega=link_komega,
                    link_integral_gain=link_integral_gain,
                    link_integral_limit=np.asarray(
                        payload["link_integral_limit"], dtype=float
                    ),
                    outward_bias_fraction=float(payload.get("outward_bias_fraction", 0.0)),
                    outward_bias_max_n=float(payload.get("outward_bias_max_n", 0.0)),
                    force_dot_limit_nps=float(payload.get("force_dot_limit_nps", 20.0)),
                    link_force_correction_limit_n=link_force_limit,
                    link_force_correction_rate_limit_nps=link_force_rate_limit,
                    transport_force_mode=transport_force_mode,
                    null_space_mode=null_space_mode,
                    potential_avoidance=potential_options,
                    se3_kx=float(payload.get("velocity_free_kx", 1.0)),
                    se3_kxtilde=float(payload.get("velocity_free_kxtilde", 16.0)),
                    se3_W=getattr(self, "payload_velocity_free_W", None),
                    se3_d=getattr(self, "payload_velocity_free_d", None),
                    se3_force_limit_n=getattr(
                        self, "payload_velocity_free_force_limit_n", 7.060788),
                    transport_yaw_integral_enabled=yaw_integral_enabled,
                    transport_yaw_integral_gain_nm_per_rad_s=yaw_integral_gain,
                    transport_yaw_integral_limit_nm=yaw_integral_limit,
                    transport_yaw_integral_rate_limit_nmps=yaw_integral_rate,
                    pos_fast_kp=pos_fast_parameters.get(
                        "kp", payload.get("pos_fast_kp", [6.0, 6.0, 6.0])),
                    pos_fast_kv=pos_fast_parameters.get(
                        "kv", payload.get("pos_fast_kv", [4.0, 4.0, 4.0])),
                    pos_fast_perp_only=pos_fast_perp_only,
                    pos_fast_use_se3_ai=pos_fast_use_se3_ai,
                    pos_fast_use_beta_vel=pos_fast_use_beta_vel,
                    pos_fast_use_formation_ff=pos_fast_use_formation_ff,
                    pos_fast_max_perp_force_n=_pos_float_option(
                        pos_fast_parameters, "max_perp_force_n",
                        payload.get("pos_fast_max_perp_force_n", 0.40),
                        "pos_fast_controller.max_perp_force_n"),
                    pos_fast_max_perp_force_rate_nps=_pos_float_option(
                        pos_fast_parameters, "max_perp_force_rate_nps",
                        payload.get("pos_fast_max_perp_force_rate_nps", 20.0),
                        "pos_fast_controller.max_perp_force_rate_nps"),
                    use_closed_loop_angular_accel_in_ai=use_closed_loop_alpha_in_ai,
                    nominal_link_feedforward_enabled=nominal_enabled,
                    nominal_link_feedforward_method=nominal_method,
                    nominal_link_central_diff_dt_s=nominal_central_diff_dt_s,
                    qid_max_deviation_deg=qid_max_deviation_deg,
                    qid_tension_blend_n=qid_tension_blend_n,
                    qid_filter_tau_s=qid_filter_tau_s,
                )
                self.slung_controller = SlungLoadController(load_cfg)
                self.payload_height_m = float(size[2])
                self.payload_hold_s = float(payload.get("mocap_hold_s", 0.20))
                self.payload_emergency_land_after_s = float(
                    payload.get("emergency_land_after_s", 0.30)
                )
                payload_filter_cutoff_hz = float(
                    payload.get("velocity_filter_cutoff_hz", 5.0)
                )
                payload_filter_max_dt = float(
                    payload.get("velocity_filter_max_dt", 0.05)
                )
                self.payload_velocity_limit_mps = np.asarray(
                    payload.get("velocity_limit_mps", [1.0, 1.0, 1.0]),
                    dtype=float,
                ).reshape(-1)
                self.payload_velocity_jump_limit_mps = np.asarray(
                    payload.get("velocity_jump_limit_mps", [0.8, 0.8, 0.8]),
                    dtype=float,
                ).reshape(-1)
                if self.payload_velocity_limit_mps.size == 1:
                    self.payload_velocity_limit_mps = np.full(
                        3, float(self.payload_velocity_limit_mps[0])
                    )
                if self.payload_velocity_jump_limit_mps.size == 1:
                    self.payload_velocity_jump_limit_mps = np.full(
                        3, float(self.payload_velocity_jump_limit_mps[0])
                    )
                if (self.payload_velocity_limit_mps.size != 3 or
                        self.payload_velocity_jump_limit_mps.size != 3 or
                        not np.all(np.isfinite(self.payload_velocity_limit_mps)) or
                        not np.all(np.isfinite(self.payload_velocity_jump_limit_mps)) or
                        np.any(self.payload_velocity_limit_mps <= 0.0) or
                        np.any(self.payload_velocity_jump_limit_mps <= 0.0)):
                    raise ValueError(
                        "负载速度限幅和跳变限幅必须是三个正的有限数值"
                    )
                self.payload_velocity_filter = PayloadVelocityFilter(
                    cutoff_hz=payload_filter_cutoff_hz,
                    max_dt=payload_filter_max_dt,
                    max_speed_mps=self.payload_velocity_limit_mps,
                    max_jump_mps=self.payload_velocity_jump_limit_mps,
                )
                observer_enabled = payload.get("state_observer_enabled", True)
                if not isinstance(observer_enabled, bool):
                    raise ValueError("state_observer_enabled 必须为布尔值")
                feedback_mode = payload.get("state_feedback_mode", "pose_observer")
                if feedback_mode not in ("pose_observer", "velocity_free_beta"):
                    raise ValueError("state_feedback_mode must be pose_observer or velocity_free_beta")
                if feedback_mode == "velocity_free_beta" and not observer_enabled:
                    raise ValueError("velocity_free_beta requires state_observer_enabled=true")
                if observer_enabled:
                    sampling = {}
                    for name, default in (
                            ("observer_min_dt_s", .005),
                            ("observer_nominal_dt_s", .01),
                            ("observer_attitude_innovation_margin_deg", 5.)):
                        value = payload.get(name, default)
                        if isinstance(value, (bool, np.bool_)):
                            raise ValueError(name + " 必须为正的有限数")
                        value = float(value)
                        if not math.isfinite(value) or value <= 0.0:
                            raise ValueError(name + " 必须为正的有限数")
                        sampling[name] = value
                    position_margin = payload.get("observer_position_innovation_margin_m", .02)
                    if np.asarray(position_margin).dtype.kind == "b":
                        raise ValueError("observer_position_innovation_margin_m 必须为正的有限数")
                    observer_class = (VelocityFreePayloadObserver if feedback_mode == "velocity_free_beta"
                                      else PayloadStateObserver)
                    beta_options = {}
                    if feedback_mode == "velocity_free_beta":
                        self.payload_velocity_free_kx = float(payload.get("velocity_free_kx", 1.0))
                        self.payload_velocity_free_kxtilde = float(
                            payload.get("velocity_free_kxtilde", 16.0))
                        if (not math.isfinite(self.payload_velocity_free_kx)
                                or self.payload_velocity_free_kx <= 0.
                                or not math.isfinite(self.payload_velocity_free_kxtilde)
                                or self.payload_velocity_free_kxtilde < 0.):
                            raise ValueError("velocity_free_kx/kxtilde 无效")
                        inertia_diag = load_cfg.payload_inertia_kgm2
                        se3_kR = inertia_diag * (2.0 * math.pi * attitude_bandwidth) ** 2
                        wbar = se3_kR / self.payload_velocity_free_kx
                        wbar[:2] = float(np.mean(wbar[:2]))
                        yaw_ratio = float(wbar[2] / wbar[0])
                        if not math.isfinite(yaw_ratio) or yaw_ratio <= 0.:
                            raise ValueError("SE(3) 姿态权重无法从当前姿态刚度派生")
                        wbar[1] = wbar[0] * (1.0 + min(.4 * yaw_ratio, .15))
                        se3_weight_diagonal = np.sum(wbar) - 2.0 * wbar
                        if (np.any(se3_weight_diagonal <= 0.)
                                or len(np.unique(se3_weight_diagonal)) != 3):
                            raise ValueError("SE(3) W 必须正定且三个特征值互异")
                        self.payload_velocity_free_W = np.diag(se3_weight_diagonal)
                        self.payload_velocity_free_d = (
                            2.0 * load_cfg.payload_mass_kg
                            * float(np.mean(load_cfg.position_gain))
                            / self.payload_velocity_free_kx)
                        if (not math.isfinite(self.payload_velocity_free_d)
                                or self.payload_velocity_free_d <= 0.):
                            raise ValueError("SE(3) 平移刚度无法从当前负载参数派生")
                        vehicle_thrust_budget = sum(float(rospy.get_param(
                            "/ctbr_controller_cf%d/max_total_thrust_newton" % int(entry["id"]),
                            1.176798)) for entry in self.vehicle_configs)
                        self.payload_velocity_free_force_limit_n = float(payload.get(
                            "velocity_free_force_limit_n", 2.0 * vehicle_thrust_budget))
                        if (not math.isfinite(self.payload_velocity_free_force_limit_n)
                                or self.payload_velocity_free_force_limit_n <= 0.):
                            raise ValueError("velocity_free_force_limit_n 必须为正有限值")
                        # The controller object already holds this mutable config;
                        # keep its potential weights identical to beta's observer.
                        load_cfg.se3_kx = self.payload_velocity_free_kx
                        load_cfg.se3_kxtilde = self.payload_velocity_free_kxtilde
                        load_cfg.se3_W = self.payload_velocity_free_W.copy()
                        load_cfg.se3_d = self.payload_velocity_free_d
                        load_cfg.se3_force_limit_n = self.payload_velocity_free_force_limit_n
                        default_moment_limit = (
                            self.payload_velocity_free_force_limit_n
                            * float(np.max(np.linalg.norm(attachment_points, axis=0))))
                        load_cfg.se3_moment_limit_nm = float(payload.get(
                            "velocity_free_moment_limit_nm", default_moment_limit))
                        if (not math.isfinite(load_cfg.se3_moment_limit_nm)
                                or load_cfg.se3_moment_limit_nm <= 0.):
                            raise ValueError("velocity_free_moment_limit_nm 必须为正有限值")
                        beta_options = dict(
                            kappa_position=payload.get("velocity_free_kappa_position_per_s", 12.),
                            kappa_attitude=payload.get("velocity_free_kappa_attitude_per_s", 20.),
                            attitude_weights=se3_weight_diagonal,
                            initial_offset_m=payload.get("velocity_free_initial_offset_m", .001),
                        )
                    self.payload_state_observer = observer_class(
                        **beta_options,
                        position_gain=float(payload.get("observer_position_gain", 0.35)),
                        velocity_gain=float(payload.get("observer_velocity_gain", 0.08)),
                        acceleration_gain=float(payload.get("observer_acceleration_gain", 0.02)),
                        attitude_gain=float(payload.get("observer_attitude_gain", 0.35)),
                        angular_rate_gain=float(payload.get("observer_angular_rate_gain", 0.08)),
                        max_dt=float(payload.get("observer_max_dt", 0.05)),
                        max_velocity_mps=payload.get(
                            "observer_max_velocity_mps", [1.0, 1.0, 1.0]
                        ),
                        max_acceleration_mps2=payload.get(
                            "observer_max_acceleration_mps2", [8.0, 8.0, 8.0]
                        ),
                        max_body_rate_rps=payload.get(
                            "observer_max_body_rate_rps", [8.0, 8.0, 8.0]
                        ),
                        min_samples=int(payload.get("observer_min_samples", 3)),
                        min_dt_s=sampling["observer_min_dt_s"],
                        nominal_dt_s=sampling["observer_nominal_dt_s"],
                        position_innovation_margin_m=position_margin,
                        attitude_innovation_margin_rad=math.radians(
                            sampling["observer_attitude_innovation_margin_deg"]),
                    )
                    rospy.loginfo(
                        "负载状态反馈 %s：仅使用 NOKOV 位姿；"
                        "至少等待 %d 个样本。",
                        feedback_mode,
                        self.payload_state_observer.min_samples,
                    )
                self.payload_activation_hold_s = float(
                    payload.get("activation_hold_s", 1.0)
                )
                self.payload_tension_ramp_s = float(
                    payload.get("tension_ramp_s", 2.0)
                )
                self.payload_reference_lift_s = float(
                    payload.get("reference_lift_s", 4.0)
                )
                target_height = payload.get("target_payload_height_m", None)
                self.payload_target_height_m = (
                    math.nan if target_height is None else float(target_height)
                )
                self.payload_circle_config = CircleTrajectoryConfig.from_mapping(
                    payload.get("trajectory", {}))
                enabled = payload.get("flight_validation_enabled", False)
                if not isinstance(enabled, bool):
                    raise ValueError("flight_validation_enabled 必须为布尔值")
                # Moving missions always use the coordinated release sequence.
                # Only hover reads the configurable transport deadline.
                self.payload_flight_validation_enabled = enabled or self.payload_circle_config.mode != "hover"
                if self.payload_circle_config.mode == "hover":
                    self.payload_flight_validation_transport_s = float(
                        payload.get("flight_validation_transport_s", 10.0))
                    if (not math.isfinite(self.payload_flight_validation_transport_s)
                            or self.payload_flight_validation_transport_s <= 0):
                        raise ValueError("flight_validation_transport_s 必须为正的有限数")
                self.payload_takeup_outward_offset_m = float(
                    payload.get("takeup_outward_offset_m", 0.12)
                )
                self.payload_takeup_pre_tension_slack_m = float(
                    payload.get("takeup_pre_tension_slack_m", 0.05)
                )
                self.payload_takeup_distance_tolerance_m = float(
                    payload.get("takeup_distance_tolerance_m", 0.03)
                )
                self.payload_takeup_confirm_s = float(
                    payload.get("takeup_confirm_s", 0.30)
                )
                self.payload_takeup_diagnostic_interval_s = float(
                    payload.get("takeup_diagnostic_interval_s", 1.0)
                )
                self.payload_takeup_position_tolerance_m = float(
                    payload.get("takeup_position_tolerance_m", 0.03)
                )
                self.payload_takeup_link_angle_tolerance_rad = math.radians(float(
                    payload.get("takeup_link_angle_tolerance_deg", 10.0)
                ))
                self.payload_prelift_clearance_m = float(
                    payload.get("prelift_clearance_m", 0.10)
                )
                self.payload_prelift_parameters = {
                    "clearance_m": self.payload_prelift_clearance_m,
                    "clearance_margin_m": float(payload.get("prelift_clearance_margin_m", 0.02)),
                    "speed_mps": float(payload.get("prelift_speed_mps", 0.05)),
                    "acceleration_mps2": float(payload.get("prelift_acceleration_mps2", 0.05)),
                    "max_rise_m": float(payload.get("prelift_max_reference_rise_m", 1.8)),
                    "max_lead_m": float(payload.get("prelift_max_reference_lead_m", 1.6)),
                    "timeout_s": float(payload.get("prelift_timeout_s", 60.0)),
                    "alignment_duration_s": float(payload.get("prelift_alignment_duration_s", 2.0)),
                    "lead_hold_s": float(payload.get("prelift_lead_hold_s", 10.0)),
                    "position_gain_scale": payload.get(
                        "prelift_independent_position_gain_scale", [3.0, 3.0, 1.0]
                    ),
                    "velocity_gain_scale": payload.get(
                        "prelift_independent_velocity_gain_scale", [1.5, 1.5, 1.0]
                    ),
                    "max_tilt_rad": math.radians(float(
                        payload.get("prelift_max_tilt_deg", 12.0)
                    )),
                }
                SlungPreliftTrajectory(**self.payload_prelift_parameters)
                self.payload_prelift_integral_parameters = {
                    "prelift_vertical_integral_limit": float(payload.get(
                        "prelift_vertical_integral_limit", 8.0)),
                    "prelift_vertical_integral_rate_limit": float(payload.get(
                        "prelift_vertical_integral_rate_limit", 0.5)),
                    "prelift_vertical_feedback_limit_mps2": float(payload.get(
                        "prelift_vertical_feedback_limit_mps2", 12.0)),
                    "prelift_vertical_integral_gate_m": (
                        self.payload_prelift_parameters["max_lead_m"] + 0.05),
                }
                if any(not math.isfinite(v) or v <= 0.0
                       for v in self.payload_prelift_integral_parameters.values()):
                    raise ValueError("预抬竖直积分/加速度限幅必须为正的有限数")
                self.payload_landing_integral_parameters = {
                    "landing_vertical_integral_limit": float(payload.get(
                        "landing_vertical_integral_limit", 2.0)),
                    "landing_vertical_integral_rate_limit": float(payload.get(
                        "landing_vertical_integral_rate_limit", 0.5)),
                    "landing_vertical_feedback_limit_mps2": float(payload.get(
                        "landing_vertical_feedback_limit_mps2", 8.0)),
                }
                if any(not math.isfinite(v) or v <= 0.0
                       for v in self.payload_landing_integral_parameters.values()):
                    raise ValueError("landing_vertical 积分/加速度限幅必须为正的有限数")
                ff_enabled, ff_tau, ff_limits = validate_landing_feedforward_settings(
                    payload.get("landing_attitude_feedforward_enabled", False),
                    payload.get("landing_attitude_feedforward_filter_tau_s", .10),
                    payload.get("landing_attitude_feedforward_limit_rps", [.6, .6, .5]))
                self.payload_landing_feedforward_parameters = {
                    "payload_landing_attitude_feedforward_enabled": ff_enabled,
                    "payload_landing_attitude_feedforward_filter_tau_s": ff_tau,
                    "payload_landing_attitude_feedforward_limit_rps": ff_limits,
                }
                for key, attr in (
                        ("landing_payload_attitude_feedback_scale", "payload_landing_attitude_feedback_scale"),
                        ("landing_attitude_feedforward_gain", "payload_landing_feedforward_gain")):
                    value = payload.get(key, 1.)
                    if isinstance(value, (bool, np.bool_, str, bytes)):
                        raise ValueError(key + " 必须是 0 到 1 的有限数")
                    value = float(value)
                    if not math.isfinite(value) or not 0. <= value <= 1.:
                        raise ValueError(key + " 必须是 0 到 1 的有限数")
                    setattr(self, attr, value)
                self.payload_prelift_confirm_s = float(
                    payload.get("prelift_confirm_s", 0.50)
                )
                self.payload_prelift_vertical_velocity_tolerance_mps = float(
                    payload.get("prelift_vertical_velocity_tolerance_mps", 0.05)
                )
                self.payload_transport_link_gain_scale = float(
                    payload.get("transport_link_gain_scale", 0.0)
                )
                self.payload_transport_steady_link_gain_scale = float(
                    payload.get("transport_link_steady_gain_scale", 1.0)
                )
                self.payload_ramp_position_hold_gain_scale = float(
                    payload.get("ramp_position_hold_gain_scale", 2.0)
                )
                self.payload_transport_position_hold_gain_scale = float(
                    payload.get("transport_position_hold_gain_scale", 0.0)
                )
                self.payload_transport_feedback_controller = str(payload.get(
                    "transport_feedback_controller", "differential_integral"))
                if self.payload_transport_feedback_controller not in (
                        "differential_integral", "native_position_pid"):
                    raise ValueError(
                        "transport_feedback_controller 必须为 differential_integral 或 native_position_pid")
                if (self.payload_transport_feedback_controller == "native_position_pid"
                        and load_cfg.transport_force_mode != "reference_cascade"):
                    if not self.payload_disable_static_transport_feedback:
                        raise ValueError("native_position_pid 仅支持 reference_cascade")
                    # Keep the mode switch one-line in YAML when static
                    # vehicle PID isolation is enabled for coupled/pos_fast.
                    rospy.logwarn(
                        "transport_force_mode=%s disables legacy native_position_pid",
                        load_cfg.transport_force_mode)
                    self.payload_transport_feedback_controller = "differential_integral"
                self.payload_transport_pid_integral_gain_scale = float(payload.get(
                    "transport_position_pid_integral_gain_scale", 1.0))
                self.payload_transport_pid_integral_limit_scale = float(payload.get(
                    "transport_position_pid_integral_limit_scale", 1.0))
                self.payload_transport_pid_integral_gate_m = float(payload.get(
                    "transport_position_pid_integral_gate_m", 0.20))
                integral_velocity_weight = payload.get(
                    "transport_position_pid_integral_velocity_weight", 1.0)
                if (isinstance(integral_velocity_weight, (bool, np.bool_))
                        or not isinstance(integral_velocity_weight, (int, float, np.integer, np.floating))
                        or not math.isfinite(float(integral_velocity_weight))
                        or integral_velocity_weight < 0.0):
                    raise ValueError("transport_position_pid_integral_velocity_weight 必须为非负的有限数")
                self.payload_transport_pid_integral_velocity_weight = float(integral_velocity_weight)
                self.payload_transport_pid_force_limit_n = float(payload.get(
                    "transport_position_pid_force_limit_n", 0.06))
                self.payload_transport_pid_force_rate_limit_nps = float(payload.get(
                    "transport_position_pid_force_rate_limit_nps", 0.004))
                if any(not math.isfinite(v) or v <= 0.0 for v in (
                        self.payload_transport_pid_integral_gain_scale,
                        self.payload_transport_pid_integral_limit_scale,
                        self.payload_transport_pid_integral_gate_m,
                        self.payload_transport_pid_force_limit_n,
                        self.payload_transport_pid_force_rate_limit_nps)):
                    raise ValueError("transport native position PID 参数必须为正的有限数")
                self.payload_attitude_reference_enabled = payload.get(
                    "transport_attitude_reference_enabled", False)
                self.payload_equilibrium_reference_enabled = payload.get(
                    "transport_equilibrium_reference_enabled", False)
                self.payload_attitude_reference_s = float(payload.get(
                    "transport_attitude_reference_s", self.payload_reference_lift_s))
                if (not isinstance(self.payload_attitude_reference_enabled, bool)
                        or not isinstance(self.payload_equilibrium_reference_enabled, bool)
                        or not math.isfinite(self.payload_attitude_reference_s)
                        or self.payload_attitude_reference_s <= 0.0):
                    raise ValueError("transport_attitude_reference_enabled/s 必须为布尔值/正有限秒数")
                if (load_cfg.transport_force_mode == "reference_cascade"
                        and (not self.payload_attitude_reference_enabled
                             or not self.payload_equilibrium_reference_enabled
                             or self.payload_ramp_position_hold_gain_scale <= 0.0
                             or self.payload_transport_position_hold_gain_scale <= 0.0)):
                    raise ValueError("reference_cascade 需要启用姿态/平衡构型参考以及正的位置保持增益")
                if self.payload_circle_config.mode in ("circle", "figure_eight", "attitude_cone"):
                    mode = self.payload_circle_config.mode
                    if str(rospy.get_param(TRAJECTORY_PARAMETER_ROOT + "/trajectory_mode", "circle")) != "hover":
                        raise ValueError("payload %s 轨迹需要 ctbr_trajectory.trajectory_mode=hover" % mode)
                    reference_type = {"circle":PayloadCircleReference,
                                      "figure_eight":PayloadFigureEightReference,
                                      "attitude_cone":PayloadConeReference}[mode]
                    motion = reference_type(np.zeros(3), 0., self.payload_circle_config)
                    reference_end = max(self.payload_attitude_reference_s,
                                        self.payload_tension_ramp_s + self.payload_reference_lift_s)
                    # Planned duration for logs and replay checks, not the trigger.
                    self.payload_flight_validation_transport_s = (
                        reference_end + self.payload_circle_config.settle_s + motion.duration)
                self.payload_attitude_trim_enabled = payload.get("transport_attitude_trim_enabled", False)
                if not isinstance(self.payload_attitude_trim_enabled, bool):
                    raise ValueError("transport_attitude_trim_enabled 必须为布尔值")
                self.payload_attitude_trim_dynamic_enabled = payload.get(
                    "transport_attitude_trim_dynamic_enabled", False)
                if not isinstance(self.payload_attitude_trim_dynamic_enabled, bool):
                    raise ValueError("transport_attitude_trim_dynamic_enabled 必须为布尔值")
                self.payload_attitude_trim_during_lift_enabled = payload.get(
                    "transport_attitude_trim_during_lift_enabled", False)
                if not isinstance(self.payload_attitude_trim_during_lift_enabled, bool):
                    raise ValueError("transport_attitude_trim_during_lift_enabled 必须为布尔值")
                for name, default in (("max_rate_rps", .5), ("pose_jump_deg", 1.), ("recovery_s", .5)):
                    key = "transport_attitude_trim_feedback_" + name
                    value = payload.get(key, default)
                    if isinstance(value, bool):
                        raise ValueError(key + " 必须为正有限数")
                    value = float(value)
                    if not math.isfinite(value) or value <= 0.:
                        raise ValueError(key + " 必须为正有限数")
                    setattr(self, "payload_attitude_trim_feedback_" + name, value)
                if (self.payload_attitude_trim_enabled
                        and load_cfg.transport_force_mode != "reference_cascade"):
                    if not self.payload_disable_static_transport_feedback:
                        raise ValueError("transport_attitude_trim 仅支持 reference_cascade")
                    rospy.logwarn(
                        "transport_force_mode=%s disables legacy transport_attitude_trim",
                        load_cfg.transport_force_mode)
                    self.payload_attitude_trim_enabled = False
                self.payload_attitude_trim_parameters = dict(
                    gain_per_s=payload.get("transport_attitude_trim_gain_per_s", [.05, .05, .02]),
                    max_offset_m=payload.get("transport_attitude_trim_limit_m", .01),
                    max_rate_mps=payload.get("transport_attitude_trim_rate_limit_mps", .001),
                    max_acceleration_mps2=payload.get("transport_attitude_trim_acceleration_limit_mps2", .001),
                    adaptation_interval_s=payload.get("transport_attitude_trim_interval_s", 1.),
                )
                try:
                    trim_type = (SlungDynamicAttitudeReferenceTrim
                                 if self.payload_attitude_trim_dynamic_enabled else SlungAttitudeReferenceTrim)
                    self.payload_attitude_trim = trim_type(
                        load_cfg.attachment_points_m, enabled=self.payload_attitude_trim_enabled,
                        **self.payload_attitude_trim_parameters)
                except (TypeError, ValueError) as error:
                    raise ValueError("transport_attitude_trim 参数无效：%s" % error) from error
                self.payload_transport_guard = SlungTransportGuard(
                    min_distance_m=float(payload.get("minimum_vehicle_distance_m", 0.30)),
                    prediction_s=float(payload.get("separation_prediction_s", 0.35)),
                    height_error_m=float(payload.get("transport_height_error_limit_m", 0.08)),
                    confirm_s=float(payload.get("transport_fault_confirm_s", 0.20)),
                )
                support_lower_limit = (
                    float(payload.get("transport_support_trim_lower_limit_n", 0.0))
                    if self.payload_disable_static_transport_feedback
                    else 0.0
                )
                support_attitude_gain = (
                    float(payload.get("transport_support_attitude_integral_gain_n_per_rad_s", 0.0))
                    if self.payload_disable_static_transport_feedback
                    else 0.0
                )
                support_attitude_rate = float(payload.get(
                    "transport_support_attitude_trim_rate_nps", 0.015))
                self.payload_support_trim = SlungSupportTrim(
                    limit_n=float(payload.get("transport_support_trim_limit_n", 0.25)),
                    integral_gain=float(payload.get("transport_support_integral_gain_npm_s", 0.20)),
                    rate_limit_nps=float(payload.get("transport_support_trim_rate_nps", 0.03)),
                    lower_limit_n=support_lower_limit,
                    attitude_integral_gain=support_attitude_gain,
                    attitude_rate_limit_nps=support_attitude_rate,
                )
                self.payload_transport_integral_enabled = payload.get("transport_hold_integral_enabled", False)
                if not isinstance(self.payload_transport_integral_enabled, bool):
                    raise ValueError("transport_hold_integral_enabled must be boolean")
                try:
                    self.payload_transport_integral = SlungDifferentialHoldIntegral(
                        gain_npm_s=payload.get("transport_hold_integral_gain_npm_s", .02),
                        limit_n=payload.get("transport_hold_integral_force_limit_n", .03),
                        rate_limit_nps=payload.get("transport_hold_integral_rate_limit_nps", .002),
                    )
                except ValueError as error:
                    raise ValueError("transport_hold_integral: %s" % error) from error
                self.payload_landing_max_speed_mps = float(payload.get("landing_payload_max_speed_mps", .12))
                self.payload_landing_max_acceleration_mps2 = float(payload.get("landing_payload_max_acceleration_mps2", .15))
                self.payload_landing_gain_transition_s = float(payload.get("landing_gain_transition_s", 2.0))
                self.payload_landing_unload_s = float(payload.get("landing_unload_s", 2.0))
                if any(not math.isfinite(v) or v <= 0 for v in (
                        self.payload_landing_max_speed_mps, self.payload_landing_max_acceleration_mps2,
                        self.payload_landing_gain_transition_s, self.payload_landing_unload_s)):
                    raise ValueError("负载降落速度/加速度/交接时间必须为正的有限数")
                self.payload_touchdown_parameters = dict(
                    clearance_tolerance_m=float(payload.get("landing_touchdown_tolerance_m", .015)),
                    contact_margin_m=float(payload.get("landing_touchdown_contact_margin_m", .006)),
                    speed_limit_mps=float(payload.get("landing_touchdown_speed_mps", .05)),
                    confirm_s=float(payload.get("landing_touchdown_confirm_s", .30)),
                    window_s=float(payload.get("landing_touchdown_window_s", .40)),
                    max_height_span_m=float(payload.get("landing_touchdown_height_span_m", .012)),
                    timeout_s=float(payload.get("landing_touchdown_timeout_s", 4.0)),
                )
                self.payload_touchdown_detector = PayloadTouchdownDetector(**self.payload_touchdown_parameters)
                self.payload_yaw_enabled = payload.get("yaw_channel_enabled", True)
                if not isinstance(self.payload_yaw_enabled, bool):
                    raise ValueError("yaw_channel_enabled 必须为布尔值")
                if self.payload_circle_config.mode in ("circle", "figure_eight", "attitude_cone") and not self.payload_yaw_enabled:
                    raise ValueError("payload %s 轨迹航向控制需要 yaw_channel_enabled=true" % self.payload_circle_config.mode)
                self.payload_landing_approach_fraction = float(
                    payload.get("landing_approach_fraction", 0.55)
                )
                if self.payload_hold_s < 0.0 or self.payload_emergency_land_after_s < self.payload_hold_s:
                    raise ValueError(
                        "mocap_hold_s 和 emergency_land_after_s 时间参数无效"
                    )
                if (self.payload_activation_hold_s < 0.0 or
                        self.payload_tension_ramp_s <= 0.0 or
                        self.payload_reference_lift_s <= 0.0):
                    raise ValueError("负载接管/张力/抬升时间参数无效")
                if (math.isfinite(self.payload_target_height_m)
                        and self.payload_target_height_m <= 0.0):
                    raise ValueError("target_payload_height_m 必须为正的有限数")
                if (self.payload_takeup_outward_offset_m < 0.0 or
                        self.payload_takeup_outward_offset_m >= float(np.min(load_cfg.link_lengths_m)) or
                        self.payload_takeup_pre_tension_slack_m < 0.0 or
                        self.payload_takeup_pre_tension_slack_m >= float(np.min(load_cfg.link_lengths_m)) or
                        self.payload_takeup_distance_tolerance_m <= 0.0 or
                        self.payload_takeup_confirm_s < 0.0 or
                        not math.isfinite(self.payload_takeup_diagnostic_interval_s) or
                        self.payload_takeup_diagnostic_interval_s <= 0.0 or
                        self.payload_takeup_position_tolerance_m <= 0.0 or
                        not math.isfinite(self.payload_takeup_link_angle_tolerance_rad) or
                        self.payload_takeup_link_angle_tolerance_rad <= 0.0 or
                        not math.isfinite(self.payload_prelift_clearance_m) or
                        self.payload_prelift_clearance_m < 0.0 or
                        not math.isfinite(self.payload_prelift_confirm_s) or
                        self.payload_prelift_confirm_s < 0.0 or
                        not math.isfinite(
                            self.payload_prelift_vertical_velocity_tolerance_mps
                        ) or
                        self.payload_prelift_vertical_velocity_tolerance_mps <= 0.0 or
                        not math.isfinite(self.payload_transport_link_gain_scale) or
                        not 0.0 <= self.payload_transport_link_gain_scale <= 1.0 or
                        not math.isfinite(self.payload_transport_steady_link_gain_scale) or
                        not 0.0 <= self.payload_transport_steady_link_gain_scale <= 1.0 or
                        not math.isfinite(self.payload_ramp_position_hold_gain_scale) or
                        self.payload_ramp_position_hold_gain_scale < 0.0 or
                        not math.isfinite(self.payload_transport_position_hold_gain_scale) or
                        self.payload_transport_position_hold_gain_scale < 0.0 or
                        not 0.0 < self.payload_landing_approach_fraction <= 1.0):
                    raise ValueError("负载 TAKEUP 几何参数无效")
                self.payload_takeup_target_distance_m = takeup_target_distance(
                    load_cfg.link_lengths_m, self.payload_takeup_pre_tension_slack_m
                )
                if ind["enabled"] or null_space_mode in ("potential_ch7", "potential_repulsive"):
                    equilibrium = self.slung_controller.equilibrium_link_units(np.eye(3))
                    # Check the contracted equilibrium without the extra TAKEUP
                    # outward margin, which disappears under cable tension.
                    positions = (load_cfg.attachment_points_m
                                 - self.payload_takeup_target_distance_m * equilibrium).T
                    spacing = float(min(pair_distances(positions)))
                    if ind["enabled"] and ind["r_act_m"] > spacing - .05:
                        raise ValueError("独立段 r_act_m 必须比收绳平衡最小机距 %.3f m 至少小 0.05 m"
                                         % spacing)
                    rospy.loginfo("零空间模式 %s，收绳平衡最小机距 %.3f m，独立段排斥启用=%s",
                                  null_space_mode, spacing, ind["enabled"])
                inertia_diag = load_cfg.payload_inertia_kgm2
                self.payload_attitude_gain = inertia_diag * (
                    2.0 * math.pi * attitude_bandwidth
                ) ** 2
                self.payload_rate_gain = (
                    2.0 * float(payload["attitude_damping_ratio"])
                    * 2.0 * math.pi * attitude_bandwidth * inertia_diag
                )
            except (KeyError, TypeError, ValueError) as error:
                self.logger.close()
                raise rospy.ROSInitException("slung_payload 参数无效：%s" % error)
