#!/usr/bin/env python3
"""Geometric controller for a three-Crazyflie slung load.

The implementation keeps the MATLAB controller's control stages in one place:
payload position/attitude feedback, wrench allocation, link-direction control,
and per-vehicle force construction.  Inputs and outputs use the project's
right-handed world-z-up convention.  The load rigid body itself is measured at
the top-surface origin; :func:`mocap_top_surface_to_center` converts it to the
geometric center before this controller is called. The default ``coupled``
force mode follows the MATLAB stages. ``reference_cascade`` uses desired
attachment acceleration for aircraft support and leaves cable-motion damping
to the caller's aircraft position hold.
"""

from dataclasses import dataclass
import math

import numpy as np

from slung_attitude_integral import SlungAttitudeMomentIntegral
from slung_potential_avoidance import NullSpacePotentialFilter, pair_distances


def smoothstep5_profile(elapsed, duration):
    """Return quintic blend position, velocity and acceleration coefficients."""
    duration = float(duration)
    if not math.isfinite(duration) or duration <= 0.0:
        raise ValueError("smoothstep duration must be positive")
    progress = float(np.clip(float(elapsed) / duration, 0.0, 1.0))
    p2 = progress * progress
    p3 = p2 * progress
    return np.array([
        10.0 * p3 - 15.0 * p3 * progress + 6.0 * p3 * p2,
        (30.0 * p2 - 60.0 * p3 + 30.0 * p3 * progress) / duration,
        (60.0 * progress - 180.0 * p2 + 120.0 * p3) / (duration * duration),
    ])


class SecondOrderVelocityFilter:
    """Causal second-order low-pass for a sampled three-axis velocity.

    Optional speed and sample-jump limits reject impossible mocap derivatives
    before they enter the IIR state.  A rejected sample holds the last valid
    output for one cycle and marks the derivative as not ready.
    """

    def __init__(self, cutoff_hz=5.0, max_dt=0.1,
                 max_speed_mps=None, max_jump_mps=None):
        self.cutoff_hz = float(cutoff_hz)
        self.max_dt = float(max_dt)
        if (not math.isfinite(self.cutoff_hz) or self.cutoff_hz <= 0.0 or
                not math.isfinite(self.max_dt) or self.max_dt <= 0.0 or
                2.0 * self.cutoff_hz * self.max_dt > 0.8):
            raise ValueError("invalid second-order velocity filter parameters")
        self.max_speed_mps = self._limit_vector(max_speed_mps, "max_speed_mps")
        self.max_jump_mps = self._limit_vector(max_jump_mps, "max_jump_mps")
        self.reset()

    @staticmethod
    def _limit_vector(value, name):
        if value is None:
            return None
        limits = np.asarray(value, dtype=float).reshape(-1)
        if limits.size == 1:
            limits = np.full(3, float(limits[0]))
        if (limits.size != 3 or not np.all(np.isfinite(limits)) or
                np.any(limits <= 0.0)):
            raise ValueError("%s must contain three positive finite values" % name)
        return limits

    def reset(self):
        self._previous_time = None
        self._previous_input = None
        self._previous_input_2 = None
        self._previous_output = None
        self._previous_output_2 = None
        self.ready = False

    @staticmethod
    def _coefficients(cutoff_hz, dt):
        normalized_cutoff = 2.0 * cutoff_hz * dt
        omega = math.pi * normalized_cutoff
        cosine = math.cos(omega)
        alpha = math.sin(omega) / (2.0 * math.sqrt(0.5))
        a0 = 1.0 + alpha
        return (
            (1.0 - cosine) / (2.0 * a0),
            (1.0 - cosine) / a0,
            (1.0 - cosine) / (2.0 * a0),
            -2.0 * cosine / a0,
            (1.0 - alpha) / a0,
        )

    def _reject_sample(self, timestamp):
        """Hold the last output while keeping the next sample time continuous."""
        if self._previous_output is None:
            self.reset()
            return None, None, False
        held = self._previous_output.copy()
        self._previous_time = timestamp
        self._previous_input = held.copy()
        self._previous_input_2 = held.copy()
        self._previous_output = held.copy()
        self._previous_output_2 = held.copy()
        self.ready = False
        return held, np.zeros(3), False

    def update(self, velocity, timestamp):
        value = np.asarray(velocity, dtype=float).reshape(3)
        timestamp = float(timestamp)
        if not math.isfinite(timestamp) or not np.all(np.isfinite(value)):
            self.reset()
            return None, None, False
        if (self.max_speed_mps is not None and
                np.any(np.abs(value) > self.max_speed_mps)):
            return self._reject_sample(timestamp)
        if (self.max_jump_mps is not None and self._previous_input is not None and
                np.any(np.abs(value - self._previous_input) > self.max_jump_mps)):
            return self._reject_sample(timestamp)
        if self._previous_time is None:
            self._previous_time = timestamp
            self._previous_input = value.copy()
            self._previous_input_2 = value.copy()
            self._previous_output = value.copy()
            self._previous_output_2 = value.copy()
            self.ready = False
            return value.copy(), np.zeros(3), False
        dt = timestamp - self._previous_time
        if not math.isfinite(dt) or dt <= 0.0 or dt > self.max_dt:
            self.reset()
            return self.update(value, timestamp)
        b0, b1, b2, a1, a2 = self._coefficients(self.cutoff_hz, dt)
        filtered = (
            b0 * value + b1 * self._previous_input + b2 * self._previous_input_2
            - a1 * self._previous_output - a2 * self._previous_output_2
        )
        acceleration = (filtered - self._previous_output) / dt
        self._previous_input_2 = self._previous_input
        self._previous_input = value.copy()
        self._previous_output_2 = self._previous_output
        self._previous_output = filtered.copy()
        self._previous_time = timestamp
        self.ready = True
        return filtered, acceleration, True


def _as_vector(value, name):
    vector = np.asarray(value, dtype=float).reshape(3)
    if not np.all(np.isfinite(vector)):
        raise ValueError("%s must be finite" % name)
    return vector


def _hat(vector):
    x, y, z = _as_vector(vector, "vector")
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def _vee(matrix):
    return np.array([matrix[2, 1], matrix[0, 2], matrix[1, 0]], dtype=float)


def _normalize(vector, fallback=None):
    vector = _as_vector(vector, "vector")
    norm = float(np.linalg.norm(vector))
    if norm < 1.0e-12:
        if fallback is None:
            raise ValueError("cannot normalize zero vector")
        return _as_vector(fallback, "fallback")
    return vector / norm


def _rotation_exp(vector):
    """SO(3) exponential map for a rotation vector in radians."""
    vector = _as_vector(vector, "rotation vector")
    angle = float(np.linalg.norm(vector))
    if angle < 1.0e-8:
        return np.eye(3) + _hat(vector)
    axis = vector / angle
    axis_hat = _hat(axis)
    return (
        np.eye(3)
        + math.sin(angle) * axis_hat
        + (1.0 - math.cos(angle)) * (axis_hat @ axis_hat)
    )


def _rotation_log(rotation):
    """Return the principal SO(3) rotation vector."""
    rotation = _project_so3(rotation)
    cosine = float(np.clip((np.trace(rotation) - 1.0) * 0.5, -1.0, 1.0))
    angle = math.acos(cosine)
    if angle < 1.0e-7:
        return _vee(0.5 * (rotation - rotation.T))
    sine = math.sin(angle)
    if abs(sine) < 1.0e-6:
        # The load is not expected to jump by pi between mocap samples.  This
        # fallback keeps the observer finite if a rigid-body relabeling does.
        diagonal = np.diag(rotation)
        axis = np.sqrt(np.maximum(0.0, (diagonal + 1.0) * 0.5))
        index = int(np.argmax(axis))
        if axis[index] < 1.0e-7:
            return np.zeros(3)
        if index == 0:
            axis[1] = rotation[0, 1] / max(2.0 * axis[0], 1.0e-7)
            axis[2] = rotation[0, 2] / max(2.0 * axis[0], 1.0e-7)
        elif index == 1:
            axis[0] = rotation[0, 1] / max(2.0 * axis[1], 1.0e-7)
            axis[2] = rotation[1, 2] / max(2.0 * axis[1], 1.0e-7)
        else:
            axis[0] = rotation[0, 2] / max(2.0 * axis[2], 1.0e-7)
            axis[1] = rotation[1, 2] / max(2.0 * axis[2], 1.0e-7)
        return angle * _normalize(axis, [1.0, 0.0, 0.0])
    return angle * _vee((rotation - rotation.T) / (2.0 * sine))


class PayloadStateObserver:
    """Estimate load derivatives from NOKOV pose and attitude only.

    Translation uses a causal alpha-beta-gamma observer.  Attitude uses the
    same alpha-beta idea on SO(3): propagate with the estimated body rate,
    correct the rotation with the measured rigid-body orientation, then use
    that orientation innovation to correct angular velocity.  NOKOV twist and
    acceleration fields are intentionally not consumed by this observer.

    Updates are committed only after pose innovations and all candidate
    derivatives pass their limits.  Rejected samples leave the accepted
    estimate and its timestamp intact.  Short intervals accumulate real
    elapsed time; only a gap in the source stream restarts initialization.
    """

    def __init__(
            self, position_gain=0.35, velocity_gain=0.08,
            acceleration_gain=0.02, attitude_gain=0.35,
            angular_rate_gain=0.08, max_dt=0.05,
            max_velocity_mps=None, max_acceleration_mps2=None,
            max_body_rate_rps=None, min_samples=3,
            min_dt_s=0.005, nominal_dt_s=0.01,
            position_innovation_margin_m=0.02,
            attitude_innovation_margin_rad=math.radians(5.0)):
        self.position_gain = float(position_gain)
        self.velocity_gain = float(velocity_gain)
        self.acceleration_gain = float(acceleration_gain)
        self.attitude_gain = float(attitude_gain)
        self.angular_rate_gain = float(angular_rate_gain)
        self.max_dt = float(max_dt)
        self.min_dt_s = float(min_dt_s)
        self.nominal_dt_s = float(nominal_dt_s)
        self.position_innovation_margin = self._limit_vector(
            position_innovation_margin_m, "position_innovation_margin_m",
            default=np.full(3, 0.02)
        )
        self.attitude_innovation_margin = float(attitude_innovation_margin_rad)
        self.max_velocity = self._limit_vector(
            max_velocity_mps, "max_velocity_mps", default=np.full(3, np.inf)
        )
        self.max_acceleration = self._limit_vector(
            max_acceleration_mps2, "max_acceleration_mps2", default=np.full(3, np.inf)
        )
        self.max_body_rate = self._limit_vector(
            max_body_rate_rps, "max_body_rate_rps", default=np.full(3, np.inf)
        )
        self.min_samples = int(min_samples)
        if (
                not all(math.isfinite(value) and value > 0.0 for value in (
                    self.position_gain, self.velocity_gain,
                    self.acceleration_gain, self.attitude_gain,
                    self.angular_rate_gain, self.max_dt, self.min_dt_s,
                    self.nominal_dt_s, self.attitude_innovation_margin
                )) or
                self.position_gain > 1.0 or self.velocity_gain > 1.0 or
                self.acceleration_gain > 1.0 or self.attitude_gain > 1.0 or
                self.angular_rate_gain > 1.0 or self.min_samples < 2 or
                self.min_dt_s > self.nominal_dt_s or
                self.nominal_dt_s > self.max_dt):
            raise ValueError("invalid payload pose observer parameters")
        self.reset()

    @staticmethod
    def _limit_vector(value, name, default):
        if value is None:
            return np.asarray(default, dtype=float).copy()
        vector = np.asarray(value, dtype=float).reshape(-1)
        if vector.size == 1:
            vector = np.full(3, float(vector[0]))
        if (vector.size != 3 or not np.all(np.isfinite(vector)) or
                np.any(vector <= 0.0)):
            raise ValueError("%s must contain three positive finite values" % name)
        return vector

    def reset(self):
        self.reset_count = getattr(self, "reset_count", -1) + 1
        self.rejected_count = getattr(self, "rejected_count", 0)
        self.consecutive_rejected_count = 0
        self._previous_time = None
        self._previous_source_time = None
        self.position = None
        self.velocity = np.zeros(3)
        self.acceleration = np.zeros(3)
        self.rotation = np.eye(3)
        self.body_rate = np.zeros(3)
        self.sample_count = 0
        self.derivatives_valid = False
        self.source_stamp = None
        self.input_dt_s = None
        self.update_dt_s = None
        self.observer_status = "reset"
        self.observer_updated = False
        self.position_innovation = np.zeros(3)
        self.attitude_innovation = np.zeros(3)
        self.velocity_clipped = False
        self.acceleration_clipped = False
        self.body_rate_clipped = False

    def _snapshot(self):
        return {
            "position": None if self.position is None else self.position.copy(),
            "velocity": self.velocity.copy(),
            "acceleration": self.acceleration.copy(),
            "rotation": self.rotation.copy(),
            "body_rate": self.body_rate.copy(),
            "derivatives_valid": bool(self.derivatives_valid),
            "sample_count": int(self.sample_count),
            "sample_time": self._previous_time,
            "source_stamp": self.source_stamp,
            "input_dt_s": self.input_dt_s,
            "update_dt_s": self.update_dt_s,
            "observer_status": self.observer_status,
            "observer_updated": bool(self.observer_updated),
            "observer_quality_valid": bool(
                self.observer_updated and self.derivatives_valid
            ),
            "position_innovation": self.position_innovation.copy(),
            "attitude_innovation": self.attitude_innovation.copy(),
            # These flags describe rejected candidates; no clipped derivative
            # is ever committed as a valid estimate.
            "velocity_clipped": bool(self.velocity_clipped),
            "acceleration_clipped": bool(self.acceleration_clipped),
            "body_rate_clipped": bool(self.body_rate_clipped),
            "reset_count": int(self.reset_count),
            "rejected_count": int(self.rejected_count),
            "consecutive_rejected_count": int(self.consecutive_rejected_count),
        }

    def _reject(self, status):
        self.observer_status = status
        self.derivatives_valid = False
        self.rejected_count += 1
        self.consecutive_rejected_count += 1
        return self._snapshot()

    def _initialize(self, position, rotation, timestamp, status):
        self.position = position.copy()
        self.rotation = rotation.copy()
        self._previous_time = timestamp
        self._previous_source_time = timestamp
        self.sample_count = 1
        self.derivatives_valid = False
        self.observer_updated = True
        self.observer_status = status
        return self._snapshot()

    def update(self, position, rotation, timestamp):
        timestamp = float(timestamp)
        self.source_stamp = timestamp
        self.input_dt_s = (None if self._previous_source_time is None else
                           timestamp - self._previous_source_time)
        self.update_dt_s = (None if self._previous_time is None else
                            timestamp - self._previous_time)
        self.observer_updated = False
        self.position_innovation = np.zeros(3)
        self.attitude_innovation = np.zeros(3)
        self.velocity_clipped = False
        self.acceleration_clipped = False
        self.body_rate_clipped = False
        if not math.isfinite(timestamp):
            return self._reject("invalid_input")
        if self.input_dt_s is not None and self.input_dt_s <= 0.0:
            return self._reject("nonmonotonic_time")

        # Keep a monotonic raw timestamp separately from the accepted sample.
        # Otherwise repeated bad poses eventually look like a source gap and
        # would be admitted by reset without passing an innovation check.
        self._previous_source_time = timestamp
        try:
            position = _as_vector(position, "observer position")
            raw_rotation = np.asarray(rotation, dtype=float).reshape(3, 3)
            if not np.all(np.isfinite(raw_rotation)):
                return self._reject("invalid_input")
            rotation = _project_so3(raw_rotation)
        except (ValueError, np.linalg.LinAlgError):
            return self._reject("invalid_input")
        if self._previous_time is None or self.position is None:
            return self._initialize(position, rotation, timestamp, "initializing")

        if self.input_dt_s > self.max_dt:
            input_dt_s = self.input_dt_s
            update_dt_s = self.update_dt_s
            self.reset()
            self.source_stamp = timestamp
            self.input_dt_s = input_dt_s
            self.update_dt_s = update_dt_s
            return self._initialize(position, rotation, timestamp, "gap_reset")

        dt = self.update_dt_s
        if dt < self.min_dt_s - 1.0e-12:
            self.observer_status = "pending_interval"
            self.derivatives_valid = False
            return self._snapshot()

        dt2 = dt * dt
        predicted_position = (
            self.position + dt * self.velocity + 0.5 * dt2 * self.acceleration
        )
        predicted_velocity = self.velocity + dt * self.acceleration
        residual = position - predicted_position
        predicted_rotation = self.rotation @ _rotation_exp(self.body_rate * dt)
        attitude_residual = _rotation_log(predicted_rotation.T @ rotation)
        self.position_innovation = residual.copy()
        self.attitude_innovation = attitude_residual.copy()

        # Finite fallback rates keep innovation rejection active when callers
        # deliberately leave derivative clipping unconfigured.  Configured
        # physical limits take precedence.  Use the source interval for this
        # margin, not time since acceptance: repeated rejected poses must not
        # progressively open their own innovation gate.
        gate_dt = min(self.input_dt_s, self.max_dt)
        position_rate_limit = np.where(np.isfinite(self.max_velocity), self.max_velocity, 2.0)
        acceleration_limit = np.where(np.isfinite(self.max_acceleration), self.max_acceleration, 8.0)
        angular_rate_limit = np.where(np.isfinite(self.max_body_rate), self.max_body_rate, 8.0)
        position_gate = (
            self.position_innovation_margin + position_rate_limit * gate_dt +
            0.5 * acceleration_limit * gate_dt * gate_dt
        )
        attitude_gate = (
            self.attitude_innovation_margin + float(np.max(angular_rate_limit)) * gate_dt
        )
        if np.any(np.abs(residual) > position_gate):
            return self._reject("position_innovation")
        if np.linalg.norm(attitude_residual) > attitude_gate:
            return self._reject("attitude_innovation")

        # At nominal 100 Hz these are exactly the original gains.  For shorter
        # accepted intervals, scaling by dt, dt^2 and dt^3 gives correction
        # rates proportional to elapsed time rather than amplifying pose noise
        # through beta/dt or gamma/dt^2.  This is a local noise safeguard, not a
        # stability claim for arbitrary motion or timing.
        ratio = min(1.0, dt / self.nominal_dt_s)
        candidate_position = predicted_position + self.position_gain * ratio * residual
        candidate_velocity = predicted_velocity + (
            self.velocity_gain * ratio ** 2 * residual / dt
        )
        candidate_acceleration = self.acceleration + (
            self.acceleration_gain * ratio ** 3 * residual / dt2
        )
        candidate_rotation = _project_so3(
            predicted_rotation @ _rotation_exp(self.attitude_gain * ratio * attitude_residual)
        )
        candidate_body_rate = self.body_rate + (
            self.angular_rate_gain * ratio ** 2 * attitude_residual / dt
        )
        self.velocity_clipped = bool(np.any(np.abs(candidate_velocity) >= self.max_velocity))
        self.acceleration_clipped = bool(np.any(np.abs(candidate_acceleration) >= self.max_acceleration))
        self.body_rate_clipped = bool(np.any(np.abs(candidate_body_rate) >= self.max_body_rate))
        if self.velocity_clipped or self.acceleration_clipped or self.body_rate_clipped:
            return self._reject("derivative_limit")
        if not all(np.all(np.isfinite(value)) for value in (
                candidate_position, candidate_velocity, candidate_acceleration,
                candidate_rotation, candidate_body_rate)):
            return self._reject("invalid_candidate")

        self.position = candidate_position
        self.velocity = candidate_velocity
        self.acceleration = candidate_acceleration
        self.rotation = candidate_rotation
        self.body_rate = candidate_body_rate
        self._previous_time = timestamp
        self.sample_count += 1
        self.derivatives_valid = self.sample_count >= self.min_samples
        self.consecutive_rejected_count = 0
        self.observer_updated = True
        self.observer_status = "updated" if self.derivatives_valid else "initializing"
        return self._snapshot()


def _project_so3(rotation):
    u, _, vh = np.linalg.svd(np.asarray(rotation, dtype=float).reshape(3, 3))
    result = u @ vh
    if np.linalg.det(result) < 0.0:
        u[:, -1] *= -1.0
        result = u @ vh
    return result


def mocap_top_surface_to_center(position, rotation, height_m):
    """Convert a top-surface-center rigid-body origin to box center.

    The object body z-axis is upward in the ROS/NOKOV representation, so the
    geometric center is ``height/2`` below the measured top surface.
    """
    position = _as_vector(position, "payload position")
    rotation = _project_so3(rotation)
    height_m = float(height_m)
    if not math.isfinite(height_m) or height_m <= 0.0:
        raise ValueError("payload height must be positive")
    return position + rotation @ np.array([0.0, 0.0, -0.5 * height_m])


def payload_ground_clearance(position, rotation, size, ground_z=0.0):
    """Return the oriented box's lowest vertical point above the ground plane."""
    position = _as_vector(position, "payload position")
    rotation = _project_so3(rotation)
    size = _as_vector(size, "payload size")
    if np.any(size <= 0.0):
        raise ValueError("payload size must be positive")
    ground_z = float(ground_z)
    if not math.isfinite(ground_z):
        raise ValueError("ground_z must be finite")
    projected_half_height = 0.5 * float(np.abs(rotation[2, :]) @ size)
    return float(position[2] - projected_half_height - ground_z)


def attachment_points_ros_z_up(size_m):
    """Return MATLAB's [CF3, CF4, CF5] attachment points in ROS z-up.

    The returned array is the controller's internal ``3 x 3`` layout:
    columns are vehicles and rows are ``[x, y, z]``. MATLAB uses geometric
    center coordinates with z-down positive and puts all three attachments on
    the upper face. Reflecting z gives positive ROS z coordinates.
    """
    size = _as_vector(size_m, "payload size")
    if np.any(size <= 0.0):
        raise ValueError("payload size must be positive")
    length, width, height = size
    return np.array([
        [0.5 * length, -0.5 * length, -0.5 * length],
        [0.0, 0.5 * width, -0.5 * width],
        [0.5 * height, 0.5 * height, 0.5 * height],
    ], dtype=float)


def attachment_points_from_yaml(value):
    """Convert YAML point rows ``[[x, y, z], ...]`` to controller columns."""
    points = np.asarray(value, dtype=float)
    if points.shape != (3, 3) or not np.all(np.isfinite(points)):
        raise ValueError(
            "attachment_points_m must contain three finite [x, y, z] points"
        )
    return points.T.copy()


def link_lengths_vector(value, name="link_lengths_m"):
    """Normalize a scalar or CF3/CF4/CF5 link-length list to three values."""
    values = np.asarray(value, dtype=float).reshape(-1)
    if values.size == 1:
        values = np.full(3, float(values[0]))
    elif values.size != 3:
        raise ValueError("%s must be a scalar or contain three values" % name)
    if not np.all(np.isfinite(values)) or np.any(values <= 0.0):
        raise ValueError("%s must contain positive finite values" % name)
    return values


def translate_vehicle_references(anchor_positions, payload_start_position,
                                 payload_position, payload_velocity,
                                 payload_acceleration):
    """Translate fixed TAKEUP vehicle anchors along a payload reference.

    The anchors encode the measured cable geometry at handoff.  Translating
    them by the payload's quintic reference keeps the aircraft position,
    velocity, and acceleration continuous when TAUT_RAMP ends.
    """
    anchors = np.asarray(anchor_positions, dtype=float)
    if anchors.shape != (3, 3) or not np.all(np.isfinite(anchors)):
        raise ValueError("anchor_positions must have shape (3, 3)")
    start = _as_vector(payload_start_position, "payload_start_position")
    position = _as_vector(payload_position, "payload_position")
    velocity = _as_vector(payload_velocity, "payload_velocity")
    acceleration = _as_vector(payload_acceleration, "payload_acceleration")
    return (
        anchors + (position - start),
        np.tile(velocity, (3, 1)),
        np.tile(acceleration, (3, 1)),
    )


def takeup_target_distance(link_length_m, pre_tension_slack_m):
    """Return MATLAB's TAKEUP distance ``link length - pre-tension slack``."""
    scalar_input = np.asarray(link_length_m).size == 1
    link_length = link_lengths_vector(link_length_m, "link_length_m")
    slack = np.asarray(pre_tension_slack_m, dtype=float).reshape(-1)
    if slack.size == 1:
        slack = np.full(3, float(slack[0]))
    elif slack.size != 3:
        raise ValueError("pre_tension_slack_m must be a scalar or contain three values")
    if (not np.all(np.isfinite(slack)) or np.any(slack < 0.0) or
            np.any(slack >= link_length)):
        raise ValueError("invalid TAKEUP pre-tension geometry")
    target = link_length - slack
    return float(target[0]) if scalar_input else target


def takeup_distance_ready(distances, link_length_m, target_distance_m,
                          tolerance_m):
    """Check cables are near target without rejecting small tracking overruns.

    The measured rigid-body positions and the independent vehicle controllers
    have millimetre-to-centimetre error.  A hard ``distance <= link_length``
    gate can therefore reject a physically taut cable even when it is within
    the configured TAKEUP distance tolerance.
    """
    distances = np.asarray(distances, dtype=float).reshape(-1)
    try:
        link_length = link_lengths_vector(link_length_m, "link_length_m")
        target_distance = link_lengths_vector(target_distance_m, "target_distance_m")
    except (TypeError, ValueError):
        return False
    tolerance = float(tolerance_m)
    if (distances.size != 3 or not np.all(np.isfinite(distances)) or
            not np.all(np.isfinite(target_distance)) or
            not np.all((target_distance > 0.0) & (target_distance <= link_length)) or
            not math.isfinite(tolerance) or tolerance <= 0.0):
        return False
    return bool(np.all(distances <= link_length + tolerance) and
                np.all(np.abs(distances - target_distance) <= tolerance))


def takeup_tracking_ready(observed_positions, target_positions, payload_position,
                          payload_rotation, attachment_points_m,
                          position_tolerance_m, angle_tolerance_rad):
    """Check cable direction against the TAKEUP target geometry.

    ``position_tolerance_m`` is optional.  The measured cable length and
    direction are the physical handoff conditions; a nominal aircraft target
    can retain centimetre-level error even when the cable is already taut.
    Callers may therefore pass ``None`` to keep the position mismatch as a
    diagnostic only while retaining the direction check.
    """
    observed = np.asarray(observed_positions, dtype=float)
    targets = np.asarray(target_positions, dtype=float)
    payload = _as_vector(payload_position, "payload_position")
    rotation = _project_so3(payload_rotation)
    attachments = np.asarray(attachment_points_m, dtype=float)
    position_tolerance = (
        None if position_tolerance_m is None else float(position_tolerance_m)
    )
    angle_tolerance = float(angle_tolerance_rad)
    if (observed.shape != (3, 3) or targets.shape != (3, 3) or
            attachments.shape != (3, 3) or
            not np.all(np.isfinite(observed)) or
            not np.all(np.isfinite(targets)) or
            not np.all(np.isfinite(attachments)) or
            (position_tolerance is not None and
             (not math.isfinite(position_tolerance) or position_tolerance <= 0.0)) or
            not math.isfinite(angle_tolerance) or angle_tolerance <= 0.0):
        return False
    if (position_tolerance is not None and
            np.any(np.linalg.norm(observed - targets, axis=1) > position_tolerance)):
        return False
    for index in range(3):
        attachment = payload + rotation @ attachments[:, index]
        actual_vector = attachment - observed[index]
        target_vector = attachment - targets[index]
        actual_norm = float(np.linalg.norm(actual_vector))
        target_norm = float(np.linalg.norm(target_vector))
        if actual_norm < 1.0e-9 or target_norm < 1.0e-9:
            return False
        cosine = float(np.clip(
            actual_vector @ target_vector / (actual_norm * target_norm), -1.0, 1.0
        ))
        if math.acos(cosine) > angle_tolerance:
            return False
    return True


def takeup_vehicle_targets(payload_position, payload_rotation,
                          attachment_points_m, link_length_m,
                          outward_offset_m, link_units=None):
    """Compute spaced aircraft targets at the requested cable distance."""
    position = _as_vector(payload_position, "payload_position")
    rotation = _project_so3(payload_rotation)
    attachment_points = np.asarray(attachment_points_m, dtype=float)
    if attachment_points.shape != (3, 3) or not np.all(np.isfinite(attachment_points)):
        raise ValueError("attachment_points_m must have shape (3, 3)")
    link_lengths = link_lengths_vector(link_length_m, "link_length_m")
    outward_offset = float(outward_offset_m)
    if (not math.isfinite(outward_offset) or outward_offset < 0.0 or
            outward_offset >= float(np.min(link_lengths))):
        raise ValueError("invalid TAKEUP cable geometry")
    if link_units is not None:
        link_units = np.asarray(link_units, dtype=float)
        if link_units.shape != (3, 3) or not np.all(np.isfinite(link_units)):
            raise ValueError("link_units must have shape (3, 3)")
        link_units = np.column_stack([
            _normalize(link_units[:, index], [0.0, 0.0, -1.0])
            for index in range(3)
        ])
    targets = np.zeros((3, 3), dtype=float)
    for index in range(3):
        link_length = float(link_lengths[index])
        horizontal = min(outward_offset, 0.85 * link_length)
        vertical = math.sqrt(max(link_length * link_length - horizontal * horizontal, 0.0))
        rho = attachment_points[:, index]
        attachment = position + rotation @ rho
        radial = rotation @ np.array([rho[0], rho[1], 0.0])
        radial[2] = 0.0
        radial_norm = float(np.linalg.norm(radial))
        if radial_norm < 1.0e-9:
            radial = np.array([
                math.cos(2.0 * math.pi * index / 3.0),
                math.sin(2.0 * math.pi * index / 3.0),
                0.0,
            ])
        else:
            radial /= radial_norm
        if link_units is not None:
            # MATLAB: x_i = attachment_i - d_i q_i, q_i vehicle -> load.
            target = attachment - link_length * link_units[:, index]
            # MATLAB's ideal simulation has no vehicle collision risk.  On the
            # real platform, independent position tracking can pull the rear
            # vehicles inward before TAKEUP is confirmed.  Add the configured
            # horizontal outward margin while preserving the requested cable
            # distance, so the margin changes only direction, not geometry.
            outward = target[:2] - position[:2]
            outward_norm = float(np.linalg.norm(outward))
            if outward_norm < 1.0e-9:
                outward = radial[:2]
                outward_norm = float(np.linalg.norm(outward))
            outward = outward / max(outward_norm, 1.0e-12)
            target_xy = target[:2] + outward_offset * outward
            horizontal_from_attachment = target_xy - attachment[:2]
            horizontal_norm = float(np.linalg.norm(horizontal_from_attachment))
            if horizontal_norm >= link_length:
                target_xy = attachment[:2] + (
                    horizontal_from_attachment * (0.95 * link_length / horizontal_norm)
                )
                horizontal_from_attachment = target_xy - attachment[:2]
                horizontal_norm = float(np.linalg.norm(horizontal_from_attachment))
            target[:2] = target_xy
            target[2] = attachment[2] + math.sqrt(
                max(link_length * link_length - horizontal_norm * horizontal_norm, 0.0)
            )
            targets[:, index] = target
        else:
            targets[:, index] = (
                attachment + horizontal * radial + np.array([0.0, 0.0, vertical])
            )
    return targets


def cable_distances(payload_position, payload_rotation, attachment_points_m,
                    vehicle_positions):
    """Measure all three load-anchor to aircraft-center distances."""
    position = _as_vector(payload_position, "payload_position")
    rotation = _project_so3(payload_rotation)
    attachment_points = np.asarray(attachment_points_m, dtype=float)
    vehicle_positions = np.asarray(vehicle_positions, dtype=float)
    if attachment_points.shape != (3, 3) or vehicle_positions.shape != (3, 3):
        raise ValueError("TAKEUP geometry requires three attachment and vehicle positions")
    if not np.all(np.isfinite(attachment_points)) or not np.all(np.isfinite(vehicle_positions)):
        raise ValueError("TAKEUP geometry must be finite")
    distances = np.zeros(3, dtype=float)
    for index in range(3):
        attachment = position + rotation @ attachment_points[:, index]
        distances[index] = np.linalg.norm(attachment - vehicle_positions[index])
    return distances


def ordered_vehicle_ids(entries):
    """Return the required transport order CF3, CF4, CF5."""
    ids = {int(entry["id"]) for entry in entries}
    required = [3, 4, 5]
    if ids != set(required):
        raise ValueError("slung-load transport requires exactly CF3, CF4, CF5")
    return required


@dataclass
class SlungLoadConfig:
    payload_mass_kg: float
    gravity_mps2: float
    payload_size_m: np.ndarray
    payload_inertia_kgm2: np.ndarray
    attachment_points_m: np.ndarray
    link_length_m: float
    position_gain: np.ndarray
    velocity_gain: np.ndarray
    integral_gain: np.ndarray
    integral_limit: np.ndarray
    c1: float
    force_norm_epsilon: float
    tension_pinv_tolerance: float
    link_kq: float
    link_komega: float
    link_integral_gain: float
    link_integral_limit: np.ndarray
    outward_bias_fraction: float = 0.20
    outward_bias_max_n: float = 0.12
    # Limit for the finite-difference derivative of each vehicle force.
    force_dot_limit_nps: float = 20.0
    link_force_correction_limit_n: float = 0.12
    link_force_correction_rate_limit_nps: float = 5.0
    link_lengths_m: object = None
    transport_force_mode: str = "coupled"
    se3_kx: float = 1.0
    se3_kxtilde: float = 16.0
    se3_W: object = None
    se3_d: object = None
    se3_force_limit_n: float = 7.060788
    se3_moment_limit_nm: object = None
    transport_yaw_integral_enabled: bool = False
    transport_yaw_integral_gain_nm_per_rad_s: float = 1.e-3
    transport_yaw_integral_limit_nm: float = 1.2e-3
    transport_yaw_integral_rate_limit_nmps: float = 1.5e-4
    # ``pos_fast`` uses the same SE(3) cable acceleration as ``coupled`` (with
    # optional reference angular acceleration in ``a_i``) and closes the
    # aircraft loop on the dynamically desired cable anchor.
    pos_fast_kp: object = None
    pos_fast_kv: object = None
    pos_fast_perp_only: bool = True
    pos_fast_use_se3_ai: bool = True
    pos_fast_use_beta_vel: bool = True
    pos_fast_use_formation_ff: bool = True
    pos_fast_max_perp_force_n: float = 0.40
    pos_fast_max_perp_force_rate_nps: float = 20.0
    use_closed_loop_angular_accel_in_ai: bool = True
    nominal_link_feedforward_enabled: bool = False
    nominal_link_feedforward_method: str = "analytic_or_central_diff"
    nominal_link_central_diff_dt_s: float = 0.001
    null_space_mode: str = "static_radial"
    potential_avoidance: object = None
    # Optional conditioning on closed-loop desired cable direction q_id:
    # - qid_max_deviation_deg > 0 smoothly bounds geodesic deviation from q_nom
    # - qid_tension_blend_n > 0 replaces the hard signed_tension<=0 jump with a
    #   C^1 smoothstep blend toward measured q to prevent 35 Hz chattering
    # - qid_filter_tau_s > 0 low-pass filters only the closed-loop excursion
    #   (q_id - q_nom), keeping open-loop trajectory tracking lag-free.
    qid_max_deviation_deg: float = 0.0
    qid_tension_blend_n: float = 0.0
    qid_filter_tau_s: float = 0.0

    def __post_init__(self):
        raw_inertia = np.asarray(self.payload_inertia_kgm2, dtype=object)
        if raw_inertia.shape != (3,) or any(isinstance(v, (bool, np.bool_)) for v in raw_inertia.flat):
            raise ValueError("payload inertia_diag_kgm2 must be three positive finite moments")
        inertia = np.asarray(raw_inertia, dtype=float)
        if not np.all(np.isfinite(inertia)) or np.any(inertia <= 0.):
            raise ValueError("payload inertia_diag_kgm2 must be three positive finite moments")
        if np.max(inertia) > np.sum(inertia) - np.max(inertia) + 1.e-12 * np.max(inertia):
            raise ValueError("payload inertia_diag_kgm2 violates the principal-moment triangle inequality")
        self.payload_inertia_kgm2 = inertia.copy()
        if (not isinstance(self.transport_force_mode, str) or
                self.transport_force_mode not in ("coupled", "reference_cascade", "pos_fast")):
            raise ValueError(
                "transport_force_mode must be coupled, reference_cascade, or pos_fast")
        if not isinstance(self.null_space_mode, str) or self.null_space_mode not in (
                "static_radial", "potential_ch7", "potential_repulsive", "none"):
            raise ValueError(
                "null_space_mode must be static_radial, potential_ch7, potential_repulsive, or none")
        if self.potential_avoidance is None:
            self.potential_avoidance = {}
        if not isinstance(self.potential_avoidance, dict):
            raise ValueError("potential_avoidance must be a mapping")
        for name in ("pos_fast_kp", "pos_fast_kv"):
            value = getattr(self, name)
            if value is None:
                value = np.ones(3)
            raw = np.asarray(value, dtype=object).reshape(-1)
            if any(isinstance(v, (bool, np.bool_)) for v in raw):
                raise ValueError("%s must contain three nonnegative finite values" % name)
            value = np.asarray(raw, dtype=float)
            if value.size == 1:
                value = np.full(3, float(value[0]))
            if value.size != 3 or not np.all(np.isfinite(value)) or np.any(value < 0.0):
                raise ValueError("%s must contain three nonnegative finite values" % name)
            setattr(self, name, value.copy())
        for name in (
                "pos_fast_perp_only", "pos_fast_use_se3_ai",
                "pos_fast_use_beta_vel", "pos_fast_use_formation_ff",
                "use_closed_loop_angular_accel_in_ai",
                "nominal_link_feedforward_enabled"):
            flag = getattr(self, name)
            if not isinstance(flag, (bool, np.bool_)):
                raise ValueError("%s must be boolean" % name)
            setattr(self, name, bool(flag))
        if (not isinstance(self.nominal_link_feedforward_method, str) or
                self.nominal_link_feedforward_method not in (
                    "analytic_or_central_diff", "analytic", "central_diff")):
            raise ValueError(
                "nominal_link_feedforward_method must be analytic_or_central_diff, analytic, or central_diff")
        for name in (
                "pos_fast_max_perp_force_n", "pos_fast_max_perp_force_rate_nps",
                "nominal_link_central_diff_dt_s"):
            raw_limit = getattr(self, name)
            if isinstance(raw_limit, (bool, np.bool_)):
                raise ValueError("pos_fast and nominal link limits must be positive and finite")
            limit_val = float(raw_limit)
            if not math.isfinite(limit_val) or limit_val <= 0.0:
                raise ValueError("pos_fast and nominal link limits must be positive and finite")
            setattr(self, name, limit_val)
        for name in (
                "qid_max_deviation_deg", "qid_tension_blend_n", "qid_filter_tau_s"):
            raw_opt = getattr(self, name)
            if isinstance(raw_opt, (bool, np.bool_)):
                raise ValueError("%s must be finite and nonnegative" % name)
            opt_val = float(raw_opt)
            if not math.isfinite(opt_val) or opt_val < 0.0:
                raise ValueError("%s must be finite and nonnegative" % name)
            if name == "qid_max_deviation_deg" and opt_val >= 180.0:
                raise ValueError("qid_max_deviation_deg must be less than 180")
            setattr(self, name, opt_val)
        self.se3_kx = float(self.se3_kx)
        self.se3_kxtilde = float(self.se3_kxtilde)
        if (not math.isfinite(self.se3_kx) or self.se3_kx <= 0. or
                not math.isfinite(self.se3_kxtilde) or self.se3_kxtilde < 0.):
            raise ValueError("SE(3) feedback gains must be finite and nonnegative")
        if self.se3_W is None:
            self.se3_W = np.diag([1.0, 1.1, 1.2])
        else:
            self.se3_W = np.asarray(self.se3_W, dtype=float).reshape(3, 3)
        if (not np.all(np.isfinite(self.se3_W)) or
                not np.allclose(self.se3_W, self.se3_W.T, atol=1.e-12) or
                np.min(np.linalg.eigvalsh(self.se3_W)) <= 0.):
            raise ValueError("SE(3) attitude weight W must be symmetric positive definite")
        if self.se3_d is None:
            position_stiffness_scale = max(float(np.mean(np.abs(self.position_gain))), 1.0)
            self.se3_d = (2. * self.payload_mass_kg *
                          position_stiffness_scale / self.se3_kx)
        self.se3_d = float(self.se3_d)
        self.se3_force_limit_n = float(self.se3_force_limit_n)
        if (not math.isfinite(self.se3_d) or self.se3_d <= 0. or
                not math.isfinite(self.se3_force_limit_n) or self.se3_force_limit_n <= 0.):
            raise ValueError("SE(3) translation weight and wrench limits must be positive and finite")
        if self.se3_moment_limit_nm is None:
            rho_typical = float(np.max(np.linalg.norm(self.attachment_points_m, axis=0)))
            self.se3_moment_limit_nm = self.se3_force_limit_n * rho_typical
        self.se3_moment_limit_nm = float(self.se3_moment_limit_nm)
        if not math.isfinite(self.se3_moment_limit_nm) or self.se3_moment_limit_nm <= 0.:
            raise ValueError("SE(3) moment limit must be positive and finite")
        for name in ("transport_yaw_integral_gain_nm_per_rad_s",
                     "transport_yaw_integral_limit_nm",
                     "transport_yaw_integral_rate_limit_nmps"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0. or (
                    name != "transport_yaw_integral_gain_nm_per_rad_s" and value <= 0.):
                raise ValueError("%s must be positive and finite" % name)
            setattr(self, name, value)
        if not isinstance(self.transport_yaw_integral_enabled, (bool, np.bool_)):
            raise ValueError("transport_yaw_integral_enabled must be boolean")
        source = self.link_length_m if self.link_lengths_m is None else self.link_lengths_m
        self.link_lengths_m = link_lengths_vector(source)
        self.link_length_m = float(np.mean(self.link_lengths_m))


class SlungLoadController:
    """Stateful slung-load controller in ROS world-z-up coordinates."""

    def __init__(self, config):
        self.config = config
        cfg = config
        self.attitude_integral = SlungAttitudeMomentIntegral()
        self.position_integral = np.zeros(3)
        self.link_integrals = np.zeros((3, 3))
        self.previous_link_units = None
        self.previous_payload_rotation = None
        self.previous_vehicle_forces = None
        self.previous_perpendicular_forces = None
        self.previous_pos_fast_forces = None
        self.previous_nominal_link_units = None
        self.previous_nominal_link_rates = None
        self.filtered_qid_deltas = None
        self._transport_yaw_integral_moment_nm = 0.0
        self._transport_yaw_integral_tick = None
        self._validate()
        self._allocation_matrix_cache = self._allocation_matrix()
        self._allocation_gram = self._allocation_matrix_cache @ self._allocation_matrix_cache.T
        self._allocation_singular = (np.linalg.cond(self._allocation_gram)
                                     > 1.0 / self.config.tension_pinv_tolerance)
        self.sync_potential_to_hold_reference = bool(
            self.config.potential_avoidance.get("sync_potential_to_hold_reference", True))
        potential_filter_options = dict(self.config.potential_avoidance)
        potential_filter_options.pop("sync_potential_to_hold_reference", None)
        self.null_space_potential = NullSpacePotentialFilter(
            self._allocation_matrix_cache,
            mode=self.config.null_space_mode, tolerance=self.config.tension_pinv_tolerance,
            **potential_filter_options)
        self._potential_equilibrium_cache_rotation = None
        self._potential_equilibrium_cache_lengths = None
        self._potential_equilibrium_cache_units = None
        self._potential_equilibrium_cache_force = None
        self._potential_equilibrium_residual = math.nan

    def _validate(self):
        cfg = self.config
        if cfg.payload_mass_kg <= 0.0 or cfg.gravity_mps2 <= 0.0:
            raise ValueError("payload mass and gravity must be positive")
        if np.asarray(cfg.attachment_points_m).shape != (3, 3):
            raise ValueError("attachment_points_m must have shape (3, 3)")
        if (cfg.link_length_m <= 0.0 or
                not np.all(np.isfinite(cfg.link_lengths_m)) or
                np.any(cfg.link_lengths_m <= 0.0) or
                cfg.force_norm_epsilon <= 0.0):
            raise ValueError("link length and force epsilon must be positive")
        if cfg.tension_pinv_tolerance <= 0.0:
            raise ValueError("tension pseudoinverse tolerance must be positive")
        if (not np.isfinite(cfg.link_force_correction_limit_n)
                or cfg.link_force_correction_limit_n <= 0.0
                or not np.isfinite(cfg.link_force_correction_rate_limit_nps)
                or cfg.link_force_correction_rate_limit_nps <= 0.0):
            raise ValueError("link force correction limits must be positive and finite")

    def reset(self):
        self.position_integral[:] = 0.0
        self.link_integrals[:] = 0.0
        self.previous_link_units = None
        self.previous_payload_rotation = None
        self.previous_vehicle_forces = None
        self.previous_perpendicular_forces = None
        self.previous_pos_fast_forces = None
        self.previous_nominal_link_units = None
        self.previous_nominal_link_rates = None
        self.filtered_qid_deltas = None
        self._transport_yaw_integral_moment_nm = 0.0
        self._transport_yaw_integral_tick = None
        self.null_space_potential.reset()
        self._potential_equilibrium_cache_rotation = None
        self._potential_equilibrium_cache_lengths = None
        self._potential_equilibrium_cache_units = None
        self._potential_equilibrium_cache_force = None
        self._potential_equilibrium_residual = math.nan
        self.reset_attitude_integral()

    def reset_attitude_integral(self):
        """Clear the optional payload moment bias at lifecycle boundaries."""
        self.attitude_integral.reset()

    @staticmethod
    def _state_vector(state, name, fallback=None):
        if name in state:
            return _as_vector(state[name], name)
        if fallback is not None:
            return _as_vector(fallback, name)
        raise KeyError(name)

    def _limit_link_force(self, force, previous, dt):
        """Limit cable-direction lateral force magnitude and per-tick change."""
        force = _as_vector(force, "link correction force")
        limit = float(self.config.link_force_correction_limit_n)
        magnitude = float(np.linalg.norm(force))
        if magnitude > limit:
            force = force * (limit / max(magnitude, 1.0e-12))
        if previous is None:
            return force.copy(), force.copy()
        previous = _as_vector(previous, "previous link correction force")
        maximum_step = float(self.config.link_force_correction_rate_limit_nps) * float(dt)
        delta = force - previous
        delta_norm = float(np.linalg.norm(delta))
        if delta_norm > maximum_step:
            force = previous + delta * (maximum_step / max(delta_norm, 1.0e-12))
        return force.copy(), force.copy()

    def _condition_desired_link_direction(
            self, allocated_qid, q_measured, q_nom, signed_tension, dt, index):
        """Smoothly bound and blend ``q_id`` without discontinuous jumps."""
        q_bounded = allocated_qid.copy()
        max_dev_deg = float(self.config.qid_max_deviation_deg)
        if max_dev_deg > 0.0:
            theta_max = math.radians(max_dev_deg)
            cos_a = float(np.clip(q_nom @ q_bounded, -1.0, 1.0))
            angle = math.acos(cos_a)
            if angle > 1.0e-9:
                tangent = q_bounded - cos_a * q_nom
                t_norm = float(np.linalg.norm(tangent))
                if t_norm < 1.0e-9:
                    tangent = q_measured - float(q_nom @ q_measured) * q_nom
                    t_norm = float(np.linalg.norm(tangent))
                if t_norm >= 1.0e-9:
                    tangent /= t_norm
                    bounded_angle = theta_max * math.tanh(angle / theta_max)
                    q_bounded = _normalize(
                        math.cos(bounded_angle) * q_nom
                        + math.sin(bounded_angle) * tangent,
                        q_nom,
                    )
                else:
                    q_bounded = q_nom.copy()

        blend_n = float(self.config.qid_tension_blend_n)
        if blend_n <= 0.0:
            # Legacy hard switch: hold measured direction when allocation asks
            # for compression.
            q_target = q_measured.copy() if signed_tension <= 0.0 else q_bounded
        else:
            s = float(np.clip(signed_tension / blend_n, 0.0, 1.0))
            alpha = s * s * (3.0 - 2.0 * s)
            if alpha <= 0.0:
                q_target = q_measured.copy()
            elif alpha >= 1.0:
                q_target = q_bounded
            else:
                # Geodesic SLERP on S^2 keeps constant-speed smooth transitions
                # even when q_measured and q_bounded are far apart.
                cos_ab = float(np.clip(q_measured @ q_bounded, -1.0, 1.0))
                phi = math.acos(cos_ab)
                if phi < 1.0e-7 or math.pi - phi < 1.0e-5:
                    q_target = _normalize(
                        (1.0 - alpha) * q_measured + alpha * q_bounded,
                        q_measured,
                    )
                else:
                    sin_phi = math.sin(phi)
                    q_target = _normalize(
                        (math.sin((1.0 - alpha) * phi) / sin_phi) * q_measured
                        + (math.sin(alpha * phi) / sin_phi) * q_bounded,
                        q_measured,
                    )

        tau = float(self.config.qid_filter_tau_s)
        if tau <= 0.0:
            return q_target

        delta_target = q_target - q_nom
        if self.filtered_qid_deltas is None:
            self.filtered_qid_deltas = [None, None, None]
        if self.filtered_qid_deltas[index] is None:
            self.filtered_qid_deltas[index] = delta_target.copy()
            return _normalize(q_nom + delta_target, q_nom)

        gain = float(dt) / (tau + float(dt))
        delta_prev = self.filtered_qid_deltas[index]
        delta_filt = delta_prev + gain * (delta_target - delta_prev)
        self.filtered_qid_deltas[index] = delta_filt
        return _normalize(q_nom + delta_filt, q_nom)

    def _limit_pos_fast_force(self, force, previous, dt):
        """Apply the independent ``pos_fast`` lateral-force and slew limits."""
        force = _as_vector(force, "pos_fast perpendicular force")
        limit = float(self.config.pos_fast_max_perp_force_n)
        magnitude = float(np.linalg.norm(force))
        magnitude_limited = magnitude > limit
        if magnitude_limited:
            force = force * (limit / max(magnitude, 1.0e-12))
        if previous is None:
            return force.copy(), magnitude_limited, False
        previous = _as_vector(previous, "previous pos_fast perpendicular force")
        maximum_step = float(self.config.pos_fast_max_perp_force_rate_nps) * float(dt)
        delta = force - previous
        delta_norm = float(np.linalg.norm(delta))
        rate_limited = delta_norm > maximum_step
        if rate_limited:
            force = previous + delta * (maximum_step / max(delta_norm, 1.0e-12))
        return force.copy(), magnitude_limited, rate_limited

    def _nominal_link_units_at(self, rotation, acceleration, body_rate,
                               body_rate_dot, yaw_enabled, matrix, gram,
                               internal_bias, yaw_moment_bias=None):
        """Allocate open-loop nominal cable forces and unit directions in ENU."""
        reference_rotation = _project_so3(rotation)
        gravity = np.array([0.0, 0.0, self.config.gravity_mps2])
        force = self.config.payload_mass_kg * (
            _as_vector(acceleration, "nominal acceleration") + gravity)
        omega = _as_vector(body_rate, "nominal body rate")
        alpha = _as_vector(body_rate_dot, "nominal body rate dot")
        inertia = np.diag(self.config.payload_inertia_kgm2)
        moment = inertia @ alpha + np.cross(omega, inertia @ omega)
        if yaw_moment_bias is not None:
            moment[2] += float(yaw_moment_bias)
        if not yaw_enabled:
            moment[2] = 0.0
        rhs = np.concatenate((reference_rotation.T @ force, moment))
        body_forces = matrix.T @ np.linalg.solve(gram, rhs) + internal_bias
        body_forces_3x3 = body_forces.reshape(3, 3).T
        world_forces = reference_rotation @ body_forces_3x3
        nominal = np.zeros((3, 3))
        for index in range(3):
            nominal[:, index] = _normalize(
                -world_forces[:, index], [0.0, 0.0, -1.0])
        return nominal, body_forces_3x3, world_forces, reference_rotation, force

    def _nominal_link_kinematics(self, target, rotation, acceleration,
                                 body_rate, body_rate_dot, dt,
                                 matrix=None, gram=None, internal_bias=None,
                                 bias_rate=None, bias_acceleration=None,
                                 yaw_moment_bias=0.0, yaw_moment_rate=0.0):
        """Return smooth open-loop cable directions and tangent derivatives.

        The wrench is built strictly from the open-loop reference trajectory,
        never from measured payload twist or closed-loop feedback ``q_id``.
        Prefers exact analytic derivatives when ``jerk`` and ``snap`` are
        provided, then symmetric open-loop central differences at
        ``central_diff_dt_s`` when ``nominal_reference_samples`` are provided,
        and falls back to step-to-step tangent differencing otherwise.
        """
        if matrix is None:
            matrix = self._allocation_matrix_cache
        if gram is None:
            gram = matrix @ matrix.T
        if internal_bias is None:
            internal_bias = self.equilibrium_bias(rotation)
        yaw_enabled = bool(target.get("payload_yaw_enabled", True))
        nominal, body_forces_3x3, world_forces, reference_rotation, force = (
            self._nominal_link_units_at(
                target.get("rotation", rotation), acceleration,
                body_rate, body_rate_dot, yaw_enabled,
                matrix, gram, internal_bias, yaw_moment_bias))
        if not self.config.nominal_link_feedforward_enabled:
            zero = np.zeros_like(nominal)
            self.previous_nominal_link_units = nominal.copy()
            self.previous_nominal_link_rates = zero.copy()
            return nominal, zero, zero, zero, zero

        method = self.config.nominal_link_feedforward_method
        has_analytic = (
            method in ("analytic_or_central_diff", "analytic")
            and target.get("jerk") is not None
            and target.get("snap") is not None
        )
        samples = target.get("nominal_reference_samples")
        has_central_samples = (
            method in ("analytic_or_central_diff", "central_diff")
            and isinstance(samples, dict)
            and "minus" in samples
            and "plus" in samples
            and float(samples.get("dt_s", 0.0)) > 0.0
        )

        rates = np.zeros_like(nominal)
        accelerations = np.zeros_like(nominal)
        if has_analytic:
            omega = _as_vector(body_rate, "nominal body rate")
            alpha = _as_vector(body_rate_dot, "nominal body rate dot")
            jerk = _as_vector(target["jerk"], "nominal jerk")
            snap = _as_vector(target["snap"], "nominal snap")
            alpha_dot = _as_vector(
                target.get("body_rate_ddot", np.zeros(3)), "nominal body rate ddot")
            alpha_ddot = _as_vector(
                target.get("body_rate_dddot", np.zeros(3)), "nominal body rate dddot")
            inertia = np.diag(self.config.payload_inertia_kgm2)
            force_dot = self.config.payload_mass_kg * jerk
            force_ddot = self.config.payload_mass_kg * snap
            f_body = reference_rotation.T @ force
            omega_hat = _hat(omega)
            alpha_hat = _hat(alpha)
            rt_fdot = reference_rotation.T @ force_dot
            f_body_dot = rt_fdot - omega_hat @ f_body
            f_body_ddot = (
                reference_rotation.T @ force_ddot
                - 2.0 * omega_hat @ rt_fdot
                + (omega_hat @ omega_hat - alpha_hat) @ f_body
            )
            j_omega = inertia @ omega
            j_alpha = inertia @ alpha
            j_alpha_dot = inertia @ alpha_dot
            moment_dot = (
                j_alpha_dot + np.cross(alpha, j_omega) + np.cross(omega, j_alpha))
            moment_ddot = (
                inertia @ alpha_ddot + np.cross(alpha_dot, j_omega)
                + 2.0 * np.cross(alpha, j_alpha) + np.cross(omega, j_alpha_dot))
            moment_dot[2] += float(yaw_moment_rate)
            if not yaw_enabled:
                moment_dot[2] = 0.0
                moment_ddot[2] = 0.0
            b_dot_all = (
                matrix.T @ np.linalg.solve(gram, np.concatenate((f_body_dot, moment_dot)))
            ).reshape(3, 3).T
            b_ddot_all = (
                matrix.T @ np.linalg.solve(gram, np.concatenate((f_body_ddot, moment_ddot)))
            ).reshape(3, 3).T
            if bias_rate is not None:
                b_dot_all += bias_rate.reshape(3, 3).T
                b_ddot_all += bias_acceleration.reshape(3, 3).T
            for index in range(3):
                b_i = body_forces_3x3[:, index]
                b_dot_i = b_dot_all[:, index]
                b_ddot_i = b_ddot_all[:, index]
                u_i = -world_forces[:, index]
                radius = float(np.linalg.norm(u_i))
                if radius < self.config.force_norm_epsilon:
                    continue
                q_i = u_i / radius
                nominal[:, index] = q_i
                mu_dot_i = reference_rotation @ (b_dot_i + np.cross(omega, b_i))
                mu_ddot_i = reference_rotation @ (
                    b_ddot_i + 2.0 * np.cross(omega, b_dot_i)
                    + np.cross(alpha, b_i) + np.cross(omega, np.cross(omega, b_i)))
                u_dot_i = -mu_dot_i
                u_ddot_i = -mu_ddot_i
                r_dot = float(q_i @ u_dot_i)
                q_dot_i = (u_dot_i - r_dot * q_i) / radius
                proj_i = np.eye(3) - np.outer(q_i, q_i)
                q_ddot_perp_i = proj_i @ (u_ddot_i - 2.0 * r_dot * q_dot_i) / radius
                rates[:, index] = np.clip(q_dot_i, -5.0, 5.0)
                accelerations[:, index] = np.clip(q_ddot_perp_i, -30.0, 30.0)
        elif has_central_samples:
            h = float(samples["dt_s"])
            minus = samples["minus"]
            plus = samples["plus"]
            def sampled_units(sample, offset):
                if sample is None:
                    return None
                bias = internal_bias
                if bias_rate is not None:
                    bias = bias + offset*bias_rate + .5*offset**2*bias_acceleration
                return self._nominal_link_units_at(
                    sample["rotation"], sample["acceleration"], sample["body_rate"],
                    sample["body_rate_dot"], yaw_enabled, matrix, gram, bias,
                    yaw_moment_bias + offset*yaw_moment_rate)[0]

            q_minus = sampled_units(minus, -h)
            q_plus = sampled_units(plus, h)
            q_minus2 = sampled_units(samples.get("minus2"), -2*h)
            q_plus2 = sampled_units(samples.get("plus2"), 2*h)
            for index in range(3):
                q_i = nominal[:, index]
                proj_i = np.eye(3) - np.outer(q_i, q_i)
                q_dot_i = proj_i @ ((q_plus[:, index] - q_minus[:, index]) / (2.0 * h))
                acc_center = proj_i @ (
                    (q_plus[:, index] - 2.0 * q_i + q_minus[:, index]) / (h * h))
                q_ddot_perp_i = acc_center
                if q_minus2 is not None and q_plus2 is not None:
                    # ENO stencil selection: preserve O(h^2) central difference
                    # inside smooth segments, while avoiding artificial 1/h
                    # impulses when straddling a C^2 piecewise-polynomial seam.
                    acc_bwd = proj_i @ (
                        (q_i - 2.0 * q_minus[:, index] + q_minus2[:, index]) / (h * h))
                    acc_fwd = proj_i @ (
                        (q_plus2[:, index] - 2.0 * q_plus[:, index] + q_i) / (h * h))
                    n_center = float(np.linalg.norm(acc_center))
                    n_bwd = float(np.linalg.norm(acc_bwd))
                    n_fwd = float(np.linalg.norm(acc_fwd))
                    if n_center > 2.0 * max(n_bwd, n_fwd) + 1.0e-4:
                        q_ddot_perp_i = acc_fwd if n_fwd <= n_bwd else acc_bwd
                rates[:, index] = np.clip(q_dot_i, -5.0, 5.0)
                accelerations[:, index] = np.clip(q_ddot_perp_i, -30.0, 30.0)
        else:
            previous = self.previous_nominal_link_units
            previous_rate = self.previous_nominal_link_rates
            if previous is not None:
                step = max(float(dt), self.config.nominal_link_central_diff_dt_s)
                for index in range(3):
                    q_i = nominal[:, index]
                    proj_i = np.eye(3) - np.outer(q_i, q_i)
                    delta = (q_i - previous[:, index]) / step
                    rates[:, index] = np.clip(proj_i @ delta, -5.0, 5.0)
                if previous_rate is not None:
                    for index in range(3):
                        q_i = nominal[:, index]
                        proj_i = np.eye(3) - np.outer(q_i, q_i)
                        delta = (rates[:, index] - previous_rate[:, index]) / step
                        accelerations[:, index] = np.clip(proj_i @ delta, -30.0, 30.0)

        omegas = np.column_stack([
            np.cross(nominal[:, index], rates[:, index]) for index in range(3)])
        omega_dots = np.column_stack([
            np.clip(np.cross(nominal[:, index], accelerations[:, index]), -20.0, 20.0)
            for index in range(3)])
        self.previous_nominal_link_units = nominal.copy()
        self.previous_nominal_link_rates = rates.copy()
        return nominal, rates, omegas, accelerations, omega_dots

    def _allocation_matrix(self):
        rho = np.asarray(self.config.attachment_points_m, dtype=float)
        matrix = np.zeros((6, 9), dtype=float)
        for index in range(3):
            matrix[:3, 3 * index:3 * index + 3] = np.eye(3)
            matrix[3:, 3 * index:3 * index + 3] = _hat(rho[:, index])
        return matrix

    def _velocity_free_wrench(self, payload_state, target, rotation, position,
                              desired_rotation, desired_position,
                              desired_velocity, desired_acceleration,
                              desired_body_rate, desired_body_rate_dot):
        """MATLAB SE(3) full-load wrench law, expressed in ROS z-up axes."""
        try:
            auxiliary_rotation = _project_so3(payload_state["auxiliary_rotation"])
            auxiliary_position = _as_vector(
                payload_state["auxiliary_position"], "auxiliary_position")
        except (KeyError, TypeError, ValueError, np.linalg.LinAlgError):
            return None

        error_rotation = desired_rotation.T @ rotation
        error_position = desired_rotation.T @ (position - desired_position)
        inverse_error_rotation = error_rotation.T
        inverse_error_position = -inverse_error_rotation @ error_position
        adjoint_inverse_error = np.zeros((6, 6))
        adjoint_inverse_error[:3, :3] = inverse_error_rotation
        adjoint_inverse_error[3:, :3] = _hat(inverse_error_position) @ inverse_error_rotation
        adjoint_inverse_error[3:, 3:] = inverse_error_rotation

        reference_twist = np.concatenate((
            desired_body_rate, desired_rotation.T @ desired_velocity))
        reference_twist_derivative = np.concatenate((
            desired_body_rate_dot,
            -_hat(desired_body_rate) @ (desired_rotation.T @ desired_velocity)
            + desired_rotation.T @ desired_acceleration))
        error_reference_twist = adjoint_inverse_error @ reference_twist

        adjoint_bracket = np.zeros((6, 6))
        adjoint_bracket[:3, :3] = _hat(error_reference_twist[:3])
        adjoint_bracket[3:, :3] = _hat(error_reference_twist[3:])
        adjoint_bracket[3:, 3:] = _hat(error_reference_twist[:3])
        spatial_inertia = np.zeros((6, 6))
        inertia = np.diag(self.config.payload_inertia_kgm2)
        spatial_inertia[:3, :3] = inertia
        spatial_inertia[3:, 3:] = self.config.payload_mass_kg * np.eye(3)
        upsilon = (
            -adjoint_bracket.T @ spatial_inertia @ error_reference_twist
            + spatial_inertia @ adjoint_inverse_error @ reference_twist_derivative)

        psi_error = np.concatenate((
            0.5 * _vee(self.config.se3_W @ error_rotation
                       - error_rotation.T @ self.config.se3_W),
            0.5 * self.config.se3_d * error_rotation.T @ error_position))
        tilde_rotation = auxiliary_rotation.T @ rotation
        tilde_position = auxiliary_rotation.T @ (position - auxiliary_position)
        psi_tilde = np.concatenate((
            0.5 * _vee(self.config.se3_W @ tilde_rotation
                       - tilde_rotation.T @ self.config.se3_W),
            0.5 * self.config.se3_d * tilde_rotation.T @ tilde_position))

        gravity = np.array([0., 0., self.config.gravity_mps2])
        gravity_wrench = np.concatenate((np.zeros(3),
            self.config.payload_mass_kg * rotation.T @ gravity))
        attitude_scale = float(target.get("payload_attitude_feedback_scale", 1.))
        if not math.isfinite(attitude_scale) or not 0. <= attitude_scale <= 1.:
            return None
        feedback_wrench = -self.config.se3_kx * psi_error - self.config.se3_kxtilde * psi_tilde
        # Lowering changes only rotational feedback authority. Preserve the
        # reference inertial feedforward, translational feedback and support.
        feedback_wrench[:3] *= attitude_scale
        control_wrench = upsilon + feedback_wrench + gravity_wrench
        desired_moment = self.config.se3_moment_limit_nm * np.tanh(
            control_wrench[:3] / self.config.se3_moment_limit_nm)
        desired_force = rotation @ (
            self.config.se3_force_limit_n * np.tanh(
                control_wrench[3:] / self.config.se3_force_limit_n))
        if not bool(target.get("payload_yaw_enabled", True)):
            desired_moment[2] = 0.
        if not (np.all(np.isfinite(desired_force)) and
                np.all(np.isfinite(desired_moment))):
            return None
        return desired_force, desired_moment, {
            "payload_se3_upsilon": upsilon,
            "payload_se3_psi_error": psi_error,
            "payload_se3_psi_tilde": psi_tilde,
            "payload_se3_control_wrench": control_wrench,
            "payload_attitude_feedback_scale": attitude_scale,
        }

    def _internal_bias(self, matrix, payload_mass, gravity):
        desired = np.zeros((3, 3), dtype=float)
        rho = self.config.attachment_points_m
        for index in range(3):
            radial = np.array([rho[0, index], rho[1, index], 0.0])
            if np.linalg.norm(radial) < 1.0e-12:
                angle = 2.0 * math.pi * index / 3.0
                radial = np.array([math.cos(angle), math.sin(angle), 0.0])
            else:
                radial /= np.linalg.norm(radial)
            desired[:, index] = (
                self.config.outward_bias_fraction * payload_mass * gravity /
                math.sqrt(3.0) * radial
            )
        null_basis = self.null_space_potential.N
        # P uses a stacked [mu_1; mu_2; mu_3] vector.  ``desired`` is stored
        # as 3-by-3 columns, so flatten in Fortran order to preserve MATLAB's
        # column-major block layout.
        desired_stacked = desired.reshape(-1, order="F")
        bias = null_basis @ (null_basis.T @ desired_stacked)
        blocks = bias.reshape(3, 3)
        rms = math.sqrt(float(np.mean(np.sum(blocks * blocks, axis=0))))
        target_rms = min(
            self.config.outward_bias_fraction * payload_mass * gravity / math.sqrt(3.0),
            self.config.outward_bias_max_n,
        )
        if rms > 1.0e-12 and target_rms > 0.0:
            bias *= target_rms / rms
        return bias

    def equilibrium_link_units(self, payload_rotation, link_lengths=None):
        """Return MATLAB's static-hover desired link directions in world axes."""
        rotation = _project_so3(payload_rotation)
        matrix = self._allocation_matrix_cache
        desired_force = np.array([
            0.0, 0.0,
            self.config.payload_mass_kg * self.config.gravity_mps2,
        ])
        rhs = np.concatenate([rotation.T @ desired_force, np.zeros(3)])
        gram = self._allocation_gram
        if self._allocation_singular:
            raise ValueError("slung-load tension allocation matrix is singular")
        allocated_body = matrix.T @ np.linalg.solve(gram, rhs)
        if self.config.null_space_mode in ("potential_ch7", "potential_repulsive"):
            lengths = np.asarray(self.config.link_lengths_m if link_lengths is None
                                 else link_lengths, dtype=float).reshape(3)
            if (np.array_equal(lengths, self._potential_equilibrium_cache_lengths)
                    and np.array_equal(rotation, self._potential_equilibrium_cache_rotation)):
                return self._potential_equilibrium_cache_units.copy()
            initial = self._internal_bias(
                matrix, self.config.payload_mass_kg, self.config.gravity_mps2)
            units, force, residual = self.null_space_potential.equilibrium(
                allocated_body, initial, rotation, self.config.attachment_points_m, lengths)
            self._potential_equilibrium_cache_rotation = rotation.copy()
            self._potential_equilibrium_cache_lengths = lengths.copy()
            self._potential_equilibrium_cache_units = units.copy()
            self._potential_equilibrium_cache_force = force
            self._potential_equilibrium_residual = residual
            return units
        if self.config.null_space_mode == "static_radial":
            mu_body = allocated_body + self._internal_bias(
                matrix, self.config.payload_mass_kg, self.config.gravity_mps2)
        else:
            mu_body = allocated_body
        mu_blocks = mu_body.reshape(3, 3)
        # Rows are stacked vehicle blocks; columns of the controller layout
        # are vehicle force vectors, matching MATLAB reshape(..., 3, n).
        mu_world = rotation @ mu_blocks.T
        directions = np.zeros((3, 3), dtype=float)
        for index in range(3):
            magnitude = float(np.linalg.norm(mu_world[:, index]))
            if magnitude < self.config.force_norm_epsilon:
                raise ValueError("equilibrium link tension is too small")
            # q points from vehicle to load; with ROS z-up the hover direction
            # therefore has a negative z component.
            directions[:, index] = -mu_world[:, index] / magnitude
        return directions

    def equilibrium_bias(self, rotation):
        """Use the frozen handoff equilibrium, including during yaw motion."""
        if self.config.null_space_mode == "static_radial":
            return self._internal_bias(self._allocation_matrix_cache,
                                       self.config.payload_mass_kg, self.config.gravity_mps2)
        if self.config.null_space_mode == "none":
            return np.zeros(9)
        if self._potential_equilibrium_cache_force is None:
            self.equilibrium_link_units(rotation)
        return self._potential_equilibrium_cache_force.copy()

    def _update_attitude_integral(self, rotation, desired_rotation, target, dt,
                                  desired_force, pd_moment, matrix, gram,
                                  internal_bias, link_units):
        """Accept integral increments only where current cables can transmit them.

        The 6D allocator chooses free force vectors, but taut cables transmit
        their positive projection along measured cable directions. Compare
        the increment in that projected moment to the proposed body moment;
        a positive directional response is required. Residual wrench size is
        deliberately irrelevant because three cables cannot realize all six
        arbitrary wrench components at fixed geometry.
        """
        helper = self.attitude_integral
        helper.configure(
            target.get("payload_attitude_integral_gain_nm_per_rad_s",
                       (5.e-5, 5.e-5, 2.e-5)),
            target.get("payload_attitude_integral_limit_nm", .0015),
            target.get("payload_attitude_integral_rate_limit_nmps", .00015))
        weight = float(target.get("payload_attitude_integral_weight", 1.))
        yaw_enabled = bool(target.get("payload_yaw_enabled", True))
        authority = [1.]

        def body_moment(world_moment):
            moment = weight * (rotation.T @ world_moment)
            if not yaw_enabled:
                moment[2] = 0.
            return moment

        def projected_allocation(moment):
            rhs = np.concatenate([rotation.T @ desired_force, pd_moment + moment])
            body_forces = matrix.T @ np.linalg.solve(gram, rhs) + internal_bias
            world_forces = rotation @ body_forces.reshape(3, 3).T
            signed = -np.sum(link_units * world_forces, axis=0)
            transmitted = -link_units * np.maximum(signed, 0.)
            projected_moment = np.sum(np.cross(
                self.config.attachment_points_m.T,
                (rotation.T @ transmitted).T), axis=0)
            return signed, projected_moment

        def accept(candidate, previous):
            candidate_body, previous_body = body_moment(candidate), body_moment(previous)
            candidate_tensions, candidate_projected = projected_allocation(candidate_body)
            previous_tensions, previous_projected = projected_allocation(previous_body)
            if (not np.all(np.isfinite(candidate_tensions))
                    or not np.all(np.isfinite(candidate_projected))):
                authority[0] = 0.
                return "allocation_nonfinite"
            # Reject a step further into compression; allow steps that recover
            # positive tension when the previous PD wrench is already infeasible.
            if np.any((candidate_tensions <= 0.)
                      & (candidate_tensions < previous_tensions - 1.e-12)):
                authority[0] = 0.
                return "allocation_tension"
            delta = candidate_body - previous_body
            magnitude_squared = float(delta @ delta)
            if magnitude_squared > np.finfo(float).tiny:
                authority[0] = float((candidate_projected - previous_projected) @ delta
                                     / magnitude_squared)
                if authority[0] <= 1.e-8:
                    return "allocation_authority"
            return True

        snapshot = helper.update(
            rotation, desired_rotation, dt,
            enabled=bool(target.get("payload_attitude_integral_enabled", False)),
            learning=bool(target.get("payload_attitude_integral_learning", False)),
            freeze_reason=target.get("payload_attitude_integral_freeze_reason", "gated"),
            tick=target.get("payload_attitude_integral_tick"),
            yaw_enabled=yaw_enabled, weight=weight,
            weight_dot=target.get("payload_attitude_integral_weight_dot", 0.),
            accept=accept)
        snapshot["payload_attitude_integral_projection_authority"] = authority[0]
        return snapshot

    def _update_transport_yaw_integral(self, payload_state, target, error_z,
                                       base_moment_z, dt):
        """Learn only a bounded beta-mode yaw moment after tension handoff."""
        cfg = self.config
        beta_feedback = payload_state.get("feedback_mode") == "velocity_free_beta"
        yaw_enabled = bool(target.get("payload_yaw_enabled", True))
        enabled = bool(cfg.transport_yaw_integral_enabled and beta_feedback and yaw_enabled)
        if not enabled:
            self._transport_yaw_integral_moment_nm = 0.0
            self._transport_yaw_integral_tick = None
            return dict(payload_yaw_integral_active=False,
                        payload_yaw_integral_error_rad=float(error_z),
                        payload_yaw_integral_moment_nm=0.0,
                        payload_yaw_integral_rate_nmps=0.0,
                        payload_yaw_integral_saturated=False)
        try:
            blend = float(target.get("transport_blend", 0.0))
            weight = float(target.get("payload_yaw_integral_weight", 1.0))
            weight_rate = float(target.get("payload_yaw_integral_weight_rate_nmps", 0.0))
            tick = target.get("potential_tick")
            reused = bool(target.get("payload_control_reused", False))
            if (not math.isfinite(blend) or not math.isfinite(weight)
                    or not math.isfinite(weight_rate) or not 0.0 <= weight <= 1.0):
                raise ValueError("invalid yaw integral gate")
        except (TypeError, ValueError, OverflowError):
            blend, weight, weight_rate, tick, reused = 0., 0., 0., None, True
        if weight <= 1.e-12:
            self._transport_yaw_integral_moment_nm = 0.0
            self._transport_yaw_integral_tick = tick
            return dict(payload_yaw_integral_active=False,
                        payload_yaw_integral_error_rad=float(error_z),
                        payload_yaw_integral_moment_nm=0.0,
                        payload_yaw_integral_rate_nmps=0.0,
                        payload_yaw_integral_saturated=False)
        learning = blend >= .99 and not bool(target.get("payload_landing_active", False))
        duplicate = tick is not None and tick == self._transport_yaw_integral_tick
        before = self._transport_yaw_integral_moment_nm
        saturated = False
        if learning and not reused and not duplicate and math.isfinite(float(dt)) and dt > 1.e-6:
            step = min(float(dt), .10)
            change = -cfg.transport_yaw_integral_gain_nm_per_rad_s * float(error_z) * step
            maximum_change = cfg.transport_yaw_integral_rate_limit_nmps * step
            change = float(np.clip(change, -maximum_change, maximum_change))
            candidate = float(np.clip(
                before + change, -cfg.transport_yaw_integral_limit_nm,
                cfg.transport_yaw_integral_limit_nm))
            moment_limit = float(cfg.se3_moment_limit_nm)
            # Conditional anti-windup at the total SE(3) moment boundary.
            if (abs(base_moment_z + candidate) > moment_limit
                    and change * (base_moment_z + candidate) > 0.0):
                saturated = True
            else:
                self._transport_yaw_integral_moment_nm = candidate
                saturated = abs(candidate) >= cfg.transport_yaw_integral_limit_nm - 1.e-15
            self._transport_yaw_integral_tick = tick
        value = weight * self._transport_yaw_integral_moment_nm
        applied = float(np.clip(base_moment_z + value,
                                -cfg.se3_moment_limit_nm, cfg.se3_moment_limit_nm)
                        - base_moment_z)
        state_rate = ((self._transport_yaw_integral_moment_nm - before)
                      / max(float(dt), 1.e-6))
        applied_rate = weight * state_rate + weight_rate * self._transport_yaw_integral_moment_nm
        if abs(applied-value) > 1.e-15:
            applied_rate = 0.0
        return dict(
            payload_yaw_integral_active=bool(learning),
            payload_yaw_integral_error_rad=float(error_z),
            payload_yaw_integral_moment_nm=float(applied),
            payload_yaw_integral_rate_nmps=float(applied_rate),
            payload_yaw_integral_saturated=bool(saturated or abs(applied-value) > 1.e-15),
        )

    def compute(self, payload_state, vehicle_states, target, dt):
        """Return per-vehicle force commands or ``None`` for invalid payload state."""
        if not bool(target.get("payload_attitude_integral_enabled", False)):
            self.reset_attitude_integral()
        if not payload_state or not bool(payload_state.get("valid", False)):
            return None
        if len(vehicle_states) != 3:
            raise ValueError("slung-load controller requires three vehicle states")
        try:
            dt = float(dt)
        except (TypeError, ValueError, OverflowError):
            return None
        if not math.isfinite(dt):
            return None
        potential_dt = target.get("potential_dt_s", dt)
        dt = float(np.clip(dt, 0.001, 0.05))
        beta_feedback = payload_state.get("feedback_mode") == "velocity_free_beta"
        try:
            p0 = self._state_vector(payload_state, "position")
            r0 = _project_so3(payload_state["rotation"])
            measured_vehicle_positions = np.array([
                self._state_vector(vehicle, "position") for vehicle in vehicle_states])
            beta_body = np.zeros(6)
            if beta_feedback and (self.config.null_space_mode != "static_radial"
                                  or payload_state.get("beta_body") is not None):
                beta_body = np.asarray(payload_state["beta_body"], dtype=float).reshape(6)
                if not np.all(np.isfinite(beta_body)):
                    return None
                omega0 = beta_body[:3]
                v0 = r0 @ beta_body[3:]
                a0 = np.zeros(3)
            else:
                v0 = self._state_vector(payload_state, "velocity", np.zeros(3))
                a0 = self._state_vector(payload_state, "acceleration", np.zeros(3))
                omega0 = self._state_vector(payload_state, "body_rate", np.zeros(3))
            pd = self._state_vector(target, "position")
            vd = self._state_vector(target, "velocity", np.zeros(3))
            ad = self._state_vector(target, "acceleration", np.zeros(3))
            rd = _project_so3(target.get("rotation", np.eye(3)))
            omegad = self._state_vector(target, "body_rate", np.zeros(3))
            omegadd = self._state_vector(target, "body_rate_dot", np.zeros(3))
        except (KeyError, TypeError, ValueError, np.linalg.LinAlgError):
            return None

        ep = p0 - pd
        ev = v0 - vd
        gravity = np.array([0.0, 0.0, self.config.gravity_mps2])
        e_r = 0.5 * _vee(rd.T @ r0 - r0.T @ rd)
        e_omega = omega0 - r0.T @ rd @ omegad
        inertia = np.diag(self.config.payload_inertia_kgm2)
        se3_diagnostics = {}
        yaw_integral_diagnostics = dict(
            payload_yaw_integral_active=False,
            payload_yaw_integral_error_rad=float(e_r[2]),
            payload_yaw_integral_moment_nm=0.0,
            payload_yaw_integral_rate_nmps=0.0,
            payload_yaw_integral_saturated=False)
        if beta_feedback:
            self.position_integral[:] = 0.0
            se3_wrench = self._velocity_free_wrench(
                payload_state, target, r0, p0, rd, pd, vd, ad, omegad, omegadd)
            if se3_wrench is None:
                return None
            desired_force, desired_moment, se3_diagnostics = se3_wrench
            yaw_integral_diagnostics = self._update_transport_yaw_integral(
                payload_state, target, e_r[2], desired_moment[2], dt)
            desired_moment[2] += yaw_integral_diagnostics[
                "payload_yaw_integral_moment_nm"]
            desired_moment[2] = float(np.clip(
                desired_moment[2], -self.config.se3_moment_limit_nm,
                self.config.se3_moment_limit_nm))
            # Fd/m0 is the requested (a0 + g e3) term used by the MATLAB
            # cable-force construction, expressed in ROS z-up coordinates.
            desired_load_acceleration = desired_force / self.config.payload_mass_kg - gravity
            gyroscopic_moment = np.zeros(3)
        else:
            integral_rate = ev + self.config.c1 * ep
            self.position_integral = np.clip(
                self.position_integral + dt * integral_rate,
                -self.config.integral_limit,
                self.config.integral_limit,
            )
            desired_load_acceleration = (
                ad - self.config.position_gain * ep
                - self.config.velocity_gain * ev
                - self.config.integral_gain * self.position_integral
            )
            desired_force = self.config.payload_mass_kg * (
                desired_load_acceleration + gravity
            )
            feedforward = r0.T @ rd @ omegad
            gyroscopic_moment = np.cross(omega0, inertia @ omega0)
            # Desired rates live in Rd's body frame. Their derivative after
            # transport into the measured body includes -omega x feedforward.
            desired_moment = (
                gyroscopic_moment
                - inertia @ np.cross(omega0, feedforward)
                + inertia @ r0.T @ rd @ omegadd
                - _as_vector(target["payload_attitude_gain"], "payload_attitude_gain") * e_r
                - _as_vector(target["payload_rate_gain"], "payload_rate_gain") * e_omega
            )
            if not bool(target.get("payload_yaw_enabled", True)):
                desired_moment[2] = 0.0
            yaw_integral_diagnostics = self._update_transport_yaw_integral(
                payload_state, target, e_r[2], desired_moment[2], dt)
            desired_moment[2] = float(np.clip(
                desired_moment[2] + yaw_integral_diagnostics[
                    "payload_yaw_integral_moment_nm"],
                -self.config.se3_moment_limit_nm,
                self.config.se3_moment_limit_nm))
        matrix = self._allocation_matrix_cache
        gram = self._allocation_gram
        if self._allocation_singular:
            raise ValueError("slung-load tension allocation matrix is singular")
        potential = self.null_space_potential
        if self.config.null_space_mode in ("potential_ch7", "potential_repulsive"):
            null_space_diagnostics = potential.update(
                potential.target(measured_vehicle_positions, r0), potential_dt,
                reused=bool(target.get("payload_control_reused", False)),
                tick=target.get("potential_tick"))
        else:
            bias = (self._internal_bias(matrix, self.config.payload_mass_kg,
                                       self.config.gravity_mps2)
                    if self.config.null_space_mode == "static_radial" else np.zeros(9))
            potential.last_pair_distances = pair_distances(measured_vehicle_positions)
            potential.force = potential.last_target = bias
            null_space_diagnostics = potential.snapshot()
        internal_bias = null_space_diagnostics["null_space_force_body"]

        link_units = np.zeros((3, 3))
        link_rates = np.zeros((3, 3))
        reference_cascade = self.config.transport_force_mode == "reference_cascade"
        beta_kinematics = beta_feedback and not reference_cascade
        omega_for_ai = (beta_body[:3] if beta_kinematics else omega0)
        for index, vehicle in enumerate(vehicle_states):
            pv = measured_vehicle_positions[index]
            vv = self._state_vector(vehicle, "velocity", vehicle.get("control_velocity", np.zeros(3)))
            rho_world = r0 @ self.config.attachment_points_m[:, index]
            attachment = p0 + rho_world
            relative = attachment - pv
            link_units[:, index] = _normalize(relative, [0.0, 0.0, -1.0])
            payload_omega_world = r0 @ omega_for_ai
            if beta_kinematics:
                # beta is the pose-only auxiliary twist.  It is the permitted
                # velocity reference in velocity-free mode, never mocap twist.
                beta_omega_world = r0 @ beta_body[:3]
                vehicle_attachment_velocity = r0 @ beta_body[3:] + np.cross(
                    beta_omega_world, rho_world)
            else:
                vehicle_attachment_velocity = v0 + np.cross(payload_omega_world, rho_world)
            relative_velocity = vehicle_attachment_velocity - vv
            link_rates[:, index] = (
                (np.eye(3) - np.outer(link_units[:, index], link_units[:, index]))
                @ relative_velocity / max(float(np.linalg.norm(relative)), 1.0e-6)
            )

        integral_target = target
        if beta_feedback:
            integral_target = dict(target, payload_attitude_integral_enabled=False)
        attitude_integral = self._update_attitude_integral(
            r0, rd, integral_target, dt, desired_force, desired_moment, matrix, gram,
            internal_bias, link_units)
        desired_moment += attitude_integral["payload_attitude_integral_body_moment"]
        omega0_dot_cmd = np.linalg.solve(
            inertia, desired_moment - gyroscopic_moment
        )
        rhs = np.concatenate([r0.T @ desired_force, desired_moment])
        mu_body = matrix.T @ np.linalg.solve(gram, rhs)
        mu_body += internal_bias
        mu_desired = r0 @ mu_body.reshape(3, 3).T

        if self.previous_link_units is None:
            self.previous_link_units = link_units.copy()
        outputs = []
        previous_perpendicular_forces = getattr(self, "previous_perpendicular_forces", None)
        if previous_perpendicular_forces is None:
            previous_perpendicular_forces = [None, None, None]
        previous_pos_fast_forces = getattr(self, "previous_pos_fast_forces", None)
        if previous_pos_fast_forces is None:
            previous_pos_fast_forces = [None, None, None]
        # Establish link-direction correction continuously with TAUT_RAMP.
        # Full-strength correction at handoff can pull an aircraft inward when
        # its measured cable direction still differs from static allocation.
        link_gain_scale = float(np.clip(target.get("link_gain_scale", 1.0), 0.0, 1.0))
        pos_fast = self.config.transport_force_mode == "pos_fast"
        if reference_cascade:
            # Aircraft position hold supplies cable-motion damping in this
            # cascade.  Keep load feedback in tension allocation, and support
            # aircraft inertia from the desired attachment motion only.
            link_gain_scale = 0.0
        (nominal_units, nominal_rates, nominal_omegas,
         nominal_accelerations, nominal_omega_dots) = (
            self._nominal_link_kinematics(
                target, rd, ad, omegad, omegadd, dt,
                matrix=matrix, gram=gram, internal_bias=internal_bias,
                bias_rate=null_space_diagnostics["null_space_rate_body"],
                bias_acceleration=null_space_diagnostics["null_space_acceleration_body"],
                yaw_moment_bias=yaw_integral_diagnostics.get(
                    "payload_yaw_integral_moment_nm", 0.0),
                yaw_moment_rate=yaw_integral_diagnostics.get(
                    "payload_yaw_integral_rate_nmps", 0.0)))
        for index, vehicle in enumerate(vehicle_states):
            pv = measured_vehicle_positions[index]
            vv = self._state_vector(
                vehicle, "velocity", vehicle.get("control_velocity", np.zeros(3)))
            q = link_units[:, index]
            qdot = link_rates[:, index]
            omega_link = np.cross(q, qdot)
            rho = self.config.attachment_points_m[:, index]
            rho_world = r0 @ rho
            attachment = p0 + rho_world
            if reference_cascade or (pos_fast and not self.config.pos_fast_use_se3_ai):
                ai = (
                    ad + gravity
                    + rd @ (_hat(omegad) @ (_hat(omegad) @ rho))
                    - rd @ _hat(rho) @ omegadd
                )
            else:
                if self.config.use_closed_loop_angular_accel_in_ai:
                    ai = (
                        desired_load_acceleration + gravity
                        + r0 @ (_hat(omega_for_ai) @ (_hat(omega_for_ai) @ rho))
                        - r0 @ _hat(rho) @ omega0_dot_cmd
                    )
                else:
                    # Retain closed-loop translational Fd/m0 authority, while
                    # using open-loop reference angular kinematics so payload
                    # roll/yaw swings cannot inject 2x-harmonic centripetal
                    # pulses or closed-loop J0^-1*Md spikes into aircraft tilt.
                    ai = (
                        desired_load_acceleration + gravity
                        + rd @ (_hat(omegad) @ (_hat(omegad) @ rho))
                        - rd @ _hat(rho) @ omegadd
                    )
            mu_id = mu_desired[:, index]
            signed_tension = -float(q @ mu_id)
            allocated_qid = _normalize(-mu_id, self.previous_link_units[:, index])
            desired_tension = max(signed_tension, 0.0)
            mu_i = -desired_tension * q
            q_nom = nominal_units[:, index]
            q_nom_dot = nominal_rates[:, index]
            q_nom_omega = nominal_omegas[:, index]
            q_nom_ddot_perp = nominal_accelerations[:, index]
            nominal_omega_dot = nominal_omega_dots[:, index]
            qid = self._condition_desired_link_direction(
                allocated_qid, q, q_nom, signed_tension, dt, index)
            eq = np.cross(qid, q)
            self.link_integrals[:, index] = np.clip(
                self.link_integrals[:, index] + dt * eq,
                -self.config.link_integral_limit,
                self.config.link_integral_limit,
            )
            q_hat_sq = _hat(q) @ _hat(q)
            e_omega_link = omega_link + q_hat_sq @ q_nom_omega
            correction = -link_gain_scale * (
                self.config.link_kq * eq
                + self.config.link_komega * e_omega_link
                + self.config.link_integral_gain * self.link_integrals[:, index]
                + float(q @ q_nom_omega) * q_nom_dot
                + q_hat_sq @ nominal_omega_dot
            )
            mass = float(vehicle.get("mass", 0.043))
            length = float(self.config.link_lengths_m[index])
            correction_limit = float(self.config.link_force_correction_limit_n)
            if pos_fast:
                # Dynamic cable-anchor mode: base force carries tension,
                # centripetal support, and attachment acceleration; feedback
                # closes on the measured attachment plus desired cable axis.
                if self.config.pos_fast_use_beta_vel:
                    if beta_feedback:
                        va_i = r0 @ beta_body[3:] + np.cross(r0 @ beta_body[:3], rho_world)
                    else:
                        va_i = v0 + np.cross(payload_omega_world, rho_world)
                else:
                    va_i = vd + np.cross(rd @ omegad, rd @ rho)
                p_hold = attachment - length * qid
                v_hold = va_i - length * q_nom_dot
                ep_i = pv - p_hold
                ev_i = vv - v_hold
                projection = np.eye(3) - np.outer(q, q)
                position_force_raw = -mass * (
                    self.config.pos_fast_kp * ep_i + self.config.pos_fast_kv * ev_i)
                if self.config.pos_fast_perp_only:
                    position_force = link_gain_scale * (projection @ position_force_raw)
                    formation_force = (
                        link_gain_scale * (-mass * length * (projection @ q_nom_ddot_perp))
                        if self.config.pos_fast_use_formation_ff else np.zeros(3)
                    )
                else:
                    position_force = link_gain_scale * position_force_raw
                    formation_force = (
                        link_gain_scale * (-mass * length * q_nom_ddot_perp)
                        if self.config.pos_fast_use_formation_ff else np.zeros(3)
                    )
                raw_pos_fast_force = position_force + formation_force
                pos_fast_force, pos_fast_mag_limited, pos_fast_rate_limited = (
                    self._limit_pos_fast_force(
                        raw_pos_fast_force,
                        (None if previous_pos_fast_forces is None
                         else previous_pos_fast_forces[index]), dt))
                u_parallel = (
                    mu_i + mass * length * float(omega_link @ omega_link) * q
                    + mass * q * float(q @ ai))
                kinematic_force = -mass * q_hat_sq @ ai
                u_perp = pos_fast_force + kinematic_force
                total_force = u_parallel + u_perp
                raw_link_force = np.zeros(3)
                link_force = np.zeros(3)
                correction_norm = 0.0
                bounded_correction = np.zeros(3)
            else:
                va_i = (v0 + np.cross(payload_omega_world, rho_world)
                        if not beta_feedback else
                        r0 @ beta_body[3:] + np.cross(r0 @ beta_body[:3], rho_world))
                p_hold = attachment - length * qid
                v_hold = va_i - length * q_nom_dot
                ep_i = pv - p_hold
                ev_i = vv - v_hold
                u_parallel = (
                    mu_i + mass * length * float(omega_link @ omega_link) * q
                    + mass * q * float(q @ ai))
                raw_link_force = mass * length * np.cross(q, correction)
                link_force, _ = self._limit_link_force(
                    raw_link_force, previous_perpendicular_forces[index], dt)
                correction_norm = float(np.linalg.norm(raw_link_force))
                bounded_correction = raw_link_force * min(
                    1.0, correction_limit / max(correction_norm, 1.0e-12))
                kinematic_force = -mass * q_hat_sq @ ai
                u_perp = link_force + kinematic_force
                total_force = u_parallel + u_perp
                raw_pos_fast_force = np.zeros(3)
                pos_fast_force = np.zeros(3)
                pos_fast_mag_limited = False
                pos_fast_rate_limited = False
            outputs.append({
                "force": total_force,
                "force_dot": np.zeros(3),
                "raw_link_force": raw_link_force.copy(),
                "link_force": link_force.copy(),
                "link_force_magnitude_limited": correction_norm > correction_limit,
                "link_force_rate_limited": bool(
                    np.linalg.norm(link_force - bounded_correction) > 1.0e-12
                ),
                "kinematic_perpendicular_force": kinematic_force.copy(),
                "kinematic_specific_acceleration": ai.copy(),
                "perpendicular_force": u_perp.copy(),
                "payload_position_error": ep.copy(),
                "payload_velocity_error": ev.copy(),
                "payload_attitude_error": e_r.copy(),
                "link_direction": q.copy(),
                "desired_link_direction": qid.copy(),
                "raw_desired_link_direction": allocated_qid.copy(),
                "link_direction_error": eq.copy(),
                "desired_tension": desired_tension,
                "desired_tension_signed": signed_tension,
                "desired_tension_vector": mu_id.copy(),
                "nominal_link_direction": q_nom.copy(),
                "nominal_link_rate": q_nom_dot.copy(),
                "nominal_link_omega": q_nom_omega.copy(),
                "nominal_link_acceleration_perp": q_nom_ddot_perp.copy(),
                "nominal_link_omega_dot": nominal_omega_dot.copy(),
                "attachment_velocity_beta": va_i.copy(),
                "pos_fast_position_hold": p_hold.copy(),
                "pos_fast_velocity_hold": v_hold.copy(),
                "pos_fast_position_error": ep_i.copy(),
                "pos_fast_velocity_error": ev_i.copy(),
                "pos_fast_perp_force_raw": (
                    raw_pos_fast_force.copy() if pos_fast else np.zeros(3)),
                "pos_fast_perp_force": pos_fast_force.copy(),
                "pos_fast_force_magnitude_limited": bool(pos_fast_mag_limited),
                "pos_fast_force_rate_limited": bool(pos_fast_rate_limited),
            })
        vehicle_forces = np.asarray([output["force"] for output in outputs], dtype=float)
        # The rate limiter applies only to cable-direction correction. Keep
        # kinematic compensation out of its history, including on short ticks.
        self.previous_perpendicular_forces = [
            output["link_force"].copy() for output in outputs
        ]
        self.previous_pos_fast_forces = [
            output["pos_fast_perp_force"].copy() for output in outputs
        ]
        if self.previous_vehicle_forces is None:
            vehicle_force_dots = np.zeros_like(vehicle_forces)
        else:
            vehicle_force_dots = (vehicle_forces - self.previous_vehicle_forces) / dt
            vehicle_force_dots = np.clip(
                vehicle_force_dots,
                -float(self.config.force_dot_limit_nps),
                float(self.config.force_dot_limit_nps),
            )
        # ROS Noetic uses Python 3.8; these arrays both come from the same outputs.
        for output, force_dot in zip(outputs, vehicle_force_dots):
            output["force_dot"] = force_dot.copy()
        self.previous_vehicle_forces = vehicle_forces.copy()
        self.previous_link_units = link_units.copy()
        return {
            **attitude_integral,
            **se3_diagnostics,
            **yaw_integral_diagnostics,
            **null_space_diagnostics,
            "force_mode": self.config.transport_force_mode,
            "vehicles": outputs,
            "payload_position_error": ep,
            "payload_velocity_error": ev,
            "payload_attitude_error": e_r,
            "desired_force": desired_force,
            "desired_moment": desired_moment,
            "link_units": link_units,
        }
