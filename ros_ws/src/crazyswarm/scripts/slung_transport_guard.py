"""ROS-independent physical handoff checks and bounded support integration."""

import math

import numpy as np


class SlungTransportGuard:
    def __init__(self, min_distance_m=0.30, prediction_s=0.35,
                 height_error_m=0.08, confirm_s=0.20):
        values = (min_distance_m, prediction_s, height_error_m, confirm_s)
        if any(not math.isfinite(float(v)) or float(v) <= 0 for v in values):
            raise ValueError("transport guard limits must be positive and finite")
        self.min_distance_m = float(min_distance_m)
        self.prediction_s = float(prediction_s)
        self.height_error_m = float(height_error_m)
        self.confirm_s = float(confirm_s)
        self.reset()

    def reset(self):
        self._since = {}

    def _persistent(self, name, active, now):
        if not active:
            self._since.pop(name, None)
            return False
        self._since.setdefault(name, float(now))
        return float(now) - self._since[name] >= self.confirm_s - 1e-12

    def check(self, now, positions, velocities, height_error=None,
              rate_saturated=False):
        positions = np.asarray(positions, dtype=float).reshape(3, 3)
        velocities = np.asarray(velocities, dtype=float).reshape(3, 3)
        if not np.all(np.isfinite(positions)) or not np.all(np.isfinite(velocities)):
            return dict(reason="nonfinite_geometry", minimum_distance_m=float("nan"),
                        predicted_distance_m=float("nan"))
        minimum, predicted = float("inf"), float("inf")
        for a, b in ((0, 1), (0, 2), (1, 2)):
            relative = positions[a] - positions[b]
            rate = velocities[a] - velocities[b]
            minimum = min(minimum, float(np.linalg.norm(relative)))
            speed_sq = float(rate @ rate)
            closest_time = (float(np.clip(-relative @ rate / speed_sq, 0, self.prediction_s))
                            if speed_sq > 1e-12 else 0.0)
            predicted = min(predicted, float(np.linalg.norm(relative + closest_time * rate)))
        # An actual boundary violation is immediate. Prediction and noisy
        # height/rate signals require persistence, each with its own timer.
        predicted_fault = self._persistent("distance", predicted < self.min_distance_m, now)
        height_fault = self._persistent("height_drop", height_error is not None
                                        and float(height_error) > self.height_error_m, now)
        rate_fault = self._persistent("rate_saturation", bool(rate_saturated), now)
        reason = ("distance" if minimum < self.min_distance_m or predicted_fault else
                  "height_drop" if height_fault else "rate_saturation" if rate_fault else "")
        return dict(reason=reason, minimum_distance_m=minimum, predicted_distance_m=predicted)


class SlungSupportTrim:
    """Carry only the prelift/model force residual, then adjust via bounded I."""
    def __init__(self, limit_n=0.25, integral_gain=0.20, rate_limit_nps=0.03,
                 lower_limit_n=0.0, attitude_integral_gain=0.0,
                 attitude_rate_limit_nps=0.015):
        if any(not math.isfinite(float(v)) or float(v) <= 0
               for v in (limit_n, integral_gain, rate_limit_nps)):
            raise ValueError("support trim limits must be positive and finite")
        lower_limit_n = float(lower_limit_n)
        attitude_integral_gain = float(attitude_integral_gain)
        attitude_rate_limit_nps = float(attitude_rate_limit_nps)
        if (not math.isfinite(lower_limit_n) or lower_limit_n > 0.0 or
                abs(lower_limit_n) > float(limit_n) + 1.0e-12):
            raise ValueError("support trim lower_limit_n must be in [-limit_n, 0]")
        if (not math.isfinite(attitude_integral_gain) or attitude_integral_gain < 0.0 or
                not math.isfinite(attitude_rate_limit_nps) or attitude_rate_limit_nps <= 0.0):
            raise ValueError("support trim attitude integral parameters invalid")
        self.limit_n = float(limit_n)
        self.lower_limit_n = lower_limit_n
        self.integral_gain = float(integral_gain)
        self.rate_limit_nps = float(rate_limit_nps)
        self.attitude_integral_gain = attitude_integral_gain
        self.attitude_rate_limit_nps = attitude_rate_limit_nps
        self.reset()

    def reset(self):
        self.bias = np.zeros(3)
        self.requested_bias = np.zeros(3)
        self.initialization_clipped = np.zeros(3, dtype=bool)
        self.limits = np.full(3, self.limit_n)
        self.lower_limits = np.full(3, self.lower_limit_n)
        self.initialized = False

    @staticmethod
    def _force_vector(value, name, *, nonnegative=False):
        array = np.asarray(value, dtype=float)
        if array.shape != (3,) or not np.all(np.isfinite(array)):
            raise ValueError(name + " must contain three finite values")
        if nonnegative and np.any(array < 0.0):
            raise ValueError(name + " must be nonnegative")
        return array

    def initialize(self, handoff_z, model_z, available_z=None):
        handoff = self._force_vector(handoff_z, "handoff_z", nonnegative=True)
        model = self._force_vector(model_z, "model_z", nonnegative=True)
        raw_residual = handoff - model
        if self.lower_limit_n < 0.0:
            self.requested_bias = raw_residual.copy()
            # Keep total vertical force safely positive (>= 0.05 N) even with
            # negative trim on over-performing vehicles.
            safe_floor = np.minimum(0.0, 0.05 - model)
            self.lower_limits = np.maximum(np.full(3, self.lower_limit_n), safe_floor)
        else:
            self.requested_bias = np.maximum(raw_residual, 0.0)
            self.lower_limits = np.zeros(3)
        if available_z is None:
            # Preserve the original 0.25 N bound for callers without explicit
            # actuator headroom information.
            self.limits = np.full(3, self.limit_n)
        else:
            available = self._force_vector(available_z, "available_z", nonnegative=True)
            headroom = np.maximum(available - model, 0.0)
            # A handoff residual larger than the normal trim cap must be
            # retained to avoid a force step. Its per-vehicle ceiling is
            # bounded by both the residual/cap and available vertical force.
            requested_limit = np.maximum(self.limit_n, np.maximum(self.requested_bias, 0.0))
            self.limits = np.minimum(requested_limit, headroom)
        self.bias = np.clip(self.requested_bias, self.lower_limits, self.limits)
        self.initialization_clipped = (
            (self.requested_bias > self.limits + 1.0e-12)
            | (self.requested_bias < self.lower_limits - 1.0e-12)
        )
        self.initialized = True
        return self.bias.copy()

    def update(self, height_error, dt, thrust_saturated=None,
               attitude_error_world=None, attachment_world=None,
               attitude_learning=False):
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("support trim dt must be positive and finite")
        if not self.initialized:
            return self.bias.copy(), np.zeros(3)
        if not math.isfinite(float(height_error)):
            raise ValueError("support trim height error must be finite")
        derivative = np.full(3, np.clip(self.integral_gain * float(height_error),
                                       -self.rate_limit_nps, self.rate_limit_nps))
        saturated = None
        if thrust_saturated is not None:
            saturated = np.asarray(thrust_saturated, dtype=bool)
            if saturated.shape != (3,):
                raise ValueError("thrust_saturated must contain three values")
        if (attitude_learning and self.attitude_integral_gain > 0.0 and
                attitude_error_world is not None and attachment_world is not None and
                (saturated is None or not np.any(saturated))):
            err_w = np.asarray(attitude_error_world, dtype=float).reshape(3)
            att_w = np.asarray(attachment_world, dtype=float).reshape(3, 3)
            if np.all(np.isfinite(err_w)) and np.all(np.isfinite(att_w)):
                # Torque from vertical force dFz_i at world lever r_i is
                # (r_i x dFz_i e_z) = dFz_i [r_y, -r_x, 0]. Choosing
                # u_i = (r_i x err_w)_z = r_x * err_y - r_y * err_x opposes
                # both roll and pitch error at any payload yaw angle.
                lever_xy = np.linalg.norm(att_w[:2, :], axis=0)
                lever_scale = max(float(np.mean(lever_xy)), 0.01)
                raw_u = (att_w[0, :] * err_w[1] - att_w[1, :] * err_w[0]) / lever_scale
                zero_sum_u = raw_u - float(np.mean(raw_u))
                att_deriv = self.attitude_integral_gain * zero_sum_u
                peak_att = float(np.max(np.abs(att_deriv)))
                if peak_att > self.attitude_rate_limit_nps:
                    att_deriv = att_deriv * (self.attitude_rate_limit_nps / peak_att)
                derivative = derivative + att_deriv
        if saturated is not None:
            # Do not wind up while an actuator cannot supply more force.
            derivative[saturated & (derivative > 0)] = 0.0
        previous = self.bias.copy()
        self.bias = np.clip(previous + derivative * dt, self.lower_limits, self.limits)
        return self.bias.copy(), (self.bias - previous) / dt
