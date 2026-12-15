"""ROS-independent potential forces and invariant null-space filtering."""

import math

import numpy as np


def pair_distances(positions):
    """Distances in fleet order (12, 13, 23)."""
    a, b, c = np.asarray(positions, dtype=float)
    return np.linalg.norm([a-b, a-c, b-c], axis=1)


def distance_fields(distances):
    d12, d13, d23 = distances
    return dict(inter_uav_dist_12_m=d12, inter_uav_dist_13_m=d13,
                inter_uav_dist_23_m=d23, inter_uav_dist_min_m=min(distances))


def _finite_vector(value, length, name):
    result = np.asarray(value, dtype=float).reshape(-1)
    if result.size != length or not np.all(np.isfinite(result)):
        raise ValueError("%s must contain %d finite values" % (name, length))
    return result


class NullSpacePotentialFilter:
    """Pairwise formation potential projected into the wrench null space.

    Stacked force blocks use vehicle order and column-major vectorization,
    matching ``SlungLoadController._allocation_matrix``.
    """

    MODES = ("static_radial", "potential_ch7", "potential_repulsive", "none")

    def __init__(self, allocation_matrix, mode="static_radial", r_min_m=.22,
                 r_max_m=.98, r_act_m=.55, gain_nm=.007,
                 repulsive_gain=3.e-4, tau_null_s=.25,
                 max_null_rms_n=.070, barrier_epsilon_m=.005,
                 max_filter_dt_s=.10, zeta_null=1.0, tolerance=None):
        self.P = np.asarray(allocation_matrix, dtype=float).copy()
        if self.P.ndim != 2 or self.P.shape[0] != 6 or not np.all(np.isfinite(self.P)):
            raise ValueError("allocation_matrix must be a finite 6 by 3N matrix")
        self.vehicle_count = self.P.shape[1] // 3
        if self.P.shape[1] != 3 * self.vehicle_count or self.vehicle_count < 2:
            raise ValueError("allocation_matrix must contain at least two vehicle force blocks")
        if mode not in self.MODES:
            raise ValueError("null-space mode must be one of %s" % (self.MODES,))
        self.mode = str(mode)
        values = {
            "r_min_m": r_min_m, "r_max_m": r_max_m, "r_act_m": r_act_m,
            "gain_nm": gain_nm, "repulsive_gain": repulsive_gain,
            "tau_null_s": tau_null_s, "max_null_rms_n": max_null_rms_n,
            "barrier_epsilon_m": barrier_epsilon_m,
            "max_filter_dt_s": max_filter_dt_s,
            "zeta_null": zeta_null,
        }
        for name, raw in values.items():
            if isinstance(raw, (bool, np.bool_)):
                raise ValueError("%s must be finite" % name)
            value = float(raw)
            if not math.isfinite(value):
                raise ValueError("%s must be finite" % name)
            setattr(self, name, value)
        if (self.r_min_m <= 0.0 or self.r_max_m - self.r_min_m <= 2*self.barrier_epsilon_m
                or self.r_act_m - self.r_min_m <= self.barrier_epsilon_m or self.gain_nm < 0.0
                or self.repulsive_gain < 0.0 or self.tau_null_s <= 0.0
                or self.max_null_rms_n <= 0.0 or self.barrier_epsilon_m <= 0.0
                or not 0.0 < self.max_filter_dt_s <= .10 or self.zeta_null != 1.0):
            raise ValueError("invalid potential avoidance bounds or gains")
        _, singular, vh = np.linalg.svd(self.P, full_matrices=True)
        if tolerance is None:
            tolerance = max(self.P.shape) * np.finfo(float).eps * singular[0]
        rank = int(np.sum(singular > tolerance))
        self.N = vh[rank:, :].T.copy(order="F")
        if self.N.shape[1] == 0:
            raise ValueError("allocation_matrix has an empty null space")
        self.projector = self.N @ self.N.T
        self.reset()

    def reset(self):
        self.force = np.zeros(3 * self.vehicle_count)
        self.rate = np.zeros(3 * self.vehicle_count)
        self.acceleration = np.zeros_like(self.rate)
        self.last_tick = None
        self.initialized = False
        self.last_target = np.zeros(3 * self.vehicle_count)
        self.last_energy = 0.0
        self.last_pair_distances = np.full(
            self.vehicle_count * (self.vehicle_count - 1) // 2, np.nan)
        self.last_raw_world = np.zeros((3, self.vehicle_count))
        self.last_raw_body = np.zeros(3 * self.vehicle_count)

    @staticmethod
    def _soft_saturate(force, maximum):
        blocks = np.asarray(force, dtype=float).reshape(-1, 3)
        rms = math.sqrt(float(np.mean(np.sum(blocks * blocks, axis=1))))
        if rms <= 1.e-12:
            return force.copy(), 0.0
        scale = maximum * math.tanh(rms / maximum) / rms
        return force * scale, rms

    def target(self, vehicle_positions, payload_rotation, record=True):
        positions = np.asarray(vehicle_positions, dtype=float)
        if (positions.shape != (self.vehicle_count, 3)
                or not np.all(np.isfinite(positions))):
            raise ValueError("vehicle_positions must be a finite N by 3 array")
        rotation = np.asarray(payload_rotation, dtype=float).reshape(3, 3)
        if not np.all(np.isfinite(rotation)):
            raise ValueError("payload_rotation must be finite")
        raw_world = np.zeros((3, self.vehicle_count))
        energy = 0.0
        distances = []
        eps = self.barrier_epsilon_m
        span = max(self.r_max_m - self.r_min_m, 2.0 * eps)
        for i in range(self.vehicle_count):
            for j in range(i + 1, self.vehicle_count):
                difference = positions[i] - positions[j]
                distance = float(np.linalg.norm(difference))
                distances.append(distance)
                if distance < 1.e-9:
                    direction = np.array([1.0, 0.0, 0.0])
                    effective_distance = 1.e-9
                else:
                    direction = difference / distance
                    effective_distance = distance
                if self.mode == "potential_ch7":
                    low = max(effective_distance - self.r_min_m, eps)
                    high = max(self.r_max_m - effective_distance, eps)
                    potential = max(0.0, math.log(span * span / (4.0 * low * high)))
                    derivative = (2.0 * effective_distance
                                  - (self.r_min_m + self.r_max_m)) / (low * high)
                    pair_force = -self.gain_nm * derivative * direction
                    energy += self.gain_nm * potential
                elif self.mode == "potential_repulsive":
                    if effective_distance < self.r_act_m:
                        low = max(effective_distance - self.r_min_m, eps)
                        inverse_delta = max(
                            1.0 / low - 1.0 / (self.r_act_m - self.r_min_m), 0.0)
                        pair_force = (self.repulsive_gain * inverse_delta**2 / low**2
                                      * direction)
                        energy += self.repulsive_gain * inverse_delta**3 / 3.0
                    else:
                        pair_force = np.zeros(3)
                else:
                    pair_force = np.zeros(3)
                raw_world[:, i] += pair_force
                raw_world[:, j] -= pair_force

        raw_body = (rotation.T @ raw_world).reshape(-1, order="F")
        projected = self.projector @ raw_body
        saturated, _ = self._soft_saturate(projected, self.max_null_rms_n)
        # A second projection removes numerical SVD roundoff before the filter.
        saturated = self.projector @ saturated
        if not record:
            return saturated
        self.last_target = saturated.copy()
        self.last_energy = float(energy)
        self.last_pair_distances = np.asarray(distances, dtype=float)
        self.last_raw_world = raw_world.copy()
        self.last_raw_body = raw_body.copy()
        return saturated.copy()

    def equilibrium(self, allocated, initial_bias, rotation, attachments, lengths):
        """Solve the cable geometry / potential fixed point off the control loop."""
        offsets = rotation @ attachments

        def residual(bias):
            mu = rotation @ (allocated + bias).reshape(-1, 3).T
            norms = np.linalg.norm(mu, axis=0)
            if np.min(norms) < 1.e-12:
                raise ValueError("zero cable tension at potential equilibrium")
            q = -mu / norms
            positions = (offsets - q * lengths).T
            return self.target(positions, rotation, record=False) - bias, q

        bias = self.projector @ initial_bias
        for iteration in range(60):
            error, q = residual(bias)
            norm = np.linalg.norm(error, np.inf)
            if norm < 1.e-9:
                return q, bias, norm
            # A steep single-sided barrier can make fixed relaxation
            # oscillate. Accelerate only stalled solves in the 3-D kernel.
            if iteration >= 10:
                h = 1.e-7
                jac = np.column_stack([
                    (residual(bias + h*n)[0] - residual(bias - h*n)[0]) / (2*h)
                    for n in self.N.T])
                direction = self.N @ np.linalg.lstsq(jac, -error, rcond=None)[0]
                for scale in (1., .5, .25, .125, .0625, .03125, .015625):
                    trial = bias + scale * direction
                    if np.linalg.norm(residual(trial)[0]) < np.linalg.norm(error):
                        bias = trial
                        break
                else:
                    bias += .30 * error
            else:
                bias += .30 * error
        error, q = residual(bias)
        norm = np.linalg.norm(error, np.inf)
        if norm >= 1.e-7:
            raise ValueError("potential equilibrium did not converge (%.3g N)" % norm)
        return q, bias, norm

    def update(self, target, dt, reused=False, tick=None):
        if reused or (tick is not None and self.last_tick == tick):
            return self.snapshot()
        try:
            step = float(dt)
        except (TypeError, ValueError, OverflowError):
            return self.snapshot()
        if not math.isfinite(step) or step <= 1.e-6:
            return self.snapshot()
        target = self.projector @ _finite_vector(target, self.P.shape[1], "null-space target")
        self.last_tick = tick
        self.last_target = target.copy()
        if not self.initialized:
            self.force = target.copy()
            self.initialized = True
            return self.snapshot()
        step = min(step, self.max_filter_dt_s)
        omega = 1.0 / self.tau_null_s
        alpha = omega * step
        decay = math.exp(-alpha)
        error = self.force - target
        next_force = target + decay * ((1.0 + alpha) * error + step * self.rate)
        next_rate = decay * (-omega * omega * step * error
                             + (1.0 - alpha) * self.rate)
        self.force = self.projector @ next_force
        self.rate = self.projector @ next_rate
        self.acceleration = self.projector @ (
            omega**2 * (target - self.force) - 2.0 * omega * self.rate)
        return self.snapshot()

    def snapshot(self):
        blocks = self.force.reshape(-1, 3)
        rate_blocks = self.rate.reshape(-1, 3)
        target_blocks = self.last_target.reshape(-1, 3)
        return {
            "null_space_mode_active": self.mode,
            "null_space_force_body": self.force.copy(),
            "null_space_rate_body": self.rate.copy(),
            "null_space_acceleration_body": self.acceleration.copy(),
            "null_space_target_force_body": self.last_target.copy(),
            "null_space_target_rms_n": math.sqrt(float(np.mean(
                np.sum(target_blocks * target_blocks, axis=1)))),
            "null_space_applied_rms_n": math.sqrt(float(np.mean(
                np.sum(blocks * blocks, axis=1)))),
            "null_space_rate_rms_nps": math.sqrt(float(np.mean(
                np.sum(rate_blocks * rate_blocks, axis=1)))),
            "null_space_wrench_residual_inf": float(np.max(np.abs(self.P @ self.force))),
            "potential_energy_total": self.last_energy,
            "inter_uav_distances_m": self.last_pair_distances.copy(),
            "potential_pair_force_world": self.last_raw_world.copy(),
            "potential_pair_force_body": self.last_raw_body.copy(),
        }


def independent_repulsion_acceleration(position, peer_positions, enabled,
                                       flight_phase, r_min_m=.20,
                                       r_act_m=.34, gain=1.e-3,
                                       max_accel_mps2=1.2,
                                       barrier_epsilon_m=.005):
    """Single-sided C2 repulsion for airborne, cable-slack vehicle phases."""
    zero = np.zeros(3)
    allowed = ("takeoff", "height_correction", "takeup", "landing",
               "landing_settle")
    if not enabled or flight_phase not in allowed or peer_positions is None:
        return zero, False, 0.0
    try:
        own = _finite_vector(position, 3, "position")
        peers = np.asarray(peer_positions, dtype=float)
        if peers.ndim != 2 or peers.shape[1] != 3 or not np.all(np.isfinite(peers)):
            return zero, False, 0.0
        r_min, r_act = float(r_min_m), float(r_act_m)
        gamma, maximum, eps = (float(gain), float(max_accel_mps2),
                               float(barrier_epsilon_m))
        if not (0.0 < r_min < r_act and gamma >= 0.0 and maximum > 0.0 and eps > 0.0):
            return zero, False, 0.0
    except (TypeError, ValueError, OverflowError):
        return zero, False, 0.0
    raw = np.zeros(3)
    active = False
    for peer in peers:
        difference = own - peer
        distance = float(np.linalg.norm(difference))
        if distance >= r_act or distance <= 1.e-6:
            continue
        active = True
        direction = difference / distance
        delta = max(distance - r_min, eps)
        tau = max(1.0 / delta - 1.0 / (r_act - r_min), 0.0)
        raw += gamma * tau * tau / (delta * delta) * direction
    norm = float(np.linalg.norm(raw))
    if norm <= 1.e-12:
        return zero, False, norm
    acceleration = raw * (maximum * math.tanh(norm / maximum) / norm)
    return acceleration, active, norm
