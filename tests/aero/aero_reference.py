#!/usr/bin/env python3
"""Analytical 6-DoF aerodynamic, propulsion, and actuator reference calculator
for AdvancedLiftDrag and AdvancedLiftDragPropwashPlugin.

Reads aerodynamic parameters and rigid-body inertial properties directly from
SDF files and computes exact forces, torques, linear/angular accelerations in
both world (ENU) and body (FRD) frames.

Matches the C++17 core libraries in `src/aero/`:
  - `FixedWingAero.cc` (freestream baseline + delta-load slipstream)
  - `ControlSurface.cc` (stall attenuation, quadratic drag, dcd_local >= dCD_quad)
  - `Slipstream.cc` (Rankine-Froude momentum, Stone k_d, swirl, wake_alignment)
  - `PropulsionRotorModel.cc` (voltage scaling, expo, delay, slew, asymmetric lag,
    pitch_speed axial inflow decay, steady + inertial reaction torque, H-force)
  - `ActuatorDynamics.cc` (delay, deadband, max_rate, first-order lag, travel limits,
    cmd_timeout)
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

DEG2RAD = math.pi / 180.0
RAD2DEG = 180.0 / math.pi
MIN_SPEED_EPS = 1.0e-9


# ---------------------------------------------------------------------------
# Actuator Dynamics (exact match to src/aero/ActuatorDynamics.cc)
# ---------------------------------------------------------------------------

@dataclass
class ActuatorConfig:
    init_angle: float = 0.0
    min_angle: float = -math.pi
    max_angle: float = math.pi
    delay: float = 0.0
    time_constant: float = 0.0
    max_rate: float = 0.0
    deadband: float = 0.0
    cmd_timeout: float = 0.0
    timeout_return_to_init: bool = True


@dataclass
class ActuatorState:
    has_cmd: bool = False
    last_cmd_time_s: float = 0.0
    active_cmd: float = 0.0
    cmd_delayed: float = 0.0
    slewed_angle: float = 0.0
    actual_angle: float = 0.0
    delay_queue: Deque[Tuple[float, float]] = field(default_factory=deque)

    def reset(self, init_angle: float = 0.0) -> None:
        self.has_cmd = False
        self.last_cmd_time_s = 0.0
        self.active_cmd = init_angle
        self.cmd_delayed = init_angle
        self.slewed_angle = init_angle
        self.actual_angle = init_angle
        self.delay_queue.clear()


@dataclass
class ActuatorOutput:
    cmd_effective: float = 0.0
    cmd_delayed: float = 0.0
    slewed_angle: float = 0.0
    actual_angle: float = 0.0
    cmd_timed_out: bool = False


def step_actuator(
    cfg: ActuatorConfig,
    state: ActuatorState,
    cmd_rad: float,
    has_new_cmd: bool,
    sim_time_s: float,
    dt_s: float,
) -> ActuatorOutput:
    """Advance ActuatorDynamics by one simulation step (matches C++ ActuatorDynamics::Step)."""
    out = ActuatorOutput()
    min_a = min(cfg.min_angle, cfg.max_angle)
    max_a = max(cfg.min_angle, cfg.max_angle)
    init_clamped = min(max(cfg.init_angle, min_a), max_a)

    if dt_s <= 0.0:
        out.cmd_effective = state.active_cmd if state.has_cmd else init_clamped
        if (
            state.has_cmd
            and cfg.cmd_timeout > 0.0
            and (sim_time_s - state.last_cmd_time_s) > cfg.cmd_timeout
        ):
            out.cmd_timed_out = True
            if cfg.timeout_return_to_init:
                out.cmd_effective = init_clamped
        out.cmd_delayed = state.cmd_delayed
        out.slewed_angle = state.slewed_angle
        out.actual_angle = state.actual_angle
        return out

    if has_new_cmd:
        state.has_cmd = True
        state.last_cmd_time_s = sim_time_s
        state.active_cmd = cmd_rad

    cmd_eff = init_clamped
    if state.has_cmd:
        if (
            cfg.cmd_timeout > 0.0
            and (sim_time_s - state.last_cmd_time_s) > cfg.cmd_timeout
        ):
            out.cmd_timed_out = True
            cmd_eff = init_clamped if cfg.timeout_return_to_init else state.active_cmd
        else:
            cmd_eff = state.active_cmd

    cmd_eff = min(max(cmd_eff, min_a), max_a)
    out.cmd_effective = cmd_eff

    # Stage 1: Pure transport delay
    if cfg.delay > 0.0:
        state.delay_queue.append((sim_time_s, cmd_eff))
        release_time = sim_time_s - cfg.delay + 1e-12
        while state.delay_queue and state.delay_queue[0][0] <= release_time:
            state.cmd_delayed = state.delay_queue[0][1]
            state.delay_queue.popleft()
    else:
        state.delay_queue.clear()
        state.cmd_delayed = cmd_eff

    # Stage 2: Deadband + slew-rate saturation
    target = state.cmd_delayed
    if cfg.deadband > 0.0 and abs(target - state.slewed_angle) <= cfg.deadband:
        target = state.slewed_angle

    if cfg.max_rate > 0.0:
        max_step = cfg.max_rate * dt_s
        step = min(max(target - state.slewed_angle, -max_step), max_step)
        state.slewed_angle += step
    else:
        state.slewed_angle = target
    state.slewed_angle = min(max(state.slewed_angle, min_a), max_a)

    # Stage 3: Exact discrete first-order lag
    next_angle = state.slewed_angle
    if cfg.time_constant > 0.0:
        alpha = 1.0 - math.exp(-dt_s / cfg.time_constant)
        next_angle = state.actual_angle + alpha * (state.slewed_angle - state.actual_angle)

    # Stage 4: Travel limits
    state.actual_angle = min(max(next_angle, min_a), max_a)

    out.cmd_delayed = state.cmd_delayed
    out.slewed_angle = state.slewed_angle
    out.actual_angle = state.actual_angle
    return out


# ---------------------------------------------------------------------------
# Propulsion Rotor Model (exact match to src/aero/PropulsionRotorModel.cc)
# ---------------------------------------------------------------------------

@dataclass
class PropulsionConfig:
    max_thrust: float = 0.0
    max_rpm: float = 0.0
    thrust_expo: float = 0.0
    slew_max: float = 0.0
    delay: float = 0.0
    time_constant_up: float = 0.0
    time_constant_down: float = 0.0
    turning_direction: float = 1.0  # +1 ccw, -1 cw (RH about +axis)
    torque_ratio: float = 0.0
    rotor_inertia: float = 0.0
    pitch_speed: float = 0.0
    momentum_drag_coeff: float = 0.0
    prop_radius: float = 0.0
    nominal_voltage: float = 12.6
    cmd_timeout: float = 0.0
    min_voltage_ratio: float = 0.1


def has_dynamic_propulsion(cfg: PropulsionConfig) -> bool:
    """Return True if any stateful/dynamic propulsion parameter is enabled."""
    return any(
        val > 0.0
        for val in (
            cfg.delay,
            cfg.time_constant_up,
            cfg.time_constant_down,
            cfg.slew_max,
            cfg.cmd_timeout,
            cfg.rotor_inertia,
        )
    )


@dataclass
class PropulsionState:
    has_cmd: bool = False
    last_cmd_time_s: float = 0.0
    active_cmd: float = 0.0
    u_delayed: float = 0.0
    u_slewed: float = 0.0
    thrust_static: float = 0.0
    omega: float = 0.0
    omega_dot: float = 0.0
    delay_queue: Deque[Tuple[float, float]] = field(default_factory=deque)

    def reset(self) -> None:
        self.has_cmd = False
        self.last_cmd_time_s = 0.0
        self.active_cmd = 0.0
        self.u_delayed = 0.0
        self.u_slewed = 0.0
        self.thrust_static = 0.0
        self.omega = 0.0
        self.omega_dot = 0.0
        self.delay_queue.clear()


@dataclass
class PropulsionOutput:
    voltage_ratio: float = 0.0
    cmd_timed_out: bool = False
    u_delayed: float = 0.0
    u_slewed: float = 0.0
    thrust_static: float = 0.0
    omega: float = 0.0
    omega_dot: float = 0.0
    axial_inflow: float = 0.0
    v_pitch_eff: float = 0.0
    effective_thrust: float = 0.0
    force_h_frd: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    force_prop_frd: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    torque_prop_frd: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    wrench_force_cp_frd: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    wrench_torque_cp_frd: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))


def step_propulsion(
    cfg: PropulsionConfig,
    state: PropulsionState,
    cmd_throttle: float,
    has_new_cmd: bool,
    battery_voltage: float,
    rho: float,
    v_disk_frd: np.ndarray,
    axis_frd: np.ndarray,
    disk_pos_frd: np.ndarray,
    cp_frd: np.ndarray,
    sim_time_s: float,
    dt_s: float,
) -> PropulsionOutput:
    """Advance PropulsionRotorModel by one step (matches C++ PropulsionRotorModel::Step)."""
    out = PropulsionOutput()
    s_v = (
        min(max(battery_voltage / cfg.nominal_voltage, 0.0), 1.25)
        if cfg.nominal_voltage > 1e-6
        else 0.0
    )
    out.voltage_ratio = s_v

    if dt_s > 0.0:
        if has_new_cmd:
            state.has_cmd = True
            state.last_cmd_time_s = sim_time_s
            state.active_cmd = min(max(cmd_throttle, 0.0), 1.0)

        u_in = 0.0
        if state.has_cmd:
            if (
                cfg.cmd_timeout > 0.0
                and (sim_time_s - state.last_cmd_time_s) > cfg.cmd_timeout
            ):
                out.cmd_timed_out = True
                u_in = 0.0
            else:
                u_in = state.active_cmd

        # 1. Pure transport delay
        if cfg.delay > 0.0:
            state.delay_queue.append((sim_time_s, u_in))
            release_time = sim_time_s - cfg.delay + 1e-12
            while state.delay_queue and state.delay_queue[0][0] <= release_time:
                state.u_delayed = state.delay_queue[0][1]
                state.delay_queue.popleft()
        else:
            state.delay_queue.clear()
            state.u_delayed = u_in

        # 2. Throttle slew-rate limiter
        if cfg.slew_max > 0.0:
            max_du = cfg.slew_max * dt_s
            du = min(max(state.u_delayed - state.u_slewed, -max_du), max_du)
            state.u_slewed = min(max(state.u_slewed + du, 0.0), 1.0)
        else:
            state.u_slewed = state.u_delayed

        # 3. Voltage scaling + MOT_THST_EXPO mapping
        t_demand = 0.0
        if s_v >= cfg.min_voltage_ratio and cfg.max_thrust > 0.0:
            u = state.u_slewed
            f_expo = (1.0 - cfg.thrust_expo) * u + cfg.thrust_expo * u * u
            t_demand = max(0.0, cfg.max_thrust * s_v * s_v * f_expo)

        # 4. Asymmetric first-order lag on static thrust
        tau = cfg.time_constant_up if t_demand >= state.thrust_static else cfg.time_constant_down
        if tau > 0.0:
            alpha = 1.0 - math.exp(-dt_s / tau)
            state.thrust_static += alpha * (t_demand - state.thrust_static)
        else:
            state.thrust_static = t_demand
        state.thrust_static = max(0.0, state.thrust_static)

        # 5. Physical rotor angular velocity and acceleration
        omega_max = (2.0 * math.pi / 60.0) * max(0.0, cfg.max_rpm)
        omega_prev = state.omega
        omega_new = (
            omega_max * math.sqrt(max(0.0, state.thrust_static) / cfg.max_thrust)
            if cfg.max_thrust > 1e-9
            else 0.0
        )
        state.omega = omega_new
        state.omega_dot = (omega_new - omega_prev) / dt_s
    else:
        state.omega_dot = 0.0
        if (
            state.has_cmd
            and cfg.cmd_timeout > 0.0
            and (sim_time_s - state.last_cmd_time_s) > cfg.cmd_timeout
        ):
            out.cmd_timed_out = True

    out.u_delayed = state.u_delayed
    out.u_slewed = state.u_slewed
    out.thrust_static = state.thrust_static
    out.omega = state.omega
    out.omega_dot = state.omega_dot

    ax_n = float(np.linalg.norm(axis_frd))
    if ax_n <= 1e-6:
        return out
    axis = np.asarray(axis_frd, dtype=float) / ax_n
    v_disk = np.asarray(v_disk_frd, dtype=float)

    # 6. Axial inflow thrust decay (pitch_speed)
    v_a = float(np.dot(v_disk, axis))
    v_perp = v_disk - v_a * axis
    out.axial_inflow = v_a

    t_eff = state.thrust_static
    if cfg.pitch_speed > 0.0:
        v_pitch = (
            cfg.pitch_speed * math.sqrt(max(0.0, state.thrust_static) / cfg.max_thrust)
            if cfg.max_thrust > 1e-9
            else 0.0
        )
        out.v_pitch_eff = v_pitch
        if state.thrust_static <= 1e-6 or v_pitch <= 1e-3:
            t_eff = 0.0
        else:
            scale = min(max(1.0 - v_a / v_pitch, 0.0), 1.2)
            t_eff = state.thrust_static * scale
    out.effective_thrust = t_eff

    # 7. Steady + inertial reaction torque (RH about +axis)
    tau_mag = cfg.torque_ratio * t_eff + cfg.rotor_inertia * state.omega_dot
    out.torque_prop_frd = (-cfg.turning_direction * tau_mag) * axis

    # 8. In-plane momentum drag (H-force)
    disk_area = math.pi * cfg.prop_radius * cfg.prop_radius
    if cfg.momentum_drag_coeff > 0.0 and rho > 0.0 and disk_area > 0.0 and abs(t_eff) > 0.0:
        coeff = -cfg.momentum_drag_coeff * math.sqrt(rho * disk_area * abs(t_eff))
        out.force_h_frd = coeff * v_perp

    # 9. Combine forces at disk and transfer to unified cp
    out.force_prop_frd = t_eff * axis + out.force_h_frd
    lever = np.asarray(disk_pos_frd, dtype=float) - np.asarray(cp_frd, dtype=float)
    out.wrench_force_cp_frd = out.force_prop_frd.copy()
    out.wrench_torque_cp_frd = np.cross(lever, out.force_prop_frd) + out.torque_prop_frd
    return out


def eval_static_propulsion(
    cfg: PropulsionConfig,
    cmd_throttle: float,
    battery_voltage: float,
    rho: float,
    v_disk_frd: np.ndarray,
    axis_frd: np.ndarray,
    disk_pos_frd: np.ndarray,
    cp_frd: np.ndarray,
    sim_time_s: float = 0.0,
    dt_s: float = 0.001,
) -> PropulsionOutput:
    """Evaluate a stateless single-step builtin propulsion wrench.

    Explicitly rejects dynamic parameters (delay, time_constant_up/down,
    slew_max, cmd_timeout, rotor_inertia) with ValueError so callers must
    advance PropulsionState step-by-step instead of getting a bogus 1-step value.
    """
    if has_dynamic_propulsion(cfg):
        raise ValueError(
            "Static propulsion evaluation is not valid with dynamic parameters "
            f"(delay={cfg.delay}, time_constant_up={cfg.time_constant_up}, "
            f"time_constant_down={cfg.time_constant_down}, slew_max={cfg.slew_max}, "
            f"cmd_timeout={cfg.cmd_timeout}, rotor_inertia={cfg.rotor_inertia}); "
            "advance PropulsionState step-by-step instead."
        )
    return step_propulsion(
        cfg=cfg,
        state=PropulsionState(),
        cmd_throttle=cmd_throttle,
        has_new_cmd=True,
        battery_voltage=battery_voltage,
        rho=rho,
        v_disk_frd=v_disk_frd,
        axis_frd=axis_frd,
        disk_pos_frd=disk_pos_frd,
        cp_frd=cp_frd,
        sim_time_s=sim_time_s,
        dt_s=dt_s,
    )


# ---------------------------------------------------------------------------
# Aerodynamic parameter & state dataclasses
# ---------------------------------------------------------------------------

@dataclass
class ControlSurfaceParams:
    name: str
    direction: float = 1.0
    # Raw SDF derivatives [1/deg]
    CD_ctrl_deg: float = 0.0
    CY_ctrl_deg: float = 0.0
    CL_ctrl_deg: float = 0.0
    Cell_ctrl_deg: float = 0.0
    Cem_ctrl_deg: float = 0.0
    Cen_ctrl_deg: float = 0.0
    # Extended parameters (SI radians)
    CD_ctrl_quad: float = 0.0              # [1/rad^2]
    post_stall_effectiveness: float = 1.0  # [0..1]
    Cen_ctrl_alpha: float = 0.0            # [1/rad^2]
    # Propwash binding
    propeller: str = ""
    propeller_index: int = -1
    propwash_factor: float = 0.0           # [0..1]
    downstream_distance: Optional[float] = -1.0  # [m], <0 or None inherits propeller
    # Optional actuator config
    actuator_mode: str = "joint_follow"
    actuator_cmd_topic: str = ""
    actuator_config: ActuatorConfig = field(default_factory=ActuatorConfig)

    @property
    def CD_ctrl_rad(self) -> float:
        return self.CD_ctrl_deg * RAD2DEG

    @property
    def CY_ctrl_rad(self) -> float:
        return self.CY_ctrl_deg * RAD2DEG

    @property
    def CL_ctrl_rad(self) -> float:
        return self.CL_ctrl_deg * RAD2DEG

    @property
    def Cell_ctrl_rad(self) -> float:
        return self.Cell_ctrl_deg * RAD2DEG

    @property
    def Cem_ctrl_rad(self) -> float:
        return self.Cem_ctrl_deg * RAD2DEG

    @property
    def Cen_ctrl_rad(self) -> float:
        return self.Cen_ctrl_deg * RAD2DEG


@dataclass
class PropellerParams:
    name: str
    mode: str = "external_thrust"
    thrust_topic: str = ""
    cmd_topic: str = ""
    min_thrust: float = 0.0
    max_thrust: float = 1e6
    cmd_timeout: float = 0.0
    motor_constant: float = 0.0
    propeller_diameter: float = 0.0
    position: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    axis: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0]))
    immersed_cp: Optional[np.ndarray] = None
    wing_immersion: float = 0.0
    downstream_distance: float = 0.0
    wake_efficiency: float = 1.0
    turning_direction: str = "ccw"  # "ccw" -> +1, "cw" -> -1 (RH rule about +axis)
    swirl_factor: float = 0.0
    propulsion_config: PropulsionConfig = field(default_factory=PropulsionConfig)

    @property
    def radius(self) -> float:
        return 0.5 * self.propeller_diameter

    @property
    def disk_area(self) -> float:
        r = self.radius
        return math.pi * r * r

    @property
    def dir_sign(self) -> float:
        td = self.turning_direction.strip().lower()
        if td == "cw":
            return -1.0
        return 1.0


@dataclass
class AeroParams:
    CL0: float = 0.0
    CD0: float = 0.0
    Cem0: float = 0.0
    CLa: float = 0.0
    CYa: float = 0.0
    Cella: float = 0.0
    Cema: float = 0.0
    Cena: float = 0.0
    CLb: float = 0.0
    CYb: float = 0.0
    Cellb: float = 0.0
    Cemb: float = 0.0
    Cenb: float = 0.0
    alpha_stall: float = math.pi / 2.0
    Cema_stall: float = 0.0
    cp: np.ndarray = field(default_factory=lambda: np.zeros(3))
    CDp: float = 0.0
    CYp: float = 0.0
    CLp: float = 0.0
    Cellp: float = 0.0
    Cemp: float = 0.0
    Cenp: float = 0.0
    CDq: float = 0.0
    CYq: float = 0.0
    CLq: float = 0.0
    Cellq: float = 0.0
    Cemq: float = 0.0
    Cenq: float = 0.0
    CDr: float = 0.0
    CYr: float = 0.0
    CLr: float = 0.0
    Cellr: float = 0.0
    Cemr: float = 0.0
    Cenr: float = 0.0
    AR: float = 0.0
    mac: float = 0.0
    eff: float = 0.0
    air_density: float = 1.2041
    area: float = 1.0
    forward: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0]))
    upward: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 1.0]))
    M: float = 15.0
    CD_fp_k1: float = -0.224
    CD_fp_k2: float = -0.115
    roll_damping_post_stall: float = 1.0
    full_envelope_mode: bool = False
    Cem_fp: float = -0.25
    nominal_voltage: float = 12.6
    link_name: str = "base_link"
    control_surfaces: List[ControlSurfaceParams] = field(default_factory=list)
    propellers: List[PropellerParams] = field(default_factory=list)


@dataclass
class InertialParams:
    mass: float
    cg_flu: np.ndarray
    inertia_flu: np.ndarray  # 3x3 about CG in link/model frame
    inertia_frd: np.ndarray  # 3x3 about CG in FRD
    cg_frd: Optional[np.ndarray] = None  # CG in FRD (= R_frd_from_link @ cg_flu)


@dataclass
class AeroState:
    pose_quat_wxyz: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0]))
    world_lin_vel: np.ndarray = field(default_factory=lambda: np.zeros(3))
    world_ang_vel: np.ndarray = field(default_factory=lambda: np.zeros(3))
    wind_world: np.ndarray = field(default_factory=lambda: np.zeros(3))
    joint_positions: Dict[str, float] = field(default_factory=dict)
    prop_thrusts: Dict[str, float] = field(default_factory=dict)
    prop_axes_flu_override: Dict[str, np.ndarray] = field(default_factory=dict)
    extra_wrench_cp_frd: Optional[Tuple[np.ndarray, np.ndarray]] = None


@dataclass
class AeroResult:
    force_world: np.ndarray
    torque_cg_world: np.ndarray
    force_frd: np.ndarray
    torque_cg_frd: np.ndarray
    lin_accel_frd: np.ndarray
    ang_accel_frd: np.ndarray
    alpha_rad: float
    beta_rad: float
    speed_in_ld_plane: float
    dyn_pres: float
    sigma: float
    CL: float
    CD: float
    CY: float
    Cell: float
    Cem: float
    Cen: float
    CD_ctrl_quad_total: float
    upstream_nan_triggered: bool = False
    base_force_frd: np.ndarray = field(default_factory=lambda: np.zeros(3))
    ctrl_slip_force_frd: np.ndarray = field(default_factory=lambda: np.zeros(3))
    ctrl_slip_torque_frd: np.ndarray = field(default_factory=lambda: np.zeros(3))
    wing_slip_force_frd: np.ndarray = field(default_factory=lambda: np.zeros(3))
    wing_slip_torque_frd: np.ndarray = field(default_factory=lambda: np.zeros(3))
    prop_diagnostics: Dict[str, Dict[str, float]] = field(default_factory=dict)


# ---------------------------------------------------------------------------
# Math / rotation utilities
# ---------------------------------------------------------------------------

def quat_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Return unit quaternion [w, x, y, z] matching gz::math::Quaterniond(r,p,y)."""
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    q = np.array([w, x, y, z], dtype=float)
    return q / np.linalg.norm(q)


def rot_matrix_from_quat(q_wxyz: Sequence[float]) -> np.ndarray:
    """Return 3x3 rotation matrix R (world_from_body) for quaternion [w, x, y, z]."""
    w, x, y, z = [float(v) for v in q_wxyz]
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n > 0.0:
        w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


def frd_rotation_from_link(
    forward: Sequence[float],
    upward: Sequence[float],
) -> np.ndarray:
    """Build exact orthonormal 3x3 rotation matrix `R_frd_from_link` from SDF
    `<forward>` and `<upward>` vectors, matching `AdvancedLiftDragPropwashSdf.cc`:
      bx = normalize(forward)
      bz_raw = -normalize(upward)
      by = normalize(cross(bz_raw, bx))
      bz = cross(bx, by)
      R_frd_from_link = vstack([bx, by, bz])
    """
    fwd = np.asarray(forward, dtype=float)
    fwd_n = float(np.linalg.norm(fwd))
    if fwd_n < MIN_SPEED_EPS:
        raise ValueError("forward vector length is zero")
    bx = fwd / fwd_n

    upw = np.asarray(upward, dtype=float)
    upw_n = float(np.linalg.norm(upw))
    if upw_n < MIN_SPEED_EPS:
        raise ValueError("upward vector length is zero")
    bz_raw = -(upw / upw_n)

    by = np.cross(bz_raw, bx)
    by_n = float(np.linalg.norm(by))
    if by_n < MIN_SPEED_EPS:
        raise ValueError("forward and upward vectors are collinear")
    by = by / by_n
    bz = np.cross(bx, by)
    return np.vstack([bx, by, bz])


def wind_from_airspeed_alpha_beta(
    v_inf: float,
    alpha_deg: float = 0.0,
    beta_deg: float = 0.0,
) -> np.ndarray:
    """Return world ENU wind velocity for a zero-attitude (R=I, FLU) body so that
    air_velocity = -wind produces exact (speedInLDPlane, alpha, beta)."""
    if v_inf == 0.0:
        return np.zeros(3, dtype=float)
    a = alpha_deg * DEG2RAD
    b = beta_deg * DEG2RAD
    cos_a = 1.0 if alpha_deg == 0.0 else math.cos(a)
    sin_a = 0.0 if alpha_deg == 0.0 else math.sin(a)
    cos_b = 1.0 if beta_deg == 0.0 else math.cos(b)
    sin_b = 0.0 if beta_deg == 0.0 else math.sin(b)

    vx_frd = v_inf * cos_a * cos_b
    vy_frd = v_inf * sin_b
    vz_frd = v_inf * sin_a * cos_b
    return np.array([-vx_frd, vy_frd, vz_frd], dtype=float)


def _parse_vec3(text: str) -> np.ndarray:
    parts = [float(x) for x in text.strip().split()]
    if len(parts) < 3:
        raise ValueError(f"Expected 3 floats, got: {text!r}")
    return np.array(parts[:3], dtype=float)


def _parse_pose6(elem: Optional[ET.Element]) -> Tuple[np.ndarray, np.ndarray]:
    if elem is None:
        return np.zeros(3, dtype=float), np.eye(3, dtype=float)
    rot_fmt = elem.attrib.get("rotation_format", "").strip().lower()
    if rot_fmt and rot_fmt != "euler_rpy":
        raise ValueError(f"Unsupported SDF <pose> rotation_format={rot_fmt!r}")
    if not elem.text or not elem.text.strip():
        return np.zeros(3, dtype=float), np.eye(3, dtype=float)
    vals = [float(x) for x in elem.text.strip().split()]
    while len(vals) < 6:
        vals.append(0.0)
    pos = np.array(vals[:3], dtype=float)
    r, p, y = vals[3], vals[4], vals[5]
    if elem.attrib.get("degrees", "").lower() in ("true", "1"):
        r, p, y = r * DEG2RAD, p * DEG2RAD, y * DEG2RAD
    rot = rot_matrix_from_quat(quat_from_rpy(r, p, y))
    return pos, rot


def _get_float(elem: ET.Element, tag: str, default: float) -> float:
    child = elem.find(tag)
    if child is None or child.text is None or not child.text.strip():
        return default
    return float(child.text.strip())


def _get_bool(elem: ET.Element, tag: str, default: bool) -> bool:
    child = elem.find(tag)
    if child is None or child.text is None or not child.text.strip():
        return default
    return child.text.strip().lower() in ("true", "1", "yes")


def _get_str(elem: ET.Element, tag: str, default: str = "") -> str:
    child = elem.find(tag)
    if child is None or child.text is None:
        return default
    return child.text.strip()


def _get_vec3(elem: ET.Element, tag: str, default: np.ndarray) -> np.ndarray:
    child = elem.find(tag)
    if child is None or child.text is None or not child.text.strip():
        return default.copy()
    return _parse_vec3(child.text)


# ---------------------------------------------------------------------------
# SDF loaders
# ---------------------------------------------------------------------------

def _to_xml_root(sdf_source: Union[str, Path, ET.Element]) -> ET.Element:
    if isinstance(sdf_source, ET.Element):
        return sdf_source
    if isinstance(sdf_source, Path) or (isinstance(sdf_source, str) and not sdf_source.lstrip().startswith("<")):
        return ET.parse(str(sdf_source)).getroot()
    return ET.fromstring(sdf_source)


def load_aero_params_from_sdf(sdf_source: Union[str, Path, ET.Element]) -> AeroParams:
    """Parse AdvancedLiftDrag or AdvancedLiftDragPropwash plugin parameters from SDF."""
    root = _to_xml_root(sdf_source)
    plugin_elem = None
    for p in root.iter("plugin"):
        fname = p.attrib.get("filename", "")
        pname = p.attrib.get("name", "")
        if (
            "advanced-lift-drag" in fname
            or "AdvancedLiftDrag" in fname
            or "AdvancedLiftDrag" in pname
        ):
            plugin_elem = p
            break
    if plugin_elem is None:
        raise ValueError("No AdvancedLiftDrag / AdvancedLiftDragPropwash plugin found in SDF")

    fwd = _get_vec3(plugin_elem, "forward", np.array([1.0, 0.0, 0.0]))
    fwd_n = float(np.linalg.norm(fwd))
    if fwd_n < MIN_SPEED_EPS:
        raise ValueError("AdvancedLiftDragPropwash: <forward> vector length is zero.")
    fwd = fwd / fwd_n
    upw = _get_vec3(plugin_elem, "upward", np.array([0.0, 0.0, 1.0]))
    upw_n = float(np.linalg.norm(upw))
    if upw_n < MIN_SPEED_EPS:
        raise ValueError("AdvancedLiftDragPropwash: <upward> vector length is zero.")
    upw = upw / upw_n
    # Validate non-collinearity (matches AdvancedLiftDragPropwashSdf.cc)
    frd_rotation_from_link(fwd, upw)

    batt_elem = plugin_elem.find("battery")
    nom_v = _get_float(batt_elem, "nominal_voltage", 12.6) if batt_elem is not None else 12.6

    params = AeroParams(
        CL0=_get_float(plugin_elem, "CL0", 0.0),
        CD0=_get_float(plugin_elem, "CD0", 0.0),
        Cem0=_get_float(plugin_elem, "Cem0", 0.0),
        CLa=_get_float(plugin_elem, "CLa", 0.0),
        CYa=_get_float(plugin_elem, "CYa", 0.0),
        Cella=_get_float(plugin_elem, "Cella", 0.0),
        Cema=_get_float(plugin_elem, "Cema", 0.0),
        Cena=_get_float(plugin_elem, "Cena", 0.0),
        CLb=_get_float(plugin_elem, "CLb", 0.0),
        CYb=_get_float(plugin_elem, "CYb", 0.0),
        Cellb=_get_float(plugin_elem, "Cellb", 0.0),
        Cemb=_get_float(plugin_elem, "Cemb", 0.0),
        Cenb=_get_float(plugin_elem, "Cenb", 0.0),
        alpha_stall=_get_float(plugin_elem, "alpha_stall", math.pi / 2.0),
        Cema_stall=_get_float(plugin_elem, "Cema_stall", 0.0),
        cp=_get_vec3(plugin_elem, "cp", np.zeros(3)),
        CDp=_get_float(plugin_elem, "CDp", 0.0),
        CYp=_get_float(plugin_elem, "CYp", 0.0),
        CLp=_get_float(plugin_elem, "CLp", 0.0),
        Cellp=_get_float(plugin_elem, "Cellp", 0.0),
        Cemp=_get_float(plugin_elem, "Cemp", 0.0),
        Cenp=_get_float(plugin_elem, "Cenp", 0.0),
        CDq=_get_float(plugin_elem, "CDq", 0.0),
        CYq=_get_float(plugin_elem, "CYq", 0.0),
        CLq=_get_float(plugin_elem, "CLq", 0.0),
        Cellq=_get_float(plugin_elem, "Cellq", 0.0),
        Cemq=_get_float(plugin_elem, "Cemq", 0.0),
        Cenq=_get_float(plugin_elem, "Cenq", 0.0),
        CDr=_get_float(plugin_elem, "CDr", 0.0),
        CYr=_get_float(plugin_elem, "CYr", 0.0),
        CLr=_get_float(plugin_elem, "CLr", 0.0),
        Cellr=_get_float(plugin_elem, "Cellr", 0.0),
        Cemr=_get_float(plugin_elem, "Cemr", 0.0),
        Cenr=_get_float(plugin_elem, "Cenr", 0.0),
        AR=_get_float(plugin_elem, "AR", 0.0),
        mac=_get_float(plugin_elem, "mac", 0.0),
        eff=_get_float(plugin_elem, "eff", 0.0),
        air_density=_get_float(plugin_elem, "air_density", 1.2041),
        area=_get_float(plugin_elem, "area", 1.0),
        forward=fwd,
        upward=upw,
        M=_get_float(plugin_elem, "M", 15.0),
        roll_damping_post_stall=_get_float(plugin_elem, "roll_damping_post_stall", 1.0),
        full_envelope_mode=_get_bool(plugin_elem, "full_envelope_mode", False),
        Cem_fp=_get_float(plugin_elem, "Cem_fp", -0.25),
        nominal_voltage=nom_v,
        link_name=_get_str(plugin_elem, "link_name", "base_link"),
    )

    # Parse <propeller> elements BEFORE <control_surface> (matches Sdf.cc#L731-735)
    # so control surfaces can validate <propeller> references and auto-bind single prop.
    prop_name_to_idx: Dict[str, int] = {}
    for prop_idx, pe in enumerate(plugin_elem.findall("propeller")):
        pname = _get_str(pe, "name", f"prop_{prop_idx}")
        if not pname:
            pname = f"prop_{prop_idx}"
        if pname in prop_name_to_idx:
            raise ValueError(
                f"Duplicate <propeller><name> [{pname}] in AdvancedLiftDragPropwash."
            )

        mode_str = _get_str(pe, "mode", "external_thrust").lower()
        if mode_str not in ("external_thrust", "joint_velocity", "builtin"):
            raise ValueError(
                f"Propeller [{pname}] unsupported <mode> [{mode_str}]; "
                "expected external_thrust, joint_velocity, or builtin."
            )

        min_thrust = _get_float(pe, "min_thrust", 0.0)
        max_thrust_rt = _get_float(pe, "max_thrust", 1e6)
        if min_thrust > max_thrust_rt:
            raise ValueError(
                f"Propeller [{pname}] has inverted thrust bounds: "
                f"<min_thrust> ({min_thrust}) > <max_thrust> ({max_thrust_rt})."
            )
        cmd_timeout = _get_float(pe, "cmd_timeout", 0.0)
        motor_constant = _get_float(pe, "motor_constant", 0.0)

        diam = _get_float(pe, "propeller_diameter", 0.0)
        axis = _get_vec3(pe, "axis", fwd)
        an = float(np.linalg.norm(axis))
        if an < MIN_SPEED_EPS:
            axis = fwd.copy()
        else:
            axis = axis / an

        icp_elem = pe.find("immersed_cp")
        icp = (
            _parse_vec3(icp_elem.text)
            if (icp_elem is not None and icp_elem.text and icp_elem.text.strip())
            else None
        )

        tdir = _get_str(pe, "turning_direction", "ccw").lower()
        if tdir == "cw":
            dir_sign = -1.0
        elif tdir == "ccw":
            dir_sign = 1.0
        else:
            raise ValueError(
                f"Propeller [{pname}] invalid <turning_direction> [{tdir}]; "
                "expected ccw or cw."
            )

        pcfg = PropulsionConfig(
            max_thrust=_get_float(pe, "max_thrust", 0.0),
            max_rpm=_get_float(pe, "max_rpm", 0.0),
            thrust_expo=_get_float(pe, "thrust_expo", 0.0),
            slew_max=_get_float(pe, "slew_max", 0.0),
            delay=_get_float(pe, "delay", 0.0),
            time_constant_up=_get_float(pe, "time_constant_up", 0.0),
            time_constant_down=_get_float(pe, "time_constant_down", 0.0),
            turning_direction=dir_sign,
            torque_ratio=_get_float(pe, "torque_ratio", 0.0),
            rotor_inertia=_get_float(pe, "rotor_inertia", 0.0),
            pitch_speed=_get_float(pe, "pitch_speed", 0.0),
            momentum_drag_coeff=_get_float(pe, "momentum_drag_coeff", 0.0),
            prop_radius=0.5 * diam,
            nominal_voltage=_get_float(pe, "nominal_voltage", nom_v),
            cmd_timeout=cmd_timeout,
            min_voltage_ratio=_get_float(pe, "min_voltage_ratio", 0.1),
        )
        prop_name_to_idx[pname] = len(params.propellers)
        params.propellers.append(
            PropellerParams(
                name=pname,
                mode=mode_str,
                thrust_topic=_get_str(pe, "thrust_topic", ""),
                cmd_topic=_get_str(pe, "cmd_topic", ""),
                min_thrust=min_thrust,
                max_thrust=max_thrust_rt,
                cmd_timeout=cmd_timeout,
                motor_constant=motor_constant,
                propeller_diameter=diam,
                position=_get_vec3(pe, "position", np.zeros(3)),
                axis=axis,
                immersed_cp=icp,
                wing_immersion=_get_float(pe, "wing_immersion", 0.0),
                downstream_distance=_get_float(pe, "downstream_distance", 0.0),
                wake_efficiency=_get_float(pe, "wake_efficiency", 1.0),
                turning_direction=tdir,
                swirl_factor=_get_float(pe, "swirl_factor", 0.0),
                propulsion_config=pcfg,
            )
        )

    for surf_idx, cs in enumerate(plugin_elem.findall("control_surface")):
        ctrl_name = _get_str(cs, "name", f"ctrl_{surf_idx}")
        if not ctrl_name:
            ctrl_name = f"ctrl_{surf_idx}"
        xd_val = _get_float(cs, "downstream_distance", -1.0)
        act_elem = cs.find("actuator")
        act_mode = "joint_follow"
        act_topic = ""
        act_cfg = ActuatorConfig()
        if act_elem is not None:
            act_mode = _get_str(act_elem, "mode", "joint_follow").lower()
            if act_mode not in ("joint_follow", "builtin_actuator"):
                raise ValueError(
                    f"Control surface [{ctrl_name}] unsupported actuator <mode> "
                    f"[{act_mode}]; expected joint_follow or builtin_actuator."
                )
            act_topic = _get_str(act_elem, "cmd_topic", "")
            min_ang = _get_float(act_elem, "min_angle", -math.pi)
            max_ang = _get_float(act_elem, "max_angle", math.pi)
            if min_ang > max_ang:
                raise ValueError(
                    f"Control surface [{ctrl_name}] has inverted actuator angle bounds: "
                    f"<min_angle> ({min_ang}) > <max_angle> ({max_ang})."
                )
            act_cfg = ActuatorConfig(
                init_angle=_get_float(act_elem, "init_angle", 0.0),
                min_angle=min_ang,
                max_angle=max_ang,
                delay=_get_float(act_elem, "delay", 0.0),
                time_constant=_get_float(act_elem, "time_constant", 0.0),
                max_rate=_get_float(act_elem, "max_rate", 0.0),
                deadband=_get_float(act_elem, "deadband", 0.0),
                cmd_timeout=_get_float(act_elem, "cmd_timeout", 0.0),
                timeout_return_to_init=_get_bool(act_elem, "timeout_return_to_init", True),
            )

        propwash_factor = _get_float(cs, "propwash_factor", 0.0)
        prop_name = _get_str(cs, "propeller", "")
        prop_index = -1
        if prop_name:
            if prop_name not in prop_name_to_idx:
                raise ValueError(
                    f"Control surface [{ctrl_name}] references unknown <propeller> "
                    f"[{prop_name}]."
                )
            prop_index = prop_name_to_idx[prop_name]
        elif propwash_factor > 0.0:
            if len(params.propellers) == 1:
                prop_index = 0
                prop_name = params.propellers[0].name
            else:
                raise ValueError(
                    f"Control surface [{ctrl_name}] sets <propwash_factor> > 0 without "
                    f"<propeller>, which is invalid when {len(params.propellers)} "
                    "propellers are configured."
                )

        params.control_surfaces.append(
            ControlSurfaceParams(
                name=ctrl_name,
                direction=_get_float(cs, "direction", 1.0),
                CD_ctrl_deg=_get_float(cs, "CD_ctrl", 0.0),
                CY_ctrl_deg=_get_float(cs, "CY_ctrl", 0.0),
                CL_ctrl_deg=_get_float(cs, "CL_ctrl", 0.0),
                Cell_ctrl_deg=_get_float(cs, "Cell_ctrl", 0.0),
                Cem_ctrl_deg=_get_float(cs, "Cem_ctrl", 0.0),
                Cen_ctrl_deg=_get_float(cs, "Cen_ctrl", 0.0),
                CD_ctrl_quad=_get_float(cs, "CD_ctrl_quad", 0.0),
                post_stall_effectiveness=_get_float(cs, "post_stall_effectiveness", 1.0),
                Cen_ctrl_alpha=_get_float(cs, "Cen_ctrl_alpha", 0.0),
                propeller=prop_name,
                propeller_index=prop_index,
                propwash_factor=propwash_factor,
                downstream_distance=xd_val,
                actuator_mode=act_mode,
                actuator_cmd_topic=act_topic,
                actuator_config=act_cfg,
            )
        )

    return params


def _resolve_include_sdf(
    uri: str,
    search_dirs: Sequence[Path],
) -> Path:
    """Resolve an SDF `<include><uri>` (e.g. `model://zephyr`) to its `.sdf` file.

    Raises FileNotFoundError if the URI cannot be located in `search_dirs`.
    """
    raw = uri.strip()
    if raw.startswith("file://"):
        p = Path(raw[len("file://"):])
        if p.is_file():
            return p.resolve()
        if p.is_dir() and (p / "model.sdf").is_file():
            return (p / "model.sdf").resolve()
        raise FileNotFoundError(
            f"Unresolvable SDF <include> URI {uri!r} (file path not found: {p})"
        )

    subpath = raw[len("model://"):] if raw.startswith("model://") else raw
    subpath = subpath.strip("/")

    for base_dir in search_dirs:
        cand = base_dir / subpath
        if cand.is_file():
            return cand.resolve()
        if cand.is_dir():
            cfg_path = cand / "model.config"
            if cfg_path.is_file():
                try:
                    cfg_root = ET.parse(str(cfg_path)).getroot()
                    sdf_tags = cfg_root.findall("sdf")
                    for tag in reversed(sdf_tags):
                        if tag.text and tag.text.strip():
                            target = cand / tag.text.strip()
                            if target.is_file():
                                return target.resolve()
                except Exception:
                    pass
            default_sdf = cand / "model.sdf"
            if default_sdf.is_file():
                return default_sdf.resolve()

    raise FileNotFoundError(
        f"Unresolvable SDF <include> URI {uri!r}; searched: "
        f"{[str(d) for d in search_dirs]}"
    )


def _find_aero_plugin(root: ET.Element) -> Optional[ET.Element]:
    for p in root.iter("plugin"):
        fname = p.attrib.get("filename", "")
        pname = p.attrib.get("name", "")
        if (
            "advanced-lift-drag" in fname
            or "AdvancedLiftDrag" in fname
            or "AdvancedLiftDrag" in pname
        ):
            return p
    return None


def _build_sdf_resource_dirs(
    sdf_source: Union[str, Path, ET.Element],
    extra_resource_dirs: Optional[Sequence[Union[str, Path]]] = None,
) -> List[Path]:
    dirs: List[Path] = []
    seen = set()

    def _add(p: Path) -> None:
        try:
            rp = p.resolve()
        except Exception:
            rp = p
        if rp not in seen and rp.is_dir():
            seen.add(rp)
            dirs.append(rp)

    if extra_resource_dirs:
        for d in extra_resource_dirs:
            _add(Path(d))

    repo_models = Path(__file__).resolve().parents[2] / "models"
    _add(repo_models)

    if isinstance(sdf_source, Path) or (
        isinstance(sdf_source, str) and not sdf_source.lstrip().startswith("<")
    ):
        src_path = Path(sdf_source).resolve()
        if src_path.parent.is_dir():
            _add(src_path.parent)
        if src_path.parent.parent.is_dir():
            _add(src_path.parent.parent)

    env_paths = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    for entry in env_paths.split(os.pathsep):
        entry = entry.strip()
        if entry:
            _add(Path(entry))

    return dirs


def load_composite_inertial_from_sdf(
    sdf_source: Union[str, Path, ET.Element],
    model_name: Optional[str] = None,
    forward: Optional[Sequence[float]] = None,
    upward: Optional[Sequence[float]] = None,
    extra_resource_dirs: Optional[Sequence[Union[str, Path]]] = None,
    target_link: Optional[str] = None,
) -> InertialParams:
    """Compute exact composite mass, CG (target-link & FRD), and inertia tensor
    (target-link & FRD) across all direct and recursively `<include>`d links
    using the parallel-axis theorem.

    Resolves model-local `<frame>`, `<link>`, `<joint>`, nested `<model>`, and
    `<include>` pose chains (`relative_to` within the model scope) and raises
    `ValueError` on unsupported, unknown, external, or cyclic `relative_to`
    references.

    Explicitly requires every participating `<link>` to define `<inertial>`,
    explicit `<mass>`, and explicit `<inertia>` diagonal terms (`<ixx>`,
    `<iyy>`, `<izz>`), raising `ValueError` naming the link and missing field
    instead of silently skipping links or substituting SDFormat implicit
    defaults (1 kg / identity inertia / `<inertial auto="true">`). Off-diagonal
    products (`<ixy>`, `<ixz>`, `<iyz>`) default to `0.0` when omitted.

    If `target_link` is omitted, automatically reads `<link_name>` from any
    `AdvancedLiftDrag`/`AdvancedLiftDragPropwash` plugin in the SDF and
    expresses composite CG and inertia in that target link's coordinate frame
    (falling back to the root model frame if no plugin `<link_name>` exists).

    If `forward`/`upward` are omitted, automatically reads `<forward>`/`<upward>` from
    any `AdvancedLiftDrag`/`AdvancedLiftDragPropwash` plugin in the SDF, defaulting
    to `+X` / `+Z`.
    """
    root = _to_xml_root(sdf_source)
    model_elem = None
    for m in root.iter("model"):
        if model_name is None or m.attrib.get("name") == model_name:
            model_elem = m
            break
    if model_elem is None:
        raise ValueError(f"Model {model_name!r} not found in SDF")

    # Resolve FRD orientation basis and target link from explicit args or SDF aero plugin.
    plugin_elem = _find_aero_plugin(model_elem)
    if plugin_elem is None:
        plugin_elem = _find_aero_plugin(root)
    if forward is None:
        fwd_vec = (
            _get_vec3(plugin_elem, "forward", np.array([1.0, 0.0, 0.0]))
            if plugin_elem is not None
            else np.array([1.0, 0.0, 0.0])
        )
    else:
        fwd_vec = np.asarray(forward, dtype=float)
    if upward is None:
        upw_vec = (
            _get_vec3(plugin_elem, "upward", np.array([0.0, 0.0, 1.0]))
            if plugin_elem is not None
            else np.array([0.0, 0.0, 1.0])
        )
    else:
        upw_vec = np.asarray(upward, dtype=float)

    resolved_target_link = (target_link or "").strip()
    if not resolved_target_link and plugin_elem is not None:
        resolved_target_link = _get_str(plugin_elem, "link_name", "").strip()

    search_dirs = _build_sdf_resource_dirs(sdf_source, extra_resource_dirs)
    link_items: List[Tuple[float, np.ndarray, np.ndarray]] = []
    link_poses_root: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}
    visited_files: set = set()
    if isinstance(sdf_source, Path) or (
        isinstance(sdf_source, str) and not sdf_source.lstrip().startswith("<")
    ):
        try:
            visited_files.add(Path(sdf_source).resolve())
        except Exception:
            pass

    def _collect_model(
        m_elem: ET.Element,
        parent_pos: np.ndarray,
        parent_rot: np.ndarray,
        active_files: set,
        scope_prefix: str = "",
    ) -> None:
        m_name = m_elem.attrib.get("name", "")
        # Build model-local frame definition table: name -> (rel_frame, pos, rot)
        frame_defs: Dict[str, Tuple[str, np.ndarray, np.ndarray]] = {}

        def _pose_rel(pose_elem: Optional[ET.Element], default_rel: str = "") -> str:
            if pose_elem is None:
                return default_rel
            rel = pose_elem.attrib.get("relative_to", "").strip()
            return rel if rel else default_rel

        for f_elem in m_elem.findall("frame"):
            fname = f_elem.attrib.get("name", "").strip()
            if not fname:
                continue
            fpose_elem = f_elem.find("pose")
            fpos, frot = _parse_pose6(fpose_elem)
            attached_to = f_elem.attrib.get("attached_to", "").strip()
            frel = _pose_rel(fpose_elem, attached_to)
            frame_defs[fname] = (frel, fpos, frot)

        for link in m_elem.findall("link"):
            lname = link.attrib.get("name", "").strip()
            if not lname:
                continue
            lpose_elem = link.find("pose")
            lpos, lrot = _parse_pose6(lpose_elem)
            lrel = _pose_rel(lpose_elem, "")
            frame_defs[lname] = (lrel, lpos, lrot)

        for j in m_elem.findall("joint"):
            jname = j.attrib.get("name", "").strip()
            if not jname:
                continue
            jpose_elem = j.find("pose")
            jpos, jrot = _parse_pose6(jpose_elem)
            default_jrel = _get_str(j, "child", "")
            jrel = _pose_rel(jpose_elem, default_jrel)
            frame_defs[jname] = (jrel, jpos, jrot)

        for sub_m in m_elem.findall("model"):
            sname = sub_m.attrib.get("name", "").strip()
            if not sname:
                continue
            spose_elem = sub_m.find("pose")
            spos, srot = _parse_pose6(spose_elem)
            srel = _pose_rel(spose_elem, "")
            frame_defs[sname] = (srel, spos, srot)

        resolved_frames: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}

        def _resolve_frame(name: str, visiting: Tuple[str, ...] = ()) -> Tuple[np.ndarray, np.ndarray]:
            if not name or name == "__model__":
                return np.zeros(3, dtype=float), np.eye(3, dtype=float)
            if name in resolved_frames:
                return resolved_frames[name]
            if name in visiting:
                chain = " -> ".join(visiting + (name,))
                raise ValueError(
                    f"Cyclic SDF relative_to frame reference in model {m_name!r}: {chain}"
                )
            if name not in frame_defs:
                raise ValueError(
                    f"Unsupported or unknown SDF relative_to frame {name!r} "
                    f"in model {m_name!r}"
                )
            rel_name, pos_local, rot_local = frame_defs[name]
            p_pos, p_rot = _resolve_frame(rel_name, visiting + (name,))
            pos_out = p_pos + p_rot @ pos_local
            rot_out = p_rot @ rot_local
            resolved_frames[name] = (pos_out, rot_out)
            return pos_out, rot_out

        def _resolve_pose_elem(
            pose_elem: Optional[ET.Element],
            default_rel: str = "",
        ) -> Tuple[np.ndarray, np.ndarray]:
            pos_local, rot_local = _parse_pose6(pose_elem)
            rel_name = _pose_rel(pose_elem, default_rel)
            p_pos, p_rot = _resolve_frame(rel_name)
            return p_pos + p_rot @ pos_local, p_rot @ rot_local

        for link in m_elem.findall("link"):
            lname = link.attrib.get("name", "").strip()
            lpose_elem = link.find("pose")
            if lname:
                lpos, lrot = _resolve_frame(lname)
            else:
                lpos, lrot = _resolve_pose_elem(lpose_elem, "")

            link_pos_root = parent_pos + parent_rot @ lpos
            link_rot_root = parent_rot @ lrot
            scoped_lname = (
                (f"{scope_prefix}::{lname}" if scope_prefix else lname)
                if lname
                else "<unnamed>"
            )
            if lname:
                link_poses_root[scoped_lname] = (link_pos_root, link_rot_root)

            iner = link.find("inertial")
            if iner is None:
                raise ValueError(
                    f"Link '{scoped_lname}' is missing <inertial>; explicit <mass> "
                    "and <inertia> (ixx, iyy, izz) are required."
                )
            if iner.attrib.get("auto", "").strip().lower() in ("true", "1"):
                raise ValueError(
                    f"Link '{scoped_lname}' uses <inertial auto='true'>, which is "
                    "out of scope; provide explicit <mass> and <inertia> (ixx, iyy, izz)."
                )
            mass_elem = iner.find("mass")
            if mass_elem is None or mass_elem.text is None or not mass_elem.text.strip():
                raise ValueError(
                    f"Link '{scoped_lname}' <inertial> is missing explicit <mass>."
                )
            mass = float(mass_elem.text.strip())
            if not math.isfinite(mass) or mass < 0.0:
                raise ValueError(
                    f"Link '{scoped_lname}' <inertial> has invalid <mass>={mass!r}; "
                    "expected finite non-negative mass."
                )

            ipose_elem = iner.find("pose")
            ipos, irot = _parse_pose6(ipose_elem)
            irel = ipose_elem.attrib.get("relative_to", "").strip() if ipose_elem is not None else ""
            if irel and irel != lname:
                fpos, frot = _resolve_frame(irel)
                com_local = fpos + frot @ ipos
                rot_com_local = frot @ irot
            else:
                com_local = lpos + lrot @ ipos
                rot_com_local = lrot @ irot

            com_root = parent_pos + parent_rot @ com_local
            rot_com_root = parent_rot @ rot_com_local

            ine = iner.find("inertia")
            if ine is None:
                raise ValueError(
                    f"Link '{scoped_lname}' <inertial> is missing explicit <inertia> "
                    "components (ixx, iyy, izz)."
                )
            missing_diag: List[str] = []
            diag_vals: Dict[str, float] = {}
            for tag in ("ixx", "iyy", "izz"):
                el = ine.find(tag)
                if el is None or el.text is None or not el.text.strip():
                    missing_diag.append(tag)
                else:
                    val = float(el.text.strip())
                    if not math.isfinite(val) or val < 0.0:
                        raise ValueError(
                            f"Link '{scoped_lname}' <inertial><inertia> has invalid "
                            f"<{tag}>={val!r}; expected finite non-negative value."
                        )
                    diag_vals[tag] = val
            if missing_diag:
                raise ValueError(
                    f"Link '{scoped_lname}' <inertial><inertia> is missing explicit "
                    f"components {missing_diag}."
                )
            off_vals: Dict[str, float] = {}
            for tag in ("ixy", "ixz", "iyz"):
                val = _get_float(ine, tag, 0.0)
                if not math.isfinite(val):
                    raise ValueError(
                        f"Link '{scoped_lname}' <inertial><inertia> has non-finite "
                        f"<{tag}>={val!r}."
                    )
                off_vals[tag] = val
            ixx = diag_vals["ixx"]
            iyy = diag_vals["iyy"]
            izz = diag_vals["izz"]
            ixy = off_vals["ixy"]
            ixz = off_vals["ixz"]
            iyz = off_vals["iyz"]
            I_local = np.array([
                [ixx, ixy, ixz],
                [ixy, iyy, iyz],
                [ixz, iyz, izz],
            ], dtype=float)
            I_root_about_link_com = rot_com_root @ I_local @ rot_com_root.T
            link_items.append((mass, com_root, I_root_about_link_com))

        for sub_m in m_elem.findall("model"):
            sname = sub_m.attrib.get("name", "").strip()
            if sname:
                spos, srot = _resolve_frame(sname)
            else:
                spos, srot = _resolve_pose_elem(sub_m.find("pose"), "")
            sub_prefix = f"{scope_prefix}::{sname}" if (scope_prefix and sname) else (sname or scope_prefix)
            _collect_model(
                sub_m,
                parent_pos + parent_rot @ spos,
                parent_rot @ srot,
                active_files,
                scope_prefix=sub_prefix,
            )

        for inc in m_elem.findall("include"):
            uri_elem = inc.find("uri")
            if uri_elem is None or not uri_elem.text or not uri_elem.text.strip():
                raise FileNotFoundError("SDF <include> element missing <uri>")
            uri_text = uri_elem.text.strip()
            inc_sdf_path = _resolve_include_sdf(uri_text, search_dirs)
            if inc_sdf_path in active_files:
                raise ValueError(f"Circular SDF <include> detected: {inc_sdf_path}")

            inc_root = ET.parse(str(inc_sdf_path)).getroot()
            inc_model = inc_root.find("model")
            if inc_model is None:
                for m in inc_root.iter("model"):
                    inc_model = m
                    break
            if inc_model is None:
                raise ValueError(
                    f"Included SDF {inc_sdf_path} (URI {uri_text!r}) contains no <model>"
                )

            inc_pose_elem = inc.find("pose")
            if inc_pose_elem is not None:
                cpos, crot = _resolve_pose_elem(inc_pose_elem, "")
            else:
                im_pose_elem = inc_model.find("pose")
                im_rel = (
                    im_pose_elem.attrib.get("relative_to", "").strip()
                    if im_pose_elem is not None
                    else ""
                )
                if im_rel and im_rel != "__model__":
                    raise ValueError(
                        f"Unsupported SDF relative_to frame {im_rel!r} on included model "
                        f"pose in {inc_sdf_path}"
                    )
                cpos, crot = _parse_pose6(im_pose_elem)

            inc_name = _get_str(inc, "name", "").strip() or inc_model.attrib.get("name", "").strip()
            inc_prefix = f"{scope_prefix}::{inc_name}" if (scope_prefix and inc_name) else (inc_name or scope_prefix)
            _collect_model(
                inc_model,
                parent_pos + parent_rot @ cpos,
                parent_rot @ crot,
                active_files | {inc_sdf_path},
                scope_prefix=inc_prefix,
            )

    _collect_model(model_elem, np.zeros(3, dtype=float), np.eye(3, dtype=float), visited_files)

    total_mass = sum(m for m, _, _ in link_items)
    if total_mass <= 0.0:
        raise ValueError("Model has zero total mass")

    weighted_cg = sum((m * com for m, com, _ in link_items), np.zeros(3, dtype=float))
    cg_root = weighted_cg / total_mass
    I_root = np.zeros((3, 3), dtype=float)
    eye3 = np.eye(3, dtype=float)
    for mass, com, I_com in link_items:
        d = com - cg_root
        I_root += I_com + mass * (float(np.dot(d, d)) * eye3 - np.outer(d, d))

    # Express composite CG and inertia in target link's coordinate frame if known.
    if resolved_target_link:
        target_pose = link_poses_root.get(resolved_target_link)
        if target_pose is None:
            suffix = f"::{resolved_target_link}"
            matches = [v for k, v in link_poses_root.items() if k.endswith(suffix)]
            if len(matches) == 1:
                target_pose = matches[0]
        if target_pose is None:
            raise ValueError(
                f"Target link {resolved_target_link!r} not found in model "
                f"{model_elem.attrib.get('name', '')!r}; available links: "
                f"{sorted(link_poses_root)}"
            )
        t_pos, t_rot = target_pose
        cg_link = t_rot.T @ (cg_root - t_pos)
        I_link = t_rot.T @ I_root @ t_rot
    else:
        cg_link = cg_root
        I_link = I_root

    R_frd_from_link = frd_rotation_from_link(fwd_vec, upw_vec)
    I_frd = R_frd_from_link @ I_link @ R_frd_from_link.T
    cg_frd = R_frd_from_link @ cg_link
    return InertialParams(
        mass=total_mass,
        cg_flu=cg_link,
        inertia_flu=I_link,
        inertia_frd=I_frd,
        cg_frd=cg_frd,
    )


# ---------------------------------------------------------------------------
# Core aerodynamic math
# ---------------------------------------------------------------------------

def _sigmoid_stall(alpha: float, alpha_stall: float, M: float = 15.0) -> float:
    e_pos = math.exp(-M * (alpha - alpha_stall))
    e_neg = math.exp(M * (alpha + alpha_stall))
    return (1.0 + e_pos + e_neg) / ((1.0 + e_pos) * (1.0 + e_neg))


def _sgn_eps(x: float, eps: float = 1e-12) -> float:
    if abs(x) < eps:
        return 0.0
    return math.copysign(1.0, x)


def _cd_flat_plate(AR: float, k1: float = -0.224, k2: float = -0.115) -> float:
    ar_eff = max(AR, 1.0 / AR) if AR > MIN_SPEED_EPS else 0.0
    return 2.0 / (1.0 + math.exp(k1 + k2 * ar_eff))


def _cem_static(alpha: float, params: AeroParams) -> float:
    if alpha > params.alpha_stall:
        return params.Cem0 + (
            params.Cema * params.alpha_stall
            + params.Cema_stall * (alpha - params.alpha_stall)
        )
    if alpha < -params.alpha_stall:
        return params.Cem0 + (
            -params.Cema * params.alpha_stall
            + params.Cema_stall * (alpha + params.alpha_stall)
        )
    return params.Cem0 + params.Cema * alpha


def _cem_alpha(
    alpha: float,
    sigma: float,
    params: AeroParams,
    enable_extensions: bool = True,
    alpha_linear: Optional[float] = None,
) -> float:
    if enable_extensions and params.full_envelope_mode:
        a_lin = alpha if alpha_linear is None else alpha_linear
        cem_pre = params.Cem0 + params.Cema * a_lin
        cem_post = params.Cem_fp * math.sin(2.0 * alpha)
        return (1.0 - sigma) * cem_pre + sigma * cem_post
    return _cem_static(alpha, params)


def _flow_kinematics_full(
    v_air_world: np.ndarray,
    body_x: np.ndarray,
    body_y: np.ndarray,
    body_z: np.ndarray,
    rho: float,
    full_envelope: bool = False,
) -> Optional[
    Tuple[
        float, float, float, float, float, float,
        float, float, float, float,
        np.ndarray, np.ndarray, np.ndarray,
    ]
]:
    """Compute (v_mag, speed_ld, alpha, beta, stall_angle, alpha_linear,
    q_ld, hrv_ld, q_tot, hrv_tot, stab_x, stab_y, stab_z).

    Matches `ComputeFlowKinematics` in `src/aero/FixedWingAero.cc`:
    - When `full_envelope=True`:
      * `beta = asin(clamp(v_y / v_mag, -1, 1))`
      * `stall_angle = gamma = atan2(hypot(v_y, v_z), v_x)`
      * `alpha_linear = v_z / v_mag`
      * `q_tot = 0.5 * rho * v_mag^2`, `hrv_tot = 0.5 * rho * v_mag`
    - When `full_envelope=False`:
      * `beta = atan2(v_y, v_x)`
      * `stall_angle = alpha`, `alpha_linear = alpha`
      * `q_tot = q_ld`, `hrv_tot = hrv_ld`
    """
    v_mag = float(np.linalg.norm(v_air_world))
    vel_fw = float(np.dot(v_air_world, body_x))
    vel_sw = float(np.dot(v_air_world, body_y))
    vel_dw = float(np.dot(v_air_world, body_z))
    vel_in_ld = v_air_world - vel_sw * body_y
    speed_ld = float(np.linalg.norm(vel_in_ld))

    active = (v_mag > MIN_SPEED_EPS) if full_envelope else (speed_ld > MIN_SPEED_EPS)
    if not active:
        return None

    has_ld = speed_ld > MIN_SPEED_EPS
    stab_x = (vel_in_ld / speed_ld) if has_ld else body_x
    stab_y = body_y
    stab_z = np.cross(stab_x, stab_y)

    alpha = math.atan2(vel_dw, vel_fw) if has_ld else 0.0
    q_ld = 0.5 * rho * speed_ld * speed_ld
    hrv_ld = 0.5 * rho * speed_ld

    if full_envelope:
        beta = math.asin(min(max(vel_sw / v_mag, -1.0), 1.0))
        stall_angle = math.atan2(math.hypot(vel_sw, vel_dw), vel_fw)
        alpha_linear = vel_dw / v_mag
        q_tot = 0.5 * rho * v_mag * v_mag
        hrv_tot = 0.5 * rho * v_mag
    else:
        beta = math.atan2(vel_sw, vel_fw)
        stall_angle = alpha
        alpha_linear = alpha
        q_tot = q_ld
        hrv_tot = hrv_ld

    return (
        v_mag, speed_ld, alpha, beta, stall_angle, alpha_linear,
        q_ld, hrv_ld, q_tot, hrv_tot, stab_x, stab_y, stab_z,
    )


def _flow_kinematics(
    v_air_world: np.ndarray,
    body_x: np.ndarray,
    body_y: np.ndarray,
    body_z: np.ndarray,
    rho: float,
) -> Optional[Tuple[float, float, float, float, np.ndarray, np.ndarray, np.ndarray]]:
    """Compute (speedInLDPlane, alpha, beta, dyn_pres, stab_x, stab_y, stab_z)."""
    kin = _flow_kinematics_full(v_air_world, body_x, body_y, body_z, rho, full_envelope=False)
    if kin is None:
        return None
    _, speed_ld, alpha, beta, _, _, q_ld, _, _, _, stab_x, stab_y, stab_z = kin
    return speed_ld, alpha, beta, q_ld, stab_x, stab_y, stab_z


def _wing_static_wrench(
    v_air_world: np.ndarray,
    params: AeroParams,
    span: float,
    mac: float,
    body_x: np.ndarray,
    body_y: np.ndarray,
    body_z: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """Static whole-wing/airframe aerodynamic wrench (matches FixedWingAero::ComputeWingSteadyWrench)."""
    kin = _flow_kinematics_full(
        v_air_world, body_x, body_y, body_z, params.air_density,
        full_envelope=params.full_envelope_mode,
    )
    if kin is None or params.area <= 0.0:
        return np.zeros(3, dtype=float), np.zeros(3, dtype=float)
    _, _, alpha, beta, stall_angle, alpha_linear, q_ld, _, q_tot, _, stab_x, stab_y, stab_z = kin
    sigma = _sigmoid_stall(stall_angle, params.alpha_stall, params.M)
    sin_a = math.sin(alpha)
    cos_a = math.cos(alpha)
    sgn_a = _sgn_eps(alpha)

    CL = (1.0 - sigma) * (params.CL0 + params.CLa * alpha_linear) + sigma * (
        2.0 * sgn_a * sin_a * sin_a * cos_a
    ) + params.CLb * beta
    CD_fp = _cd_flat_plate(params.AR, params.CD_fp_k1, params.CD_fp_k2)
    cd_induced = (
        (CL * CL) / (math.pi * params.AR * params.eff)
        if (params.AR > MIN_SPEED_EPS and params.eff > MIN_SPEED_EPS)
        else 0.0
    )
    CD = max(
        0.0,
        (1.0 - sigma) * (params.CD0 + cd_induced)
        + sigma * abs(CD_fp * (0.5 - 0.5 * math.cos(2.0 * alpha))),
    )
    cem_a = _cem_alpha(
        alpha, sigma, params, enable_extensions=True, alpha_linear=alpha_linear
    )

    force = (
        (CL * q_ld * params.area) * (-stab_z)
        + (CD * q_ld * params.area) * (-stab_x)
        + ((params.CYa * alpha_linear * q_ld + params.CYb * beta * q_tot) * params.area) * stab_y
    )
    torque = (
        ((cem_a * q_ld + params.Cemb * beta * q_tot) * params.area * mac) * body_y
        + ((params.Cella * alpha_linear * q_ld + params.Cellb * beta * q_tot) * params.area * span) * body_x
        + ((params.Cena * alpha_linear * q_ld + params.Cenb * beta * q_tot) * params.area * span) * body_z
    )
    return force, torque


def _control_surface_wrench(
    cs: ControlSurfaceParams,
    delta_rad: float,
    v_air_world: np.ndarray,
    params: AeroParams,
    span: float,
    mac: float,
    body_x: np.ndarray,
    body_y: np.ndarray,
    body_z: np.ndarray,
    scale_factor: float = 1.0,
    full_envelope_mode: Optional[bool] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Single control-surface wrench H_i(V, delta_i) weighted by scale_factor.
    Matches src/aero/ControlSurface.cc::ComputeWrench including 3D spherical
    `full_envelope_mode` and `dcd_local = max(c.dCD_quad, c.dCD)`."""
    if scale_factor <= 0.0 or params.area <= 0.0:
        return np.zeros(3, dtype=float), np.zeros(3, dtype=float)
    use_fe = params.full_envelope_mode if full_envelope_mode is None else bool(full_envelope_mode)
    kin = _flow_kinematics_full(
        v_air_world, body_x, body_y, body_z, params.air_density,
        full_envelope=use_fe,
    )
    if kin is None:
        return np.zeros(3, dtype=float), np.zeros(3, dtype=float)
    _, _, _, _, stall_angle, alpha_linear, q_ld, _, q_tot, _, stab_x, stab_y, stab_z = kin
    sigma = _sigmoid_stall(stall_angle, params.alpha_stall, params.M)
    eta_stall = (1.0 - sigma) + sigma * cs.post_stall_effectiveness
    delta_eff = cs.direction * delta_rad
    d_eff = eta_stall * delta_eff
    cd_quad = max(0.0, cs.CD_ctrl_quad) * (delta_eff * delta_eff)

    dCL = cs.CL_ctrl_rad * d_eff
    dCD_raw = cs.CD_ctrl_rad * d_eff + cd_quad
    dCD_local = max(cd_quad, dCD_raw)
    dCY = cs.CY_ctrl_rad * d_eff
    dCell = cs.Cell_ctrl_rad * d_eff
    dCem = cs.Cem_ctrl_rad * d_eff
    dCen = (cs.Cen_ctrl_rad + cs.Cen_ctrl_alpha * alpha_linear) * d_eff

    qs_ld = scale_factor * q_ld * params.area
    qs_tot = scale_factor * q_tot * params.area
    force = (
        (dCL * qs_ld) * (-stab_z)
        + (dCD_local * qs_ld) * (-stab_x)
        + (dCY * qs_tot) * stab_y
    )
    torque = (
        (dCem * qs_tot * mac) * body_y
        + (dCell * qs_tot * span) * body_x
        + (dCen * qs_tot * span) * body_z
    )
    return force, torque


def slipstream_delta_v(
    prop: PropellerParams,
    thrust_n: float,
    v_axial: float,
    rho: float,
    downstream_distance: Optional[float] = None,
) -> Tuple[float, float, float]:
    """Compute (dV_inf, k_d, dV_s) using Rankine-Froude momentum theory + Stone k_d."""
    t_eff = max(0.0, thrust_n) if prop.mode == "builtin" else min(max(thrust_n, prop.min_thrust), prop.max_thrust)
    va = max(0.0, v_axial)
    area_d = prop.disk_area
    if t_eff <= 0.0 or area_d <= 0.0 or rho <= 0.0:
        dv_inf = 0.0
    else:
        dv_inf = math.sqrt(va * va + (2.0 * t_eff) / (rho * area_d)) - va
    xd = (
        prop.downstream_distance
        if (downstream_distance is None or downstream_distance < 0.0)
        else downstream_distance
    )
    r = prop.radius
    if xd <= 0.0 or r <= 0.0:
        kd = 1.0
    else:
        kd = 0.5 * (1.0 + xd / math.hypot(xd, r))
    dv_s = max(0.0, prop.wake_efficiency) * kd * dv_inf
    return dv_inf, kd, dv_s


def compute_aero(
    params: AeroParams,
    inertial: InertialParams,
    state: AeroState,
    upstream_alpha0_bug: bool = False,
    enable_extensions: bool = True,
) -> AeroResult:
    """Evaluate exact 6-DoF aerodynamic (+ optional extra propulsion) wrench
    and resulting body FRD accelerations."""
    R = rot_matrix_from_quat(state.pose_quat_wxyz)
    R_frd_from_link = frd_rotation_from_link(params.forward, params.upward)
    R_frd_from_world = R_frd_from_link @ R.T
    R_world_from_frd = R_frd_from_world.T
    body_x = R_frd_from_world[0]
    body_y = R_frd_from_world[1]
    body_z = R_frd_from_world[2]

    omega_frd = R_frd_from_link @ (R.T @ np.asarray(state.world_ang_vel, dtype=float))
    rr = float(omega_frd[0])
    pr = float(omega_frd[1])
    yr = float(omega_frd[2])

    span = math.sqrt(params.area * params.AR) if (params.area > 0.0 and params.AR > 0.0) else 0.0
    mac = params.area / span if (abs(params.mac) <= MIN_SPEED_EPS and span > MIN_SPEED_EPS) else params.mac

    cp_world = R @ params.cp
    air_vel_cp = (
        state.world_lin_vel
        + np.cross(state.world_ang_vel, cp_world)
        - state.wind_world
    )

    use_full_env = bool(enable_extensions and params.full_envelope_mode)
    kin = _flow_kinematics_full(
        air_vel_cp, body_x, body_y, body_z, params.air_density,
        full_envelope=use_full_env,
    )

    force_base = np.zeros(3, dtype=float)
    torque_base = np.zeros(3, dtype=float)
    alpha = 0.0
    beta = 0.0
    speed = 0.0
    dyn_pres = 0.0
    sigma = 0.0
    CL = CD = CY = Cell = Cem = Cen = 0.0
    cd_quad_tot = 0.0
    upstream_nan = False

    if kin is not None and params.area > 0.0:
        _, speed, alpha, beta, stall_angle, alpha_linear, q_ld, hrv_ld, q_tot, hrv_tot, stab_x, stab_y, stab_z = kin
        dyn_pres = q_tot
        sigma = _sigmoid_stall(stall_angle, params.alpha_stall, params.M)
        sin_a = math.sin(alpha)
        cos_a = math.cos(alpha)

        if upstream_alpha0_bug and alpha == 0.0:
            upstream_nan = True
            CL_wing = float("nan")
        else:
            sgn_a = _sgn_eps(alpha)
            CL_wing = (1.0 - sigma) * (params.CL0 + params.CLa * alpha_linear) + sigma * (
                2.0 * sgn_a * sin_a * sin_a * cos_a
            )

        CL_ctrl_tot = 0.0
        CD_ctrl_tot = 0.0
        CY_ctrl_tot = 0.0
        Cell_ctrl_tot = 0.0
        Cem_ctrl_tot = 0.0
        Cen_ctrl_tot = 0.0

        for cs in params.control_surfaces:
            delta_rad = float(state.joint_positions.get(cs.name, 0.0))
            if enable_extensions:
                eta_stall = (1.0 - sigma) + sigma * cs.post_stall_effectiveness
                delta_eff = cs.direction * delta_rad
                d_eff = eta_stall * delta_eff
                cd_q = max(0.0, cs.CD_ctrl_quad) * (delta_eff * delta_eff)
                cd_quad_tot += cd_q
                CL_ctrl_tot += d_eff * cs.CL_ctrl_rad
                CD_ctrl_tot += d_eff * cs.CD_ctrl_rad + cd_q
                CY_ctrl_tot += d_eff * cs.CY_ctrl_rad
                Cell_ctrl_tot += d_eff * cs.Cell_ctrl_rad
                Cem_ctrl_tot += d_eff * cs.Cem_ctrl_rad
                Cen_ctrl_tot += d_eff * (cs.Cen_ctrl_rad + cs.Cen_ctrl_alpha * alpha_linear)
            else:
                deg = delta_rad * RAD2DEG * cs.direction
                CL_ctrl_tot += deg * cs.CL_ctrl_deg
                CD_ctrl_tot += deg * cs.CD_ctrl_deg
                CY_ctrl_tot += deg * cs.CY_ctrl_deg
                Cell_ctrl_tot += deg * cs.Cell_ctrl_deg
                Cem_ctrl_tot += deg * cs.Cem_ctrl_deg
                Cen_ctrl_tot += deg * cs.Cen_ctrl_deg

        CL = CL_wing + params.CLb * beta + CL_ctrl_tot
        CD_fp = _cd_flat_plate(params.AR, params.CD_fp_k1, params.CD_fp_k2)
        cd_induced = (
            (CL * CL) / (math.pi * params.AR * params.eff)
            if (params.AR > MIN_SPEED_EPS and params.eff > MIN_SPEED_EPS)
            else 0.0
        )
        CD = (
            (1.0 - sigma) * (params.CD0 + cd_induced)
            + sigma * abs(CD_fp * (0.5 - 0.5 * math.cos(2.0 * alpha)))
            + CD_ctrl_tot
        )
        if enable_extensions and math.isfinite(CD):
            CD = max(0.0, CD)
        cem_a = _cem_alpha(
            alpha, sigma, params, enable_extensions=enable_extensions, alpha_linear=alpha_linear
        )
        CY = params.CYa * alpha_linear + params.CYb * beta + CY_ctrl_tot
        Cem = cem_a + params.Cemb * beta + Cem_ctrl_tot
        Cell = params.Cella * alpha_linear + params.Cellb * beta + Cell_ctrl_tot
        Cen = params.Cena * alpha_linear + params.Cenb * beta + Cen_ctrl_tot

        cellp_eff = params.Cellp
        if enable_extensions:
            cellp_eff *= (1.0 - sigma) + sigma * params.roll_damping_post_stall

        lift = (
            CL * q_ld
            + (params.CLp * (rr * span / 2.0) + params.CLq * (pr * mac / 2.0) + params.CLr * (yr * span / 2.0))
            * hrv_ld
        ) * (params.area * (-stab_z))
        drag = (
            CD * q_ld
            + (params.CDp * (rr * span / 2.0) + params.CDq * (pr * mac / 2.0) + params.CDr * (yr * span / 2.0))
            * hrv_ld
        ) * (params.area * (-stab_x))
        sideforce = (
            params.CYa * alpha_linear * q_ld
            + (params.CYb * beta + CY_ctrl_tot) * q_tot
            + (params.CYp * (rr * span / 2.0) + params.CYq * (pr * mac / 2.0) + params.CYr * (yr * span / 2.0))
            * hrv_tot
        ) * (params.area * stab_y)

        pm = (
            cem_a * q_ld
            + (params.Cemb * beta + Cem_ctrl_tot) * q_tot
            + (params.Cemp * (rr * span / 2.0) + params.Cemq * (pr * mac / 2.0) + params.Cemr * (yr * span / 2.0))
            * hrv_tot
        ) * (params.area * mac * body_y)
        rm = (
            params.Cella * alpha_linear * q_ld
            + (params.Cellb * beta + Cell_ctrl_tot) * q_tot
            + (cellp_eff * (rr * span / 2.0) + params.Cellq * (pr * mac / 2.0) + params.Cellr * (yr * span / 2.0))
            * hrv_tot
        ) * (params.area * span * body_x)
        ym = (
            params.Cena * alpha_linear * q_ld
            + (params.Cenb * beta + Cen_ctrl_tot) * q_tot
            + (params.Cenp * (rr * span / 2.0) + params.Cenq * (pr * mac / 2.0) + params.Cenr * (yr * span / 2.0))
            * hrv_tot
        ) * (params.area * span * body_z)

        force_base = lift + drag + sideforce
        torque_base = pm + rm + ym
        if not np.all(np.isfinite(force_base)):
            force_base = np.zeros(3, dtype=float)
        if not np.all(np.isfinite(torque_base)):
            torque_base = np.zeros(3, dtype=float)

    ctrl_slip_force_w = np.zeros(3, dtype=float)
    ctrl_slip_torque_cp_w = np.zeros(3, dtype=float)
    wing_slip_force_w = np.zeros(3, dtype=float)
    wing_slip_torque_cp_w = np.zeros(3, dtype=float)
    prop_diag: Dict[str, Dict[str, Any]] = {}

    if enable_extensions and params.propellers and params.area > 0.0:
        prop_map = {p.name: p for p in params.propellers}
        prop_kin_cache: Dict[str, Tuple[float, float, np.ndarray, float, np.ndarray]] = {}

        for prop in params.propellers:
            t_raw = float(state.prop_thrusts.get(prop.name, 0.0))
            t_eff = max(0.0, t_raw) if prop.mode == "builtin" else min(max(t_raw, prop.min_thrust), prop.max_thrust)
            r_disk_world = R @ prop.position

            ref_axis_flu = prop.axis / max(1e-12, float(np.linalg.norm(prop.axis)))
            if prop.name in state.prop_axes_flu_override:
                raw_ax = np.asarray(state.prop_axes_flu_override[prop.name], dtype=float)
                live_axis_flu = raw_ax / max(1e-12, float(np.linalg.norm(raw_ax)))
                cos_align = float(np.dot(live_axis_flu, ref_axis_flu))
                wake_align = 0.0 if cos_align <= 1e-12 else min(max(cos_align, 0.0), 1.0)
            else:
                live_axis_flu = ref_axis_flu
                wake_align = 1.0

            a_world = R @ live_axis_flu
            v_rel_disk = (
                state.world_lin_vel
                + np.cross(state.world_ang_vel, r_disk_world)
                - state.wind_world
            )
            v_axial = max(0.0, float(np.dot(v_rel_disk, a_world)))
            loc_cp_flu = prop.immersed_cp if prop.immersed_cp is not None else params.cp
            loc_cp_world = R @ loc_cp_flu
            prop_kin_cache[prop.name] = (t_eff, v_axial, a_world, wake_align, loc_cp_world)

            dv_inf, kd, dv_s = slipstream_delta_v(prop, t_eff, v_axial, params.air_density)
            v_local_wing = (
                air_vel_cp
                + dv_s * a_world
                - prop.dir_sign * prop.swirl_factor * dv_s * body_y
            )

            eff_wi = prop.wing_immersion * wake_align
            df_w = np.zeros(3, dtype=float)
            dt_w_at_cp = np.zeros(3, dtype=float)
            if eff_wi > 0.0 and dv_s > MIN_SPEED_EPS:
                f_on, t_on = _wing_static_wrench(
                    v_local_wing, params, span, mac, body_x, body_y, body_z
                )
                f_off, t_off = _wing_static_wrench(
                    air_vel_cp, params, span, mac, body_x, body_y, body_z
                )
                df_w = eff_wi * (f_on - f_off)
                dt_w_loc = eff_wi * (t_on - t_off)
                dt_w_at_cp = dt_w_loc + np.cross(loc_cp_world - cp_world, df_w)
                wing_slip_force_w += df_w
                wing_slip_torque_cp_w += dt_w_at_cp

            loc_kin = _flow_kinematics_full(
                v_local_wing, body_x, body_y, body_z, params.air_density,
                full_envelope=use_full_env,
            )
            prop_diag[prop.name] = {
                "thrust_eff": t_eff,
                "V_a": v_axial,
                "dV_inf": dv_inf,
                "k_d": kd,
                "dV_s": dv_s,
                "wake_alignment": wake_align,
                "alpha_local_deg": loc_kin[2] * RAD2DEG if loc_kin else 0.0,
                "beta_local_deg": loc_kin[3] * RAD2DEG if loc_kin else 0.0,
                "q_local": loc_kin[8] if loc_kin else 0.0,
                "delta_wing_force_frd": (R_frd_from_world @ df_w).tolist(),
                "delta_wing_torque_cp_frd": (R_frd_from_world @ dt_w_at_cp).tolist(),
            }

        for cs in params.control_surfaces:
            if cs.propwash_factor <= 0.0:
                continue
            prop: Optional[PropellerParams] = None
            if 0 <= cs.propeller_index < len(params.propellers):
                prop = params.propellers[cs.propeller_index]
            elif cs.propeller and cs.propeller in prop_map:
                prop = prop_map[cs.propeller]
            elif not cs.propeller and len(params.propellers) == 1:
                prop = params.propellers[0]
            if prop is None:
                continue
            t_eff, v_axial, a_world, wake_align, _ = prop_kin_cache[prop.name]
            eff_pw = cs.propwash_factor * wake_align
            if eff_pw <= 0.0:
                continue
            _, _, dv_s_cs = slipstream_delta_v(
                prop, t_eff, v_axial, params.air_density, downstream_distance=cs.downstream_distance
            )
            if dv_s_cs <= MIN_SPEED_EPS:
                continue
            v_local_cs = (
                air_vel_cp
                + dv_s_cs * a_world
                - prop.dir_sign * prop.swirl_factor * dv_s_cs * body_y
            )
            delta_rad = float(state.joint_positions.get(cs.name, 0.0))
            f_on, t_on = _control_surface_wrench(
                cs, delta_rad, v_local_cs, params, span, mac, body_x, body_y, body_z,
                scale_factor=eff_pw,
                full_envelope_mode=use_full_env,
            )
            f_off, t_off = _control_surface_wrench(
                cs, delta_rad, air_vel_cp, params, span, mac, body_x, body_y, body_z,
                scale_factor=eff_pw,
                full_envelope_mode=use_full_env,
            )
            ctrl_slip_force_w += f_on - f_off
            ctrl_slip_torque_cp_w += t_on - t_off

    total_force_world = force_base + ctrl_slip_force_w + wing_slip_force_w
    total_torque_at_cp_world = torque_base + ctrl_slip_torque_cp_w + wing_slip_torque_cp_w

    if state.extra_wrench_cp_frd is not None:
        ef_frd, et_frd = state.extra_wrench_cp_frd
        total_force_world = total_force_world + R_world_from_frd @ np.asarray(ef_frd, dtype=float)
        total_torque_at_cp_world = total_torque_at_cp_world + R_world_from_frd @ np.asarray(et_frd, dtype=float)

    arm_world = R @ (params.cp - inertial.cg_flu)
    total_torque_cg_world = total_torque_at_cp_world + np.cross(arm_world, total_force_world)

    force_frd = R_frd_from_world @ total_force_world
    torque_cg_frd = R_frd_from_world @ total_torque_cg_world

    lin_accel_frd = force_frd / inertial.mass
    gyro_frd = np.cross(omega_frd, inertial.inertia_frd @ omega_frd)
    ang_accel_frd = np.linalg.solve(inertial.inertia_frd, torque_cg_frd - gyro_frd)

    return AeroResult(
        force_world=total_force_world,
        torque_cg_world=total_torque_cg_world,
        force_frd=force_frd,
        torque_cg_frd=torque_cg_frd,
        lin_accel_frd=lin_accel_frd,
        ang_accel_frd=ang_accel_frd,
        alpha_rad=alpha,
        beta_rad=beta,
        speed_in_ld_plane=speed,
        dyn_pres=dyn_pres,
        sigma=sigma,
        CL=CL,
        CD=CD,
        CY=CY,
        Cell=Cell,
        Cem=Cem,
        Cen=Cen,
        CD_ctrl_quad_total=cd_quad_tot,
        upstream_nan_triggered=upstream_nan,
        base_force_frd=R_frd_from_world @ force_base,
        ctrl_slip_force_frd=R_frd_from_world @ ctrl_slip_force_w,
        ctrl_slip_torque_frd=R_frd_from_world @ ctrl_slip_torque_cp_w,
        wing_slip_force_frd=R_frd_from_world @ wing_slip_force_w,
        wing_slip_torque_frd=R_frd_from_world @ wing_slip_torque_cp_w,
        prop_diagnostics=prop_diag,
    )


if __name__ == "__main__":
    repo_root = Path(__file__).resolve().parents[2]
    model_sdf = repo_root / "models" / "advanced_plane_with_ardupilot" / "model.sdf"
    params = load_aero_params_from_sdf(model_sdf)
    iner = load_composite_inertial_from_sdf(model_sdf)
    print(f"Loaded {model_sdf.name}: mass={iner.mass:.4f} kg, cg_flu={iner.cg_flu.round(5)}")
    print(f"I_frd diag={np.diag(iner.inertia_frd).round(6)}")

    for label, a_deg, bug in [
        ("Cruise alpha=0.0 (upstream bug)", 0.0, True),
        ("Cruise alpha=0.0 (fixed)", 0.0, False),
        ("Cruise alpha=+2.0 deg", 2.0, False),
    ]:
        st = AeroState(wind_world=wind_from_airspeed_alpha_beta(16.0, a_deg, 0.0))
        res = compute_aero(params, iner, st, upstream_alpha0_bug=bug, enable_extensions=False)
        print(
            f"  {label}: a_FRD={res.lin_accel_frd.round(4)} m/s^2, "
            f"alpha_FRD={res.ang_accel_frd.round(4)} rad/s^2, nan={res.upstream_nan_triggered}"
        )
