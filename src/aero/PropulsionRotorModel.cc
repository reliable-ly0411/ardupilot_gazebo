/*
 * Copyright (C) 2026 ArduPilot
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "aero/PropulsionRotorModel.hh"

#include <algorithm>
#include <cmath>

namespace ardupilot_gazebo
{
namespace aero
{

//////////////////////////////////////////////////
PropulsionOutput PropulsionRotorModel::Step(
    const PropulsionConfig &_cfg,
    PropulsionState &_state,
    const PropulsionInput &_input)
{
  PropulsionOutput out;

  const double s_v = (_cfg.nominal_voltage > 1e-6)
      ? std::clamp(_input.battery_voltage / _cfg.nominal_voltage, 0.0, 1.25)
      : 0.0;
  out.voltage_ratio = s_v;

  if (_input.dt_s > 0.0)
  {
    if (_input.has_new_cmd)
    {
      _state.has_cmd = true;
      _state.last_cmd_time_s = _input.sim_time_s;
      _state.active_cmd = std::clamp(_input.cmd_throttle, 0.0, 1.0);
    }

    double u_in = 0.0;
    if (_state.has_cmd)
    {
      if (_cfg.cmd_timeout > 0.0 &&
          (_input.sim_time_s - _state.last_cmd_time_s) > _cfg.cmd_timeout)
      {
        out.cmd_timed_out = true;
        u_in = 0.0;
      }
      else
      {
        u_in = _state.active_cmd;
      }
    }

    // 1. Pure transport delay.
    if (_cfg.delay > 0.0)
    {
      _state.delay_queue.emplace_back(_input.sim_time_s, u_in);
      const double release_time = _input.sim_time_s - _cfg.delay + 1e-12;
      while (!_state.delay_queue.empty() &&
             _state.delay_queue.front().first <= release_time)
      {
        _state.u_delayed = _state.delay_queue.front().second;
        _state.delay_queue.pop_front();
      }
    }
    else
    {
      _state.delay_queue.clear();
      _state.u_delayed = u_in;
    }

    // 2. Throttle slew-rate limiter.
    if (_cfg.slew_max > 0.0)
    {
      const double max_du = _cfg.slew_max * _input.dt_s;
      const double du = std::clamp(
          _state.u_delayed - _state.u_slewed, -max_du, max_du);
      _state.u_slewed = std::clamp(_state.u_slewed + du, 0.0, 1.0);
    }
    else
    {
      _state.u_slewed = _state.u_delayed;
    }

    // 3. Voltage scaling + MOT_THST_EXPO mapping.
    double t_demand = 0.0;
    if (s_v >= _cfg.min_voltage_ratio && _cfg.max_thrust > 0.0)
    {
      const double u = _state.u_slewed;
      const double f_expo = (1.0 - _cfg.thrust_expo) * u +
          _cfg.thrust_expo * u * u;
      t_demand = std::max(0.0, _cfg.max_thrust * s_v * s_v * f_expo);
    }

    // 4. Asymmetric first-order lag on static thrust.
    const double tau = (t_demand >= _state.thrust_static)
        ? _cfg.time_constant_up
        : _cfg.time_constant_down;
    if (tau > 0.0)
    {
      const double alpha = 1.0 - std::exp(-_input.dt_s / tau);
      _state.thrust_static += alpha * (t_demand - _state.thrust_static);
    }
    else
    {
      _state.thrust_static = t_demand;
    }
    _state.thrust_static = std::max(0.0, _state.thrust_static);

    // 5. Physical rotor angular velocity and acceleration.
    const double omega_max = (2.0 * kPi / 60.0) * std::max(0.0, _cfg.max_rpm);
    const double omega_prev = _state.omega;
    const double omega_new = (_cfg.max_thrust > 1e-9)
        ? omega_max * std::sqrt(
              std::max(0.0, _state.thrust_static) / _cfg.max_thrust)
        : 0.0;
    _state.omega = omega_new;
    _state.omega_dot = (omega_new - omega_prev) / _input.dt_s;
  }
  else
  {
    // Paused: hold dynamic states without advancing; zero angular accel.
    _state.omega_dot = 0.0;
    if (_state.has_cmd && _cfg.cmd_timeout > 0.0 &&
        (_input.sim_time_s - _state.last_cmd_time_s) > _cfg.cmd_timeout)
    {
      out.cmd_timed_out = true;
    }
  }

  out.u_delayed = _state.u_delayed;
  out.u_slewed = _state.u_slewed;
  out.thrust_static = _state.thrust_static;
  out.omega = _state.omega;
  out.omega_dot = _state.omega_dot;

  const Vec3 axis = _input.axis_frd.Normalized();
  if (axis.NormSq() <= 1e-12)
  {
    return out;
  }

  // 6. Axial inflow thrust decay (pitch_speed) with zero-thrust guard.
  const double v_a = _input.v_disk_frd.Dot(axis);
  const Vec3 v_perp = _input.v_disk_frd - v_a * axis;
  out.axial_inflow = v_a;

  double t_eff = _state.thrust_static;
  if (_cfg.pitch_speed > 0.0)
  {
    const double v_pitch = (_cfg.max_thrust > 1e-9)
        ? _cfg.pitch_speed * std::sqrt(
              std::max(0.0, _state.thrust_static) / _cfg.max_thrust)
        : 0.0;
    out.v_pitch_eff = v_pitch;
    if (_state.thrust_static <= 1e-6 || v_pitch <= 1e-3)
    {
      t_eff = 0.0;
    }
    else
    {
      const double scale = std::clamp(1.0 - v_a / v_pitch, 0.0, 1.2);
      t_eff = _state.thrust_static * scale;
    }
  }
  out.effective_thrust = t_eff;

  // 7. Steady aerodynamic + inertial reaction torque (right-hand about +axis).
  const double tau_mag =
      _cfg.torque_ratio * t_eff + _cfg.rotor_inertia * _state.omega_dot;
  out.torque_prop_frd = (-_cfg.turning_direction * tau_mag) * axis;

  // 8. In-plane momentum drag (H-force).
  const double disk_area = kPi * _cfg.prop_radius * _cfg.prop_radius;
  if (_cfg.momentum_drag_coeff > 0.0 &&
      _input.rho > 0.0 &&
      disk_area > 0.0 &&
      std::abs(t_eff) > 0.0)
  {
    const double coeff = -_cfg.momentum_drag_coeff *
        std::sqrt(_input.rho * disk_area * std::abs(t_eff));
    out.force_h_frd = coeff * v_perp;
  }

  // 9. Combine forces at disk and transfer total wrench to unified cp.
  out.force_prop_frd = t_eff * axis + out.force_h_frd;
  const Vec3 lever_frd = _input.disk_pos_frd - _input.cp_frd;
  out.wrench_at_cp.force = out.force_prop_frd;
  out.wrench_at_cp.torque =
      lever_frd.Cross(out.force_prop_frd) + out.torque_prop_frd;
  return out;
}

}  // namespace aero
}  // namespace ardupilot_gazebo
