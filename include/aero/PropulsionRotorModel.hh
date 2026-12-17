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

#ifndef AERO_PROPULSIONROTORMODEL_HH_
#define AERO_PROPULSIONROTORMODEL_HH_

#include <deque>
#include <utility>

#include "aero/MathTypes.hh"

namespace ardupilot_gazebo
{
namespace aero
{

/// \brief Shared propulsion motor & rotor configuration (strict SI, FRD).
/// Reusable by both fixed-wing and multirotor/VTOL plugins.
struct PropulsionConfig
{
  /// \brief Rated static thrust at nominal voltage and full throttle [N].
  /// 单桨标定值，例如 10.0 表示满油门静推力 10 N。
  double max_thrust{0.0};

  /// \brief Rotor speed at rated max_thrust [RPM].
  double max_rpm{0.0};

  /// \brief Throttle-to-thrust expo (matches ArduPilot MOT_THST_EXPO).
  double thrust_expo{0.0};

  /// \brief Maximum throttle slew rate [1/s] (<= 0 disables).
  double slew_max{0.0};

  /// \brief Pure ESC/link transport delay [s] (<= 0 disables).
  double delay{0.0};

  /// \brief First-order spin-up time constant [s] (<= 0 instantaneous).
  double time_constant_up{0.0};

  /// \brief First-order spin-down time constant [s] (<= 0 instantaneous).
  double time_constant_down{0.0};

  /// \brief Turning direction using right-hand rule about +axis:
  /// +1.0 for ccw (from ahead of disk looking aft), -1.0 for cw.
  double turning_direction{1.0};

  /// \brief Steady aerodynamic reaction torque coefficient k_Q [N*m / N].
  double torque_ratio{0.0};

  /// \brief Rotor + motor rotational inertia I_r [kg*m^2].
  double rotor_inertia{0.0};

  /// \brief Full-RPM zero-thrust advance speed [m/s] (<= 0 disables decay).
  double pitch_speed{0.0};

  /// \brief In-plane momentum drag (H-force) coefficient k_m.
  double momentum_drag_coeff{0.0};

  /// \brief Propeller radius [m] (half of propeller_diameter).
  double prop_radius{0.0};

  /// \brief Nominal battery voltage [V].
  double nominal_voltage{12.6};

  /// \brief Command timeout [s] (<= 0 holds last command).
  double cmd_timeout{0.0};

  /// \brief Minimum voltage ratio V_batt / V_nom below which motor cuts off.
  double min_voltage_ratio{0.1};
};

/// \brief Mutable per-rotor runtime state.
struct PropulsionState
{
  /// \brief Time-stamped transport delay buffer of (sim_time_s, throttle).
  std::deque<std::pair<double, double>> delay_queue;

  /// \brief Throttle after pure transport delay.
  double u_delayed{0.0};

  /// \brief Throttle after slew-rate limiter.
  double u_slewed{0.0};

  /// \brief Current lagged static thrust [N].
  double thrust_static{0.0};

  /// \brief Current rotor angular velocity magnitude [rad/s].
  double omega{0.0};

  /// \brief Current rotor angular acceleration [rad/s^2].
  double omega_dot{0.0};

  /// \brief Whether any command has been received since initialization/reset.
  bool has_cmd{false};

  /// \brief Simulation time of most recently received command [s].
  double last_cmd_time_s{0.0};

  /// \brief Most recently latched throttle command in [0, 1].
  double active_cmd{0.0};

  /// \brief Reset all dynamic and latched state to zero.
  void Reset()
  {
    delay_queue.clear();
    u_delayed = 0.0;
    u_slewed = 0.0;
    thrust_static = 0.0;
    omega = 0.0;
    omega_dot = 0.0;
    has_cmd = false;
    last_cmd_time_s = 0.0;
    active_cmd = 0.0;
  }
};

/// \brief Per-step input to PropulsionRotorModel::Step.
struct PropulsionInput
{
  /// \brief Normalized throttle command in [0, 1].
  double cmd_throttle{0.0};

  /// \brief True if a new command message arrived on this step.
  bool has_new_cmd{false};

  /// \brief Current battery voltage [V].
  double battery_voltage{12.6};

  /// \brief Air density [kg/m^3].
  double rho{1.2041};

  /// \brief Air-relative velocity at rotor disk in FRD frame [m/s].
  Vec3 v_disk_frd{};

  /// \brief Thrust unit axis in FRD frame.
  Vec3 axis_frd{1.0, 0.0, 0.0};

  /// \brief Rotor disk center position in FRD frame [m].
  Vec3 disk_pos_frd{};

  /// \brief Unified airframe reference point cp in FRD frame [m].
  Vec3 cp_frd{};

  /// \brief Current simulation time [s].
  double sim_time_s{0.0};

  /// \brief Simulation timestep [s] (<= 0 indicates paused / no advance).
  double dt_s{0.0};
};

/// \brief Per-step output from PropulsionRotorModel::Step.
struct PropulsionOutput
{
  double u_delayed{0.0};
  double u_slewed{0.0};
  double voltage_ratio{1.0};
  double thrust_static{0.0};
  double effective_thrust{0.0};
  double omega{0.0};
  double omega_dot{0.0};
  double axial_inflow{0.0};
  double v_pitch_eff{0.0};
  bool cmd_timed_out{false};

  /// \brief In-plane momentum drag force (H-force) in FRD [N].
  Vec3 force_h_frd{};

  /// \brief Total propulsion force at disk (T * axis + F_H) in FRD [N].
  Vec3 force_prop_frd{};

  /// \brief Reaction + inertial shaft torque in FRD [N*m].
  Vec3 torque_prop_frd{};

  /// \brief Total propulsion wrench transferred to unified cp in FRD.
  Wrench wrench_at_cp{};
};

/// \brief Shared pure C++17 motor & propeller dynamics model.
class PropulsionRotorModel
{
  /// \brief Advance propulsion dynamics by dt_s and compute propulsion wrench.
  /// If _input.dt_s <= 0, dynamic states are not advanced and omega_dot = 0.
  public: static PropulsionOutput Step(
      const PropulsionConfig &_cfg,
      PropulsionState &_state,
      const PropulsionInput &_input);
};

}  // namespace aero
}  // namespace ardupilot_gazebo

#endif  // AERO_PROPULSIONROTORMODEL_HH_
