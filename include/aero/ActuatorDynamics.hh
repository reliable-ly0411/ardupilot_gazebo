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

#ifndef AERO_ACTUATORDYNAMICS_HH_
#define AERO_ACTUATORDYNAMICS_HH_

#include <deque>
#include <utility>

#include "aero/MathTypes.hh"

namespace ardupilot_gazebo
{
namespace aero
{

/// \brief Control-surface servo actuator configuration (strict SI radians).
struct ActuatorConfig
{
  /// \brief Initial and reset deflection angle [rad].
  double init_angle{0.0};

  /// \brief Mechanical lower deflection limit [rad].
  double min_angle{-kPi};

  /// \brief Mechanical upper deflection limit [rad].
  double max_angle{kPi};

  /// \brief Pure transport/processing delay [s] (<= 0 disables).
  double delay{0.0};

  /// \brief Maximum angular slew rate [rad/s] (<= 0 disables).
  double max_rate{0.0};

  /// \brief First-order lag time constant [s] (<= 0 instantaneous).
  double time_constant{0.0};

  /// \brief Command deadband half-width [rad] (<= 0 disables).
  /// Commands within deadband of the current slewed target hold position.
  double deadband{0.0};

  /// \brief Command timeout [s] (<= 0 holds last valid command).
  double cmd_timeout{0.0};

  /// \brief If true, return to init_angle on timeout; else hold last command.
  bool timeout_return_to_init{true};
};

/// \brief Mutable per-servo actuator state.
struct ActuatorState
{
  /// \brief Time-stamped transport delay queue of (sim_time_s, cmd_rad).
  std::deque<std::pair<double, double>> delay_queue;

  /// \brief Command after pure transport delay [rad].
  double cmd_delayed{0.0};

  /// \brief Angle after slew-rate limiter [rad].
  double slewed_angle{0.0};

  /// \brief Actual physical deflection after first-order lag & clamp [rad].
  double actual_angle{0.0};

  /// \brief Whether any command has been received since initialization/reset.
  bool has_cmd{false};

  /// \brief Simulation time of most recent command [s].
  double last_cmd_time_s{0.0};

  /// \brief Most recently latched command [rad].
  double active_cmd{0.0};

  /// \brief Reset all state to _initAngle.
  void Reset(double _initAngle = 0.0)
  {
    delay_queue.clear();
    cmd_delayed = _initAngle;
    slewed_angle = _initAngle;
    actual_angle = _initAngle;
    has_cmd = false;
    last_cmd_time_s = 0.0;
    active_cmd = _initAngle;
  }
};

/// \brief Per-step output from ActuatorDynamics::Step.
struct ActuatorOutput
{
  /// \brief Limited command before transport delay [rad], including pauses.
  double cmd_effective{0.0};
  double cmd_delayed{0.0};
  double slewed_angle{0.0};
  double actual_angle{0.0};
  bool cmd_timed_out{false};
};

/// \brief Pure C++17 4-stage control surface actuator model:
///   1. Pure transport delay
///   2. Command deadband & slew-rate saturation
///   3. Exact discrete first-order lag
///   4. Mechanical travel limits
class ActuatorDynamics
{
  /// \brief Advance actuator dynamics by _dtS seconds.
  /// If _dtS <= 0, internal state is NOT advanced.
  public: static ActuatorOutput Step(
      const ActuatorConfig &_cfg,
      ActuatorState &_state,
      double _cmdRad,
      bool _hasNewCmd,
      double _simTimeS,
      double _dtS);
};

}  // namespace aero
}  // namespace ardupilot_gazebo

#endif  // AERO_ACTUATORDYNAMICS_HH_
