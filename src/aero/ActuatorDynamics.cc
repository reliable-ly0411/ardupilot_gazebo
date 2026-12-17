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

#include "aero/ActuatorDynamics.hh"

#include <algorithm>
#include <cmath>

namespace ardupilot_gazebo
{
namespace aero
{

//////////////////////////////////////////////////
ActuatorOutput ActuatorDynamics::Step(
    const ActuatorConfig &_cfg,
    ActuatorState &_state,
    double _cmdRad,
    bool _hasNewCmd,
    double _simTimeS,
    double _dtS)
{
  ActuatorOutput out;

  const double min_a = std::min(_cfg.min_angle, _cfg.max_angle);
  const double max_a = std::max(_cfg.min_angle, _cfg.max_angle);

  // 暂停时只读已锁存的命令，超时与限幅规则和运行时一致。
  const bool advance = _dtS > 0.0;
  if (advance && _hasNewCmd)
  {
    _state.has_cmd = true;
    _state.last_cmd_time_s = _simTimeS;
    _state.active_cmd = _cmdRad;
  }

  out.cmd_timed_out = _state.has_cmd && _cfg.cmd_timeout > 0.0 &&
      (_simTimeS - _state.last_cmd_time_s) > _cfg.cmd_timeout;
  const bool use_init = !_state.has_cmd ||
      (out.cmd_timed_out && _cfg.timeout_return_to_init);
  const double cmd_eff = std::clamp(
      use_init ? _cfg.init_angle : _state.active_cmd, min_a, max_a);
  out.cmd_effective = cmd_eff;

  if (!advance)
  {
    out.cmd_delayed = _state.cmd_delayed;
    out.slewed_angle = _state.slewed_angle;
    out.actual_angle = _state.actual_angle;
    return out;
  }

  // Stage 1: Pure transport delay.
  if (_cfg.delay > 0.0)
  {
    _state.delay_queue.emplace_back(_simTimeS, cmd_eff);
    const double release_time = _simTimeS - _cfg.delay + 1e-12;
    while (!_state.delay_queue.empty() &&
           _state.delay_queue.front().first <= release_time)
    {
      _state.cmd_delayed = _state.delay_queue.front().second;
      _state.delay_queue.pop_front();
    }
  }
  else
  {
    _state.delay_queue.clear();
    _state.cmd_delayed = cmd_eff;
  }

  // Stage 2: Command deadband + slew-rate saturation.
  double target = _state.cmd_delayed;
  if (_cfg.deadband > 0.0 &&
      std::abs(target - _state.slewed_angle) <= _cfg.deadband)
  {
    target = _state.slewed_angle;
  }

  if (_cfg.max_rate > 0.0)
  {
    const double max_step = _cfg.max_rate * _dtS;
    const double step = std::clamp(
        target - _state.slewed_angle, -max_step, max_step);
    _state.slewed_angle += step;
  }
  else
  {
    _state.slewed_angle = target;
  }
  _state.slewed_angle = std::clamp(_state.slewed_angle, min_a, max_a);

  // Stage 3: Exact discrete first-order lag.
  double next_angle = _state.slewed_angle;
  if (_cfg.time_constant > 0.0)
  {
    const double alpha = 1.0 - std::exp(-_dtS / _cfg.time_constant);
    next_angle = _state.actual_angle +
        alpha * (_state.slewed_angle - _state.actual_angle);
  }

  // Stage 4: Mechanical travel limits.
  _state.actual_angle = std::clamp(next_angle, min_a, max_a);

  out.cmd_delayed = _state.cmd_delayed;
  out.slewed_angle = _state.slewed_angle;
  out.actual_angle = _state.actual_angle;
  return out;
}

}  // namespace aero
}  // namespace ardupilot_gazebo
