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

#include "AdvancedLiftDragPropwashStatus.hh"

#include <gz/msgs/stringmsg.pb.h>

#include <atomic>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{
namespace advanced_lift_drag_detail
{

namespace
{

std::string EscapeJson(const std::string &_s)
{
  std::string out;
  out.reserve(_s.size());
  for (char c : _s)
  {
    if (c == '"' || c == '\\')
    {
      out.push_back('\\');
    }
    out.push_back(c);
  }
  return out;
}

void AppendJsonNumber(std::ostringstream &_oss, double _v)
{
  if (std::isfinite(_v))
  {
    _oss << _v;
  }
  else
  {
    _oss << "null";
  }
}

void AppendVec3Json(
    std::ostringstream &_oss,
    const ardupilot_gazebo::aero::Vec3 &_v)
{
  _oss << "[";
  AppendJsonNumber(_oss, _v.x);
  _oss << ",";
  AppendJsonNumber(_oss, _v.y);
  _oss << ",";
  AppendJsonNumber(_oss, _v.z);
  _oss << "]";
}

}  // namespace

//////////////////////////////////////////////////
std::string SerializeStatusJson(
    double _simTimeSec,
    double _batteryVoltage,
    const PluginData &_data,
    const ardupilot_gazebo::aero::AeroOutput &_aeroOut,
    const ardupilot_gazebo::aero::Wrench &_propWrench,
    const ardupilot_gazebo::aero::Wrench &_totalWrench)
{
  const uint64_t battRxCount = _data.voltageRx
      ? _data.voltageRx->rxCount.load(std::memory_order_relaxed)
      : 0;
  const uint64_t battRejectedCount = _data.voltageRx
      ? _data.voltageRx->rejectedCount.load(std::memory_order_relaxed)
      : 0;

  std::ostringstream oss;
  oss << std::setprecision(9);
  oss << "{\"sim_time_s\":";
  AppendJsonNumber(oss, _simTimeSec);
  oss << ",\"sim_step\":" << _data.simStep
      << ",\"battery_voltage\":";
  AppendJsonNumber(oss, _batteryVoltage);
  oss << ",\"battery_rx_count\":" << battRxCount
      << ",\"battery_rejected_count\":" << battRejectedCount
      << ",\"battery_has_msg\":" << (_data.batteryHasMsg ? "true" : "false")
      << ",\"battery_last_sim_time_s\":";
  AppendJsonNumber(oss, _data.batteryLastCmdSimTimeSec);
  oss << ",\"alpha_rad\":";
  AppendJsonNumber(oss, _aeroOut.alpha);
  oss << ",\"beta_rad\":";
  AppendJsonNumber(oss, _aeroOut.beta);
  oss << ",\"q_inf_pa\":";
  AppendJsonNumber(oss, _aeroOut.q_inf);
  oss << ",\"propellers\":[";

  for (size_t j = 0; j < _data.propellerRuntimes.size(); ++j)
  {
    if (j > 0)
    {
      oss << ",";
    }
    const auto &cfg = _data.params.propellers[j];
    const auto &rt = _data.propellerRuntimes[j];
    const uint64_t rxCount =
        rt.rx ? rt.rx->rxCount.load(std::memory_order_relaxed) : 0;
    const uint64_t rejectedCount =
        rt.rx ? rt.rx->rejectedCount.load(std::memory_order_relaxed) : 0;
    const bool hasCmd = (rt.mode == PropellerMode::Builtin)
        ? rt.propState.has_cmd
        : rt.hasCmd;
    const double lastCmdTime = (rt.mode == PropellerMode::Builtin)
        ? rt.propState.last_cmd_time_s
        : rt.lastCmdSimTimeSec;
    const double wakeAlign = (j < _aeroOut.propeller_diags.size())
        ? _aeroOut.propeller_diags[j].wake_alignment
        : 1.0;
    const double dvS = (j < _aeroOut.propeller_diags.size())
        ? _aeroOut.propeller_diags[j].dv_s
        : 0.0;

    oss << "{\"name\":\"" << EscapeJson(cfg.name) << "\""
        << ",\"mode\":\"" << PropellerModeName(rt.mode) << "\""
        << ",\"rx_count\":" << rxCount
        << ",\"rejected_count\":" << rejectedCount
        << ",\"has_cmd\":" << (hasCmd ? "true" : "false")
        << ",\"cmd_timed_out\":" << (rt.lastCmdTimedOut ? "true" : "false")
        << ",\"last_cmd_sim_time_s\":";
    AppendJsonNumber(oss, lastCmdTime);
    oss << ",\"cmd_value\":";
    AppendJsonNumber(oss, rt.activeCmd);
    oss << ",\"effective_thrust_N\":";
    AppendJsonNumber(oss, rt.lastEffectiveThrust);
    oss << ",\"thrust_static_N\":";
    AppendJsonNumber(oss, rt.lastThrustStatic);
    oss << ",\"omega_rad_s\":";
    AppendJsonNumber(oss, rt.lastOmega);
    oss << ",\"wake_alignment\":";
    AppendJsonNumber(oss, wakeAlign);
    oss << ",\"dv_s_mps\":";
    AppendJsonNumber(oss, dvS);
    oss << "}";
  }

  oss << "],\"control_surfaces\":[";
  for (size_t i = 0; i < _data.controlRuntimes.size(); ++i)
  {
    if (i > 0)
    {
      oss << ",";
    }
    const auto &cfg = _data.params.control_surfaces[i];
    const auto &crt = _data.controlRuntimes[i];
    const uint64_t rxCount =
        crt.rx ? crt.rx->rxCount.load(std::memory_order_relaxed) : 0;
    const uint64_t rejectedCount =
        crt.rx ? crt.rx->rejectedCount.load(std::memory_order_relaxed) : 0;
    const bool hasCmd = (crt.mode == ActuatorMode::BuiltinActuator)
        ? crt.actState.has_cmd
        : false;
    const bool cmdTimedOut = (crt.mode == ActuatorMode::BuiltinActuator)
        ? crt.lastCmdTimedOut
        : false;
    const double lastCmdTime = (crt.mode == ActuatorMode::BuiltinActuator)
        ? crt.actState.last_cmd_time_s
        : 0.0;

    oss << "{\"name\":\"" << EscapeJson(cfg.name) << "\""
        << ",\"mode\":\"" << ActuatorModeName(crt.mode) << "\""
        << ",\"rx_count\":" << rxCount
        << ",\"rejected_count\":" << rejectedCount
        << ",\"has_cmd\":" << (hasCmd ? "true" : "false")
        << ",\"cmd_timed_out\":" << (cmdTimedOut ? "true" : "false")
        << ",\"last_cmd_sim_time_s\":";
    AppendJsonNumber(oss, lastCmdTime);
    oss << ",\"cmd_rad\":";
    AppendJsonNumber(oss, crt.lastCmdRad);
    oss << ",\"actual_rad\":";
    AppendJsonNumber(oss, crt.lastActualRad);
    oss << "}";
  }

  oss << "],\"aero_base_force_frd\":";
  AppendVec3Json(oss, _aeroOut.base.force);
  oss << ",\"aero_base_torque_frd\":";
  AppendVec3Json(oss, _aeroOut.base.torque);
  oss << ",\"ctrl_slip_force_frd\":";
  AppendVec3Json(oss, _aeroOut.control_slipstream_delta.force);
  oss << ",\"ctrl_slip_torque_frd\":";
  AppendVec3Json(oss, _aeroOut.control_slipstream_delta.torque);
  oss << ",\"wing_slip_force_frd\":";
  AppendVec3Json(oss, _aeroOut.wing_slipstream_delta.force);
  oss << ",\"wing_slip_torque_frd\":";
  AppendVec3Json(oss, _aeroOut.wing_slipstream_delta.torque);
  oss << ",\"propulsion_force_frd\":";
  AppendVec3Json(oss, _propWrench.force);
  oss << ",\"propulsion_torque_frd\":";
  AppendVec3Json(oss, _propWrench.torque);
  oss << ",\"total_force_frd\":";
  AppendVec3Json(oss, _totalWrench.force);
  oss << ",\"total_torque_frd\":";
  AppendVec3Json(oss, _totalWrench.torque);
  oss << "}";

  return oss.str();
}

//////////////////////////////////////////////////
void MaybePublishStatus(
    double _simTimeSec,
    double _batteryVoltage,
    PluginData &_data,
    const ardupilot_gazebo::aero::AeroOutput &_aeroOut,
    const ardupilot_gazebo::aero::Wrench &_propWrench,
    const ardupilot_gazebo::aero::Wrench &_totalWrench)
{
  if (_data.statusTopic.empty() || !_data.statusPub)
  {
    return;
  }

  const bool shouldPublish =
      (_data.statusRateHz <= 0.0) ||
      (_data.lastStatusPubSimTimeSec < 0.0) ||
      ((_simTimeSec - _data.lastStatusPubSimTimeSec) >=
          (1.0 / _data.statusRateHz) - 1e-9);
  if (!shouldPublish)
  {
    return;
  }
  _data.lastStatusPubSimTimeSec = _simTimeSec;

  msgs::StringMsg msg;
  msg.set_data(SerializeStatusJson(
      _simTimeSec, _batteryVoltage, _data,
      _aeroOut, _propWrench, _totalWrench));
  _data.statusPub.Publish(msg);
}

}  // namespace advanced_lift_drag_detail
}  // namespace systems
}
}  // namespace sim
}  // namespace gz
