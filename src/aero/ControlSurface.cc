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

#include "aero/ControlSurface.hh"

#include <algorithm>
#include <cmath>

namespace ardupilot_gazebo
{
namespace aero
{

//////////////////////////////////////////////////
double ControlSurfaceModel::ComputeStallEffectiveness(
    double _alpha,
    double _alphaStall,
    double _M,
    double _postStallEffectiveness)
{
  const double sigma = ComputeStallSigmoid(_alpha, _alphaStall, _M);
  return (1.0 - sigma) + sigma * _postStallEffectiveness;
}

//////////////////////////////////////////////////
ControlCoeffs ControlSurfaceModel::ComputeCoeffs(
    const ControlSurfaceConfig &_cfg,
    double _deltaRad,
    double _alpha,
    double _alphaStall,
    double _M,
    double _weight)
{
  return ComputeCoeffsWithStallAngle(
      _cfg, _deltaRad, _alpha, _alpha, _alphaStall, _M, _weight);
}

//////////////////////////////////////////////////
ControlCoeffs ControlSurfaceModel::ComputeCoeffsWithStallAngle(
    const ControlSurfaceConfig &_cfg,
    double _deltaRad,
    double _stallAngle,
    double _alphaAdverseYaw,
    double _alphaStall,
    double _M,
    double _weight)
{
  ControlCoeffs out;
  if (_weight <= 0.0)
  {
    return out;
  }

  const double eta = ComputeStallEffectiveness(
      _stallAngle, _alphaStall, _M, _cfg.post_stall_effectiveness);
  const double delta_eff = _cfg.direction * _deltaRad;
  const double cd_quad = std::max(0.0, _cfg.CD_ctrl_quad) *
      delta_eff * delta_eff;

  out.eta_stall = eta;
  out.dCD_quad = _weight * cd_quad;
  out.dCL = _weight * eta * _cfg.CL_ctrl_rad * delta_eff;
  out.dCD = _weight * (eta * _cfg.CD_ctrl_rad * delta_eff + cd_quad);
  out.dCY = _weight * eta * _cfg.CY_ctrl_rad * delta_eff;
  out.dCell = _weight * eta * _cfg.Cell_ctrl_rad * delta_eff;
  out.dCem = _weight * eta * _cfg.Cem_ctrl_rad * delta_eff;
  out.dCen = _weight * eta *
      (_cfg.Cen_ctrl_rad + _cfg.Cen_ctrl_alpha * _alphaAdverseYaw) * delta_eff;
  return out;
}

//////////////////////////////////////////////////
Wrench ControlSurfaceModel::ComputeWrench(
    const ControlSurfaceConfig &_cfg,
    double _deltaRad,
    const Vec3 &_vAirFrd,
    const ControlSurfaceContext &_ctx,
    double _weight)
{
  Wrench w;
  if (_weight <= 0.0)
  {
    return w;
  }

  const double v_mag = _vAirFrd.Norm();
  const double speed_ld = std::hypot(_vAirFrd.x, _vAirFrd.z);
  const bool active = _ctx.full_envelope_mode
      ? (v_mag > kMinSpeedEps)
      : (speed_ld > kMinSpeedEps);
  if (!active)
  {
    return w;
  }

  const bool has_ld = (speed_ld > kMinSpeedEps);
  const Vec3 stab_x = has_ld
      ? Vec3(_vAirFrd.x / speed_ld, 0.0, _vAirFrd.z / speed_ld)
      : Vec3(1.0, 0.0, 0.0);
  const Vec3 stab_y(0.0, 1.0, 0.0);
  const Vec3 stab_z = stab_x.Cross(stab_y);

  const double q_ld = 0.5 * _ctx.rho * speed_ld * speed_ld;
  const double q_tot = _ctx.full_envelope_mode
      ? (0.5 * _ctx.rho * v_mag * v_mag)
      : q_ld;

  ControlCoeffs c;
  if (_ctx.full_envelope_mode)
  {
    const double v_yz = std::hypot(_vAirFrd.y, _vAirFrd.z);
    const double gamma = std::atan2(v_yz, _vAirFrd.x);
    const double alpha_smooth = _vAirFrd.z / v_mag;
    c = ComputeCoeffsWithStallAngle(
        _cfg, _deltaRad, gamma, alpha_smooth,
        _ctx.alpha_stall, _ctx.M, _weight);
  }
  else
  {
    const double alpha = std::atan2(_vAirFrd.z, _vAirFrd.x);
    c = ComputeCoeffs(
        _cfg, _deltaRad, alpha, _ctx.alpha_stall, _ctx.M, _weight);
  }

  // Enforce non-negative local flow-aligned drag in slipstream delta
  // evaluation so signed linear AVL trim derivatives cannot create spurious
  // forward thrust at low freestream speed while preserving quadratic drag.
  const double dcd_local = std::max(c.dCD_quad, c.dCD);

  const Vec3 lift = (c.dCL * q_ld * _ctx.area) * (-stab_z);
  const Vec3 drag = (dcd_local * q_ld * _ctx.area) * (-stab_x);
  const Vec3 side = (c.dCY * q_tot * _ctx.area) * stab_y;

  w.force = lift + drag + side;
  w.torque = Vec3(
      c.dCell * q_tot * _ctx.area * _ctx.span,
      c.dCem * q_tot * _ctx.area * _ctx.mac,
      c.dCen * q_tot * _ctx.area * _ctx.span);
  return w;
}

}  // namespace aero
}  // namespace ardupilot_gazebo
