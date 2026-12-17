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

#include "aero/Slipstream.hh"

#include <algorithm>
#include <cmath>

namespace ardupilot_gazebo
{
namespace aero
{

//////////////////////////////////////////////////
double Slipstream::ComputeFarWakeIncrement(
    double _axialInflow,
    double _thrust,
    double _rho,
    double _propRadius)
{
  if (_thrust <= 0.0 || _rho <= 0.0 || _propRadius <= 0.0)
  {
    return 0.0;
  }

  const double v_a = std::max(0.0, _axialInflow);
  const double disk_area = kPi * _propRadius * _propRadius;
  const double disc = v_a * v_a + (2.0 * _thrust) / (_rho * disk_area);
  return std::sqrt(std::max(0.0, disc)) - v_a;
}

//////////////////////////////////////////////////
double Slipstream::ComputeDevelopmentFactor(
    double _downstreamDistance,
    double _propRadius)
{
  if (_downstreamDistance <= 0.0 || _propRadius <= 0.0)
  {
    return 1.0;
  }

  const double denom = std::hypot(_downstreamDistance, _propRadius);
  return 0.5 * (1.0 + _downstreamDistance / denom);
}

//////////////////////////////////////////////////
SlipstreamResult Slipstream::Compute(
    const Vec3 &_vAirCpFrd,
    const Vec3 &_vAirDiskFrd,
    const PropellerConfig &_prop,
    double _thrust,
    double _rho,
    double _downstreamOverride,
    const Vec3 *_axisOverrideFrd)
{
  SlipstreamResult res;
  res.v_local_frd = _vAirCpFrd;

  const Vec3 raw_axis = (_axisOverrideFrd != nullptr)
      ? *_axisOverrideFrd
      : _prop.axis_frd;
  const Vec3 axis = raw_axis.Normalized();
  if (axis.NormSq() <= 1e-12)
  {
    return res;
  }

  if (_axisOverrideFrd != nullptr)
  {
    const Vec3 ref_axis = _prop.axis_frd.Normalized();
    if (ref_axis.NormSq() > 1e-12)
    {
      const double cos_align = axis.Dot(ref_axis);
      res.wake_alignment = (cos_align <= 1e-12)
          ? 0.0
          : std::clamp(cos_align, 0.0, 1.0);
    }
  }

  res.axial_inflow = std::max(0.0, _vAirDiskFrd.Dot(axis));
  res.dv_inf = ComputeFarWakeIncrement(
      res.axial_inflow, _thrust, _rho, _prop.prop_radius);

  const double x_d = (_downstreamOverride >= 0.0)
      ? _downstreamOverride
      : _prop.downstream_distance;
  res.k_d = ComputeDevelopmentFactor(x_d, _prop.prop_radius);

  const double wake_eff = std::max(0.0, _prop.wake_efficiency);
  res.dv_s = wake_eff * res.k_d * res.dv_inf;

  if (res.dv_s <= 0.0)
  {
    return res;
  }

  const Vec3 swirl_vel(
      0.0,
      _prop.turning_direction * _prop.swirl_factor * res.dv_s,
      0.0);
  res.v_local_frd = _vAirCpFrd + res.dv_s * axis - swirl_vel;
  return res;
}

}  // namespace aero
}  // namespace ardupilot_gazebo
