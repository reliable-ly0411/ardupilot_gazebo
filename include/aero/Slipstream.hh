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

#ifndef AERO_SLIPSTREAM_HH_
#define AERO_SLIPSTREAM_HH_

#include "aero/Types.hh"

namespace ardupilot_gazebo
{
namespace aero
{

/// \brief Computed slipstream diagnostics and local air-relative velocity.
struct SlipstreamResult
{
  /// \brief Non-negative axial inflow speed at the disk [m/s].
  double axial_inflow{0.0};

  /// \brief Far-wake Rankine-Froude velocity increment [m/s].
  double dv_inf{0.0};

  /// \brief Downstream development factor k_d in [0.5, 1.0].
  double k_d{1.0};

  /// \brief Effective slipstream increment (wake_eff * k_d * dv_inf) [m/s].
  double dv_s{0.0};

  /// \brief Tilt wake alignment factor in [0, 1] (cos of angle between live
  /// thrust axis and nominal blowing axis; 1.0 for fixed-axis propellers).
  double wake_alignment{1.0};

  /// \brief Local air-relative velocity vector in FRD frame [m/s].
  Vec3 v_local_frd{};
};

/// \brief Rankine-Froude momentum slipstream and optional swirl velocity model.
class Slipstream
{
  /// \brief Compute far-wake induced velocity increment dV_inf [m/s].
  /// Returns 0 if thrust <= 0, rho <= 0, or prop_radius <= 0.
  public: static double ComputeFarWakeIncrement(
      double _axialInflow,
      double _thrust,
      double _rho,
      double _propRadius);

  /// \brief Compute downstream development factor k_d.
  /// If downstream_distance <= 0 or prop_radius <= 0, returns 1.0.
  /// Otherwise returns 0.5 * (1 + x_d / sqrt(x_d^2 + R^2)).
  public: static double ComputeDevelopmentFactor(
      double _downstreamDistance,
      double _propRadius);

  /// \brief Compute local FRD air-relative velocity in a propeller slipstream.
  /// \param[in] _vAirCpFrd Freestream air-relative velocity at reference cp.
  /// \param[in] _vAirDiskFrd Freestream air-relative velocity at prop disk.
  /// \param[in] _prop Static propeller configuration.
  /// \param[in] _thrust Effective thrust [N].
  /// \param[in] _rho Air density [kg/m^3].
  /// \param[in] _downstreamOverride Optional x_d override (<0 uses prop x_d).
  /// \param[in] _axisOverrideFrd Optional dynamic thrust axis override.
  public: static SlipstreamResult Compute(
      const Vec3 &_vAirCpFrd,
      const Vec3 &_vAirDiskFrd,
      const PropellerConfig &_prop,
      double _thrust,
      double _rho,
      double _downstreamOverride = -1.0,
      const Vec3 *_axisOverrideFrd = nullptr);
};

}  // namespace aero
}  // namespace ardupilot_gazebo

#endif  // AERO_SLIPSTREAM_HH_
