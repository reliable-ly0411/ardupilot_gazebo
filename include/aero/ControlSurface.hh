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

#ifndef AERO_CONTROLSURFACE_HH_
#define AERO_CONTROLSURFACE_HH_

#include "aero/Types.hh"

namespace ardupilot_gazebo
{
namespace aero
{

/// \brief Dimensionless aerodynamic coefficient increments from a control
/// surface.
struct ControlCoeffs
{
  double dCL{0.0};
  double dCD{0.0};
  double dCY{0.0};
  double dCell{0.0};
  double dCem{0.0};
  double dCen{0.0};
  double eta_stall{1.0};
  double dCD_quad{0.0};
};

/// \brief Shared airframe reference geometry, density, stall, and envelope
/// parameters for control surface wrench evaluation.
struct ControlSurfaceContext
{
  double rho{1.2041};
  double area{1.0};
  double mac{0.0};
  double span{0.0};
  double alpha_stall{kPi * 0.5};
  double M{15.0};
  bool full_envelope_mode{false};
};

/// \brief Per-control-surface aerodynamic coefficient and wrench evaluator.
/// All internal deflections and derivatives use strict SI radians.
class ControlSurfaceModel
{
  /// \brief Compute local stall effectiveness factor eta_stall in [0, 1].
  public: static double ComputeStallEffectiveness(
      double _alpha,
      double _alphaStall,
      double _M,
      double _postStallEffectiveness);

  /// \brief Compute dimensionless control surface coefficient increments using
  /// a single angle _alpha for both stall attenuation and adverse yaw.
  public: static ControlCoeffs ComputeCoeffs(
      const ControlSurfaceConfig &_cfg,
      double _deltaRad,
      double _alpha,
      double _alphaStall,
      double _M,
      double _weight = 1.0);

  /// \brief Compute dimensionless control surface coefficient increments with
  /// separate stall misalignment angle _stallAngle (e.g. 3D gamma) and smooth
  /// adverse-yaw angle proxy _alphaAdverseYaw (e.g. v_z / v_mag).
  public: static ControlCoeffs ComputeCoeffsWithStallAngle(
      const ControlSurfaceConfig &_cfg,
      double _deltaRad,
      double _stallAngle,
      double _alphaAdverseYaw,
      double _alphaStall,
      double _M,
      double _weight = 1.0);

  /// \brief Compute control surface wrench H_i(V, delta) in FRD about cp.
  /// Returns zero wrench if speed <= kMinSpeedEps or weight <= 0.
  /// When _ctx.full_envelope_mode is true, uses 3D spherical gamma for stall
  /// attenuation, v_z / v_mag for Cen_ctrl_alpha, q_ld for lift/drag, and
  /// q_tot for sideforce and moments.
  public: static Wrench ComputeWrench(
      const ControlSurfaceConfig &_cfg,
      double _deltaRad,
      const Vec3 &_vAirFrd,
      const ControlSurfaceContext &_ctx,
      double _weight = 1.0);
};

}  // namespace aero
}  // namespace ardupilot_gazebo

#endif  // AERO_CONTROLSURFACE_HH_
