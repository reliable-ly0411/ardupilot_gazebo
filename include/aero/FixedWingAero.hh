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

#ifndef AERO_FIXEDWINGAERO_HH_
#define AERO_FIXEDWINGAERO_HH_

#include "aero/Types.hh"

namespace ardupilot_gazebo
{
namespace aero
{

/// \brief Whole-airframe 6-DoF fixed-wing aerodynamics with local delta-load
/// propeller slipstream coupling (zero external dependencies).
class FixedWingAero
{
  /// \brief Compute full aerodynamic wrench in FRD frame about unified cp.
  /// Uses delta-load superposition:
  ///   W_total = W_base(V_air)
  ///           + sum_i [ H_i(V_local_surf, delta_i) - H_i(V_air, delta_i) ]
  ///           + sum_j [ W_wing_j(V_local_j) - W_wing_j(V_air) ] (transferred
  ///             from immersed_cp_j to unified cp).
  public: static AeroOutput Compute(
      const FixedWingParams &_params,
      const AeroState &_state);

  /// \brief Compute steady wing/airframe-only wrench (no control surfaces, no
  /// body angular-rate damping) weighted by _weight for delta-load evaluation.
  public: static Wrench ComputeWingSteadyWrench(
      const FixedWingParams &_params,
      const Vec3 &_vAirFrd,
      double _weight,
      double _span,
      double _mac);
};

}  // namespace aero
}  // namespace ardupilot_gazebo

#endif  // AERO_FIXEDWINGAERO_HH_
