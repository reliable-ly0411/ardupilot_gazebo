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

#ifndef AERO_TYPES_HH_
#define AERO_TYPES_HH_

#include <string>
#include <vector>

#include "aero/MathTypes.hh"

namespace ardupilot_gazebo
{
namespace aero
{

/// \brief Static propeller geometry & slipstream configuration in FRD frame.
struct PropellerConfig
{
  std::string name;

  /// \brief Propeller radius [m] (half of SDF propeller_diameter).
  double prop_radius{0.0};

  /// \brief Propeller disk position in FRD frame relative to link origin [m].
  Vec3 position_frd{};

  /// \brief Propeller thrust axis unit vector in FRD frame.
  Vec3 axis_frd{1.0, 0.0, 0.0};

  /// \brief Local aerodynamic reference point for immersed wing delta in FRD
  /// relative to link origin [m]. Zero denotes the link origin.
  /// The SDF loader uses cp_frd when `<immersed_cp>` is omitted.
  /// C++ 直接调用时，若要消除附加力臂，显式设置
  /// `prop.immersed_cp_frd = params.cp_frd;`。
  Vec3 immersed_cp_frd{};

  /// \brief Fraction of main wing area immersed in this propeller slipstream.
  /// 例如 0.2 表示全翼面积的 20% 受该桨影响，0 关闭此项。
  double wing_immersion{0.0};

  /// \brief Downstream distance from disk to immersed wing [m] (<=0 => k_d=1).
  double downstream_distance{0.0};

  /// \brief Viscous wake efficiency factor in [0, 1].
  double wake_efficiency{1.0};

  /// \brief Turning direction using right-hand rule about +axis_frd:
  /// +1.0 for ccw (from ahead of disk looking aft), -1.0 for cw.
  double turning_direction{1.0};

  /// \brief Swirl velocity ratio k_swirl (0.0 disables swirl).
  double swirl_factor{0.0};
};

/// \brief Per-step propeller runtime state.
struct PropellerState
{
  /// \brief Effective propeller thrust [N].
  double effective_thrust{0.0};

  /// \brief Optional dynamic thrust axis override (for tiltrotors).
  bool override_axis{false};
  Vec3 axis_frd{1.0, 0.0, 0.0};
};

/// \brief Control surface configuration (all internal derivatives per radian).
struct ControlSurfaceConfig
{
  std::string name;

  /// \brief Deflection sign convention (+1 or -1).
  double direction{1.0};

  /// \brief Linear control derivatives in strict SI [1/rad].
  double CD_ctrl_rad{0.0};
  double CY_ctrl_rad{0.0};
  double CL_ctrl_rad{0.0};
  double Cell_ctrl_rad{0.0};
  double Cem_ctrl_rad{0.0};
  double Cen_ctrl_rad{0.0};

  /// \brief Non-negative quadratic parasitic drag coefficient [1/rad^2].
  double CD_ctrl_quad{0.0};

  /// \brief Residual post-stall control effectiveness factor in [0, 1].
  double post_stall_effectiveness{1.0};

  /// \brief Angle-of-attack dependent adverse yaw derivative [1/rad^2].
  double Cen_ctrl_alpha{0.0};

  /// \brief Index into FixedWingParams::propellers (-1 if unbound).
  int propeller_index{-1};

  /// \brief Fraction of control surface immersed in slipstream [0, 1].
  /// 例如 0.85 表示舵面有 85% 受滑流影响，0 恢复基线。
  double propwash_factor{0.0};

  /// \brief Optional downstream distance override [m] (<0 inherits propeller).
  double downstream_distance{-1.0};

  /// \brief Convert legacy AVL per-degree derivatives into internal per-radian
  /// storage at the load boundary.
  void SetDerivativesFromPerDegree(
      double _cdDeg, double _cyDeg, double _clDeg,
      double _cellDeg, double _cemDeg, double _cenDeg)
  {
    CD_ctrl_rad = _cdDeg * kRadToDeg;
    CY_ctrl_rad = _cyDeg * kRadToDeg;
    CL_ctrl_rad = _clDeg * kRadToDeg;
    Cell_ctrl_rad = _cellDeg * kRadToDeg;
    Cem_ctrl_rad = _cemDeg * kRadToDeg;
    Cen_ctrl_rad = _cenDeg * kRadToDeg;
  }
};

/// \brief Whole-airframe 6-DoF aerodynamic parameters (strict SI, FRD frame).
struct FixedWingParams
{
  // Zero-alpha coefficients
  double CL0{0.0};
  double CD0{0.0};
  double Cem0{0.0};

  // Alpha derivatives [1/rad]
  double CLa{0.0};
  double CYa{0.0};
  double Cella{0.0};
  double Cema{0.0};
  double Cena{0.0};

  // Beta derivatives [1/rad]
  double CLb{0.0};
  double CYb{0.0};
  double Cellb{0.0};
  double Cemb{0.0};
  double Cenb{0.0};

  // Non-dimensional roll-rate (p) derivatives
  double CDp{0.0};
  double CYp{0.0};
  double CLp{0.0};
  double Cellp{0.0};
  double Cemp{0.0};
  double Cenp{0.0};

  // Non-dimensional pitch-rate (q) derivatives
  double CDq{0.0};
  double CYq{0.0};
  double CLq{0.0};
  double Cellq{0.0};
  double Cemq{0.0};
  double Cenq{0.0};

  // Non-dimensional yaw-rate (r) derivatives
  double CDr{0.0};
  double CYr{0.0};
  double CLr{0.0};
  double Cellr{0.0};
  double Cemr{0.0};
  double Cenr{0.0};

  // Stall & full-envelope parameters
  double alpha_stall{kPi * 0.5};
  double Cema_stall{0.0};
  double M{15.0};
  double CD_fp_k1{-0.224};
  double CD_fp_k2{-0.115};
  double roll_damping_post_stall{1.0};

  /// \brief Enable T14 full-envelope continuity (spherical sideslip, pure
  /// sideflow handling, and periodic 2*pi post-stall Cem).
  bool full_envelope_mode{false};

  /// \brief Post-stall flat-plate pitching moment amplitude Cem_fp*sin(2*a)
  /// used when full_envelope_mode is true.
  double Cem_fp{-0.25};

  // Reference geometry and air density
  Vec3 cp_frd{};
  double area{1.0};
  double mac{0.0};
  double AR{0.0};
  double eff{0.0};
  double rho{1.2041};

  // Sub-elements
  std::vector<ControlSurfaceConfig> control_surfaces;
  std::vector<PropellerConfig> propellers;
};

/// \brief Per-step aerodynamic input state in FRD body frame.
struct AeroState
{
  /// \brief Air-relative velocity at cp in FRD frame [m/s].
  Vec3 v_air_frd{};

  /// \brief Body angular velocity (p, q, r) in FRD frame [rad/s].
  Vec3 omega_frd{};

  /// \brief Control surface deflections [rad] matching params.control_surfaces.
  std::vector<double> control_deflections_rad;

  /// \brief Propeller runtime states matching params.propellers.
  std::vector<PropellerState> propeller_states;
};

/// \brief Per-propeller slipstream diagnostic outputs from FixedWingAero.
struct PropellerAeroDiag
{
  double wake_alignment{1.0};
  double dv_s{0.0};
};

/// \brief Structured aerodynamic wrench output in FRD about unified cp.
struct AeroOutput
{
  /// \brief Whole-airframe freestream baseline wrench at cp.
  Wrench base{};

  /// \brief Sum of control-surface slipstream delta wrenches at cp.
  Wrench control_slipstream_delta{};

  /// \brief Sum of immersed-wing slipstream delta wrenches transferred to cp.
  Wrench wing_slipstream_delta{};

  /// \brief Total aerodynamic wrench at cp (base + control_delta + wing_delta).
  Wrench total{};

  /// \brief Diagnostic freestream quantities.
  double alpha{0.0};
  double beta{0.0};
  double q_inf{0.0};
  double CL_base{0.0};
  double CD_base{0.0};

  /// \brief Per-propeller slipstream diagnostics matching params.propellers.
  std::vector<PropellerAeroDiag> propeller_diags;
};

}  // namespace aero
}  // namespace ardupilot_gazebo

#endif  // AERO_TYPES_HH_
