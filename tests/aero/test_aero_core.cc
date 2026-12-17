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

#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "aero/ActuatorDynamics.hh"
#include "aero/PropulsionRotorModel.hh"
#ifdef AERO_TYPES_HH_
#error "ActuatorDynamics and PropulsionRotorModel must not include Types.hh"
#endif

#include "aero/ControlSurface.hh"
#include "aero/FixedWingAero.hh"
#include "aero/Slipstream.hh"
#include "aero/Types.hh"

namespace
{

using ardupilot_gazebo::aero::ActuatorConfig;
using ardupilot_gazebo::aero::ActuatorDynamics;
using ardupilot_gazebo::aero::ActuatorOutput;
using ardupilot_gazebo::aero::ActuatorState;
using ardupilot_gazebo::aero::AeroOutput;
using ardupilot_gazebo::aero::AeroState;
using ardupilot_gazebo::aero::ComputeStallSigmoid;
using ardupilot_gazebo::aero::ControlCoeffs;
using ardupilot_gazebo::aero::ControlSurfaceConfig;
using ardupilot_gazebo::aero::ControlSurfaceModel;
using ardupilot_gazebo::aero::FixedWingAero;
using ardupilot_gazebo::aero::FixedWingParams;
using ardupilot_gazebo::aero::PropellerConfig;
using ardupilot_gazebo::aero::PropellerState;
using ardupilot_gazebo::aero::PropulsionConfig;
using ardupilot_gazebo::aero::PropulsionInput;
using ardupilot_gazebo::aero::PropulsionOutput;
using ardupilot_gazebo::aero::PropulsionRotorModel;
using ardupilot_gazebo::aero::PropulsionState;
using ardupilot_gazebo::aero::Slipstream;
using ardupilot_gazebo::aero::SlipstreamResult;
using ardupilot_gazebo::aero::Vec3;
using ardupilot_gazebo::aero::Wrench;
using ardupilot_gazebo::aero::kDegToRad;
using ardupilot_gazebo::aero::kPi;
using ardupilot_gazebo::aero::kRadToDeg;

int gTestsRun = 0;
int gTestsFailed = 0;

void ExpectTrue(bool _cond, const std::string &_expr, int _line)
{
  if (!_cond)
  {
    std::ostringstream oss;
    oss << "Line " << _line << ": assertion failed: " << _expr;
    throw std::runtime_error(oss.str());
  }
}

void ExpectNear(
    double _actual, double _expected, double _tol,
    const std::string &_label, int _line)
{
  const double err = std::abs(_actual - _expected);
  if (!std::isfinite(_actual) || err > _tol)
  {
    std::ostringstream oss;
    oss << "Line " << _line << ": " << _label
        << " expected " << _expected << " +- " << _tol
        << ", got " << _actual << " (err=" << err << ")";
    throw std::runtime_error(oss.str());
  }
}

void ExpectVecNear(
    const Vec3 &_a, const Vec3 &_b, double _tol,
    const std::string &_label, int _line)
{
  ExpectNear(_a.x, _b.x, _tol, _label + ".x", _line);
  ExpectNear(_a.y, _b.y, _tol, _label + ".y", _line);
  ExpectNear(_a.z, _b.z, _tol, _label + ".z", _line);
}

#define EXPECT_TRUE(cond) ExpectTrue((cond), #cond, __LINE__)
#define EXPECT_NEAR(a, b, tol) ExpectNear((a), (b), (tol), #a, __LINE__)
#define EXPECT_VEC_NEAR(a, b, tol) ExpectVecNear((a), (b), (tol), #a, __LINE__)

FixedWingParams MakeAdvancedPlaneParams()
{
  FixedWingParams p;
  p.CL0 = 0.15188;
  p.CD0 = 0.029;
  p.Cem0 = 0.075;
  p.CLa = 5.015;
  p.Cema = -0.463966;
  p.CYb = -0.258244;
  p.Cellb = -0.039250;
  p.Cenb = 0.100826;
  p.CYp = 0.065861;
  p.Cellp = -0.487407;
  p.Cenp = -0.040416;
  p.CDq = 0.055166;
  p.CLq = 7.971792;
  p.Cemq = -12.140140;
  p.CYr = 0.230299;
  p.Cellr = 0.078165;
  p.Cenr = -0.089947;
  p.alpha_stall = 0.3391428111;
  p.Cema_stall = 0.0;
  p.cp_frd = Vec3(-0.12, 0.0, 0.0);
  p.area = 0.34;
  p.mac = 0.22;
  p.AR = 6.5;
  p.eff = 0.97;
  p.rho = 1.2041;

  // Control surfaces matching models/advanced_plane_with_ardupilot/model.sdf
  ControlSurfaceConfig s0;
  s0.name = "servo_0";
  s0.direction = 1.0;
  s0.SetDerivativesFromPerDegree(
      -0.000059, 0.000171, -0.011940, -0.003331, 0.001498, -0.000057);

  ControlSurfaceConfig s1;
  s1.name = "servo_1";
  s1.direction = 1.0;
  s1.SetDerivativesFromPerDegree(
      -0.000059, -0.000171, -0.011940, 0.003331, 0.001498, 0.000057);

  ControlSurfaceConfig s2;
  s2.name = "servo_2";
  s2.direction = -1.0;
  s2.SetDerivativesFromPerDegree(
      0.000274, 0.0, 0.010696, 0.0, -0.025798, 0.0);

  ControlSurfaceConfig s3;
  s3.name = "servo_3";
  s3.direction = 1.0;
  s3.SetDerivativesFromPerDegree(
      0.0, -0.003913, 0.0, -0.000257, 0.0, 0.001613);

  p.control_surfaces = {s0, s1, s2, s3};
  return p;
}

PropellerConfig MakePullerProp()
{
  PropellerConfig prop;
  prop.name = "puller_prop";
  prop.prop_radius = 0.11;  // diameter 0.22 m
  prop.position_frd = Vec3(0.22, 0.0, 0.0);
  prop.axis_frd = Vec3(1.0, 0.0, 0.0);
  prop.immersed_cp_frd = Vec3(-0.12, 0.0, 0.0);
  prop.wing_immersion = 0.0;
  prop.downstream_distance = 0.45;
  prop.wake_efficiency = 0.85;
  prop.turning_direction = 1.0;  // ccw
  prop.swirl_factor = 0.0;
  return prop;
}

// 1. Deg->rad load-boundary conversion and parity with upstream formula.
void TestDegToRadConversion()
{
  ControlSurfaceConfig s;
  s.direction = -1.0;
  const double cem_deg = -0.025798;
  s.SetDerivativesFromPerDegree(0.0, 0.0, 0.010696, 0.0, cem_deg, 0.0);

  EXPECT_NEAR(s.Cem_ctrl_rad, cem_deg * kRadToDeg, 1e-12);

  const double delta_deg = 12.5;
  const double delta_rad = delta_deg * kDegToRad;
  const ControlCoeffs cc = ControlSurfaceModel::ComputeCoeffs(
      s, delta_rad, 0.05, 0.34, 15.0, 1.0);
  const double expected_cem = delta_deg * cem_deg * s.direction;
  EXPECT_NEAR(cc.dCem, expected_cem, 1e-12);
}

// 2. Zero-thrust identity with asymmetric immersed_cp != cp.
void TestZeroThrustAsymmetricImmersedCp()
{
  FixedWingParams p_base = MakeAdvancedPlaneParams();
  FixedWingParams p_prop = MakeAdvancedPlaneParams();

  PropellerConfig prop = MakePullerProp();
  prop.immersed_cp_frd = Vec3(-0.22, 0.30, -0.05);  // shifted away from cp!
  prop.wing_immersion = 0.35;
  prop.swirl_factor = 0.08;
  p_prop.propellers.push_back(prop);
  p_prop.control_surfaces[2].propeller_index = 0;
  p_prop.control_surfaces[2].propwash_factor = 0.85;
  p_prop.control_surfaces[3].propeller_index = 0;
  p_prop.control_surfaces[3].propwash_factor = 0.85;

  AeroState st;
  st.v_air_frd = Vec3(16.0, 1.2, 2.1);
  st.omega_frd = Vec3(0.15, -0.08, 0.05);
  st.control_deflections_rad = {0.1, -0.1, 0.12, -0.07};
  st.propeller_states = {PropellerState{0.0, false, Vec3(1.0, 0.0, 0.0)}};

  const AeroOutput out_base = FixedWingAero::Compute(p_base, st);
  const AeroOutput out_prop = FixedWingAero::Compute(p_prop, st);

  EXPECT_VEC_NEAR(out_prop.control_slipstream_delta.force,
      Vec3(0.0, 0.0, 0.0), 1e-15);
  EXPECT_VEC_NEAR(out_prop.control_slipstream_delta.torque,
      Vec3(0.0, 0.0, 0.0), 1e-15);
  EXPECT_VEC_NEAR(out_prop.wing_slipstream_delta.force,
      Vec3(0.0, 0.0, 0.0), 1e-15);
  EXPECT_VEC_NEAR(out_prop.wing_slipstream_delta.torque,
      Vec3(0.0, 0.0, 0.0), 1e-15);
  EXPECT_VEC_NEAR(out_prop.total.force, out_base.total.force, 1e-15);
  EXPECT_VEC_NEAR(out_prop.total.torque, out_base.total.torque, 1e-15);
}

// The link origin is a valid immersed station even when cp is offset.
void TestImmersedWingOrigin()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  PropellerConfig prop;
  prop.prop_radius = 0.11;
  prop.wing_immersion = 0.35;
  p.propellers.push_back(prop);
  AeroState st;
  st.propeller_states.resize(1);
  st.propeller_states[0].effective_thrust = 6.0;

  const Wrench at_origin =
      FixedWingAero::Compute(p, st).wing_slipstream_delta;
  p.propellers[0].immersed_cp_frd = p.cp_frd;
  const Wrench at_cp = FixedWingAero::Compute(p, st).wing_slipstream_delta;

  // 只移动浸润翼作用点，力不变，力矩差来自原点到参考点的偏置。
  const Vec3 moment = (-p.cp_frd).Cross(at_cp.force);
  EXPECT_TRUE(std::abs(moment.y) > 1e-6);
  EXPECT_VEC_NEAR(at_origin.force, at_cp.force, 1e-12);
  EXPECT_VEC_NEAR(at_origin.torque, at_cp.torque + moment, 1e-12);
}

// 3. Zero-speed boundary: V_air=0 & T=0 => exact 0; V_air=0 & T>0 => nonzero.
void TestZeroSpeedBoundary()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  p.propellers.push_back(MakePullerProp());
  p.control_surfaces[2].propeller_index = 0;
  p.control_surfaces[2].propwash_factor = 0.85;

  AeroState st;
  st.v_air_frd = Vec3(0.0, 0.0, 0.0);
  st.control_deflections_rad = {0.0, 0.0, 0.2, 0.0};
  st.propeller_states = {PropellerState{0.0, false, Vec3(1.0, 0.0, 0.0)}};

  const AeroOutput out_zero = FixedWingAero::Compute(p, st);
  EXPECT_VEC_NEAR(out_zero.total.force, Vec3(0.0, 0.0, 0.0), 1e-15);
  EXPECT_VEC_NEAR(out_zero.total.torque, Vec3(0.0, 0.0, 0.0), 1e-15);

  st.propeller_states[0].effective_thrust = 6.0;
  const AeroOutput out_blown = FixedWingAero::Compute(p, st);
  EXPECT_VEC_NEAR(out_blown.base.force, Vec3(0.0, 0.0, 0.0), 1e-15);
  EXPECT_VEC_NEAR(out_blown.base.torque, Vec3(0.0, 0.0, 0.0), 1e-15);
  EXPECT_TRUE(std::abs(out_blown.total.torque.y) > 0.05);
  EXPECT_TRUE(out_blown.total.IsFinite());
}

// 4. Exact alpha == 0.0 singularity fix (no NaN, analytical match).
void TestAlphaZeroNoNan()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  AeroState st;
  st.v_air_frd = Vec3(16.0, 0.0, 0.0);  // exact alpha == 0.0
  st.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};

  const AeroOutput out = FixedWingAero::Compute(p, st);
  EXPECT_TRUE(out.total.IsFinite());
  EXPECT_NEAR(out.alpha, 0.0, 1e-15);

  const double q = 0.5 * p.rho * 16.0 * 16.0;
  const double sigma = ComputeStallSigmoid(0.0, p.alpha_stall, p.M);
  const double expected_cl = (1.0 - sigma) * p.CL0;
  const double expected_cd = (1.0 - sigma) *
      (p.CD0 + expected_cl * expected_cl / (kPi * p.AR * p.eff));
  const double expected_lift = expected_cl * q * p.area;
  const double expected_drag = expected_cd * q * p.area;
  const double expected_pm = p.Cem0 * q * p.area * p.mac;

  EXPECT_NEAR(out.total.force.x, -expected_drag, 1e-12);
  EXPECT_NEAR(out.total.force.y, 0.0, 1e-12);
  EXPECT_NEAR(out.total.force.z, -expected_lift, 1e-12);
  EXPECT_NEAR(out.total.torque.x, 0.0, 1e-12);
  EXPECT_NEAR(out.total.torque.y, expected_pm, 1e-12);
  EXPECT_NEAR(out.total.torque.z, 0.0, 1e-12);
}

// 5. Upstream 6-DoF parity at non-zero alpha, beta, rates, deflections.
void TestUpstreamBaselineParity()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  AeroState st;
  st.v_air_frd = Vec3(15.5, 1.3, 1.9);
  st.omega_frd = Vec3(0.25, -0.18, 0.12);
  st.control_deflections_rad = {0.12, -0.12, 0.08, -0.10};

  const AeroOutput out = FixedWingAero::Compute(p, st);

  // Direct reproduction of upstream AdvancedLiftDrag.cc formulas.
  const double speed_ld = std::hypot(st.v_air_frd.x, st.v_air_frd.z);
  const double alpha = std::atan2(st.v_air_frd.z, st.v_air_frd.x);
  const double beta = std::atan2(st.v_air_frd.y, st.v_air_frd.x);
  const double span = std::sqrt(p.area * p.AR);
  const double q = 0.5 * p.rho * speed_ld * speed_ld;
  const double hrv = 0.5 * p.rho * speed_ld;
  const double e1 = std::exp(-p.M * (alpha - p.alpha_stall));
  const double e2 = std::exp(p.M * (alpha + p.alpha_stall));
  const double sigma = (1.0 + e1 + e2) / ((1.0 + e1) * (1.0 + e2));

  double cl = (1.0 - sigma) * (p.CL0 + p.CLa * alpha) +
      sigma * (2.0 * (alpha / std::abs(alpha)) * std::sin(alpha) *
          std::sin(alpha) * std::cos(alpha)) + p.CLb * beta;
  double cl_c = 0.0, cd_c = 0.0, cy_c = 0.0;
  double cell_c = 0.0, cem_c = 0.0, cen_c = 0.0;
  for (size_t i = 0; i < p.control_surfaces.size(); ++i)
  {
    const double ang_deg = st.control_deflections_rad[i] * 180.0 / kPi;
    const auto &s = p.control_surfaces[i];
    const double d = ang_deg * s.direction;
    cl_c += d * (s.CL_ctrl_rad / kRadToDeg);
    cd_c += d * (s.CD_ctrl_rad / kRadToDeg);
    cy_c += d * (s.CY_ctrl_rad / kRadToDeg);
    cell_c += d * (s.Cell_ctrl_rad / kRadToDeg);
    cem_c += d * (s.Cem_ctrl_rad / kRadToDeg);
    cen_c += d * (s.Cen_ctrl_rad / kRadToDeg);
  }
  cl += cl_c;
  const double cd_fp = 2.0 / (1.0 + std::exp(p.CD_fp_k1 +
      p.CD_fp_k2 * std::max(p.AR, 1.0 / p.AR)));
  const double cd = (1.0 - sigma) *
      (p.CD0 + cl * cl / (kPi * p.AR * p.eff)) +
      sigma * std::abs(cd_fp * (0.5 - 0.5 * std::cos(2.0 * alpha))) + cd_c;
  const double cy = p.CYa * alpha + p.CYb * beta + cy_c;
  const double cem = p.Cem0 + p.Cema * alpha + p.Cemb * beta + cem_c;
  const double cell = p.Cella * alpha + p.Cellb * beta + cell_c;
  const double cen = p.Cena * alpha + p.Cenb * beta + cen_c;

  const double rr = st.omega_frd.x;
  const double pr = st.omega_frd.y;
  const double yr = st.omega_frd.z;
  const Vec3 sx(st.v_air_frd.x / speed_ld, 0.0, st.v_air_frd.z / speed_ld);
  const Vec3 sy(0.0, 1.0, 0.0);
  const Vec3 sz = sx.Cross(sy);

  const Vec3 f_exp =
      (cl * q + p.CLp * (rr * span / 2.0) * hrv +
          p.CLq * (pr * p.mac / 2.0) * hrv +
          p.CLr * (yr * span / 2.0) * hrv) * (p.area * (-sz)) +
      (cd * q + p.CDp * (rr * span / 2.0) * hrv +
          p.CDq * (pr * p.mac / 2.0) * hrv +
          p.CDr * (yr * span / 2.0) * hrv) * (p.area * (-sx)) +
      (cy * q + p.CYp * (rr * span / 2.0) * hrv +
          p.CYq * (pr * p.mac / 2.0) * hrv +
          p.CYr * (yr * span / 2.0) * hrv) * (p.area * sy);

  const Vec3 t_exp(
      (cell * q + p.Cellp * (rr * span / 2.0) * hrv +
          p.Cellq * (pr * p.mac / 2.0) * hrv +
          p.Cellr * (yr * span / 2.0) * hrv) * (p.area * span),
      (cem * q + p.Cemp * (rr * span / 2.0) * hrv +
          p.Cemq * (pr * p.mac / 2.0) * hrv +
          p.Cemr * (yr * span / 2.0) * hrv) * (p.area * p.mac),
      (cen * q + p.Cenp * (rr * span / 2.0) * hrv +
          p.Cenq * (pr * p.mac / 2.0) * hrv +
          p.Cenr * (yr * span / 2.0) * hrv) * (p.area * span));

  EXPECT_VEC_NEAR(out.total.force, f_exp, 1e-11);
  EXPECT_VEC_NEAR(out.total.torque, t_exp, 1e-11);
}

// 6. Rankine-Froude static linear thrust law (T3).
void TestRankineFroudeStaticLinearThrustLaw()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  PropellerConfig prop = MakePullerProp();
  prop.wing_immersion = 0.18;
  p.propellers.push_back(prop);

  // Blow elevator (servo_2) and rudder (servo_3); keep ailerons (0, 1) unblown.
  p.control_surfaces[2].propeller_index = 0;
  p.control_surfaces[2].propwash_factor = 0.85;
  p.control_surfaces[2].downstream_distance = 0.72;
  p.control_surfaces[3].propeller_index = 0;
  p.control_surfaces[3].propwash_factor = 0.85;
  p.control_surfaces[3].downstream_distance = 0.72;

  const double elev_rad = 0.25;
  const double rud_rad = 0.20;
  const double ail_rad = 0.25;

  const double disk_area = kPi * prop.prop_radius * prop.prop_radius;
  const double kd_tail = Slipstream::ComputeDevelopmentFactor(
      0.72, prop.prop_radius);
  const double span = std::sqrt(p.area * p.AR);

  auto evalDelta = [&](double _thrust,
                       const std::vector<double> &_defl) -> Wrench
  {
    AeroState s0;
    s0.v_air_frd = Vec3(0.0, 0.0, 0.0);
    s0.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
    s0.propeller_states = {PropellerState{_thrust, false, Vec3(1.0, 0.0, 0.0)}};

    AeroState s1 = s0;
    s1.control_deflections_rad = _defl;
    return FixedWingAero::Compute(p, s1).total -
        FixedWingAero::Compute(p, s0).total;
  };

  const Wrench d2 = evalDelta(2.0, {0.0, 0.0, elev_rad, 0.0});
  const Wrench d4 = evalDelta(4.0, {0.0, 0.0, elev_rad, 0.0});
  const Wrench d6 = evalDelta(6.0, {0.0, 0.0, elev_rad, 0.0});
  const Wrench d8 = evalDelta(8.0, {0.0, 0.0, elev_rad, 0.0});
  const Wrench d10 = evalDelta(10.0, {0.0, 0.0, elev_rad, 0.0});

  // Exact analytical static q = (eta_wake^2 * k_d^2 / A) * T.
  const double q_per_N =
      (prop.wake_efficiency * prop.wake_efficiency * kd_tail * kd_tail) /
      disk_area;
  const double my_per_N = 0.85 * p.control_surfaces[2].Cem_ctrl_rad *
      p.control_surfaces[2].direction * elev_rad * q_per_N * p.area * p.mac;

  EXPECT_NEAR(d2.torque.y, 2.0 * my_per_N, 1e-12);
  EXPECT_NEAR(d4.torque.y, 2.0 * d2.torque.y, 1e-12);
  EXPECT_NEAR(d6.torque.y, 3.0 * d2.torque.y, 1e-12);
  EXPECT_NEAR(d8.torque.y, 4.0 * d2.torque.y, 1e-12);
  EXPECT_NEAR(d10.torque.y, 5.0 * d2.torque.y, 1e-12);

  // Rudder linear law check.
  const Wrench r2 = evalDelta(2.0, {0.0, 0.0, 0.0, rud_rad});
  const Wrench r8 = evalDelta(8.0, {0.0, 0.0, 0.0, rud_rad});
  const double mz_per_N = 0.85 * p.control_surfaces[3].Cen_ctrl_rad *
      p.control_surfaces[3].direction * rud_rad * q_per_N * p.area * span;
  EXPECT_NEAR(r2.torque.z, 2.0 * mz_per_N, 1e-12);
  EXPECT_NEAR(r8.torque.z, 4.0 * r2.torque.z, 1e-12);

  // Unblown aileron must produce exact zero delta at V_air = 0.
  const Wrench a10 = evalDelta(10.0, {ail_rad, -ail_rad, 0.0, 0.0});
  EXPECT_VEC_NEAR(a10.torque, Vec3(0.0, 0.0, 0.0), 1e-15);
  EXPECT_VEC_NEAR(a10.force, Vec3(0.0, 0.0, 0.0), 1e-15);
}

// 7. Forward-speed slipstream decay law (T4).
void TestForwardSpeedDecay()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  PropellerConfig prop = MakePullerProp();
  p.propellers.push_back(prop);
  p.control_surfaces[2].propeller_index = 0;
  p.control_surfaces[2].propwash_factor = 0.85;

  const std::vector<double> speeds = {0.0, 8.0, 16.0, 30.0};
  double prev_dvs = 1e9;
  double prev_ratio = 1e9;

  for (double v : speeds)
  {
    const SlipstreamResult sr = Slipstream::Compute(
        Vec3(v, 0.0, 0.0), Vec3(v, 0.0, 0.0), prop, 6.0, p.rho);
    EXPECT_TRUE(sr.dv_s > 0.0);
    EXPECT_TRUE(sr.dv_s < prev_dvs);
    prev_dvs = sr.dv_s;

    if (v > 0.0)
    {
      AeroState s_off0;
      s_off0.v_air_frd = Vec3(v, 0.0, 0.0);
      s_off0.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
      s_off0.propeller_states = {
          PropellerState{0.0, false, Vec3(1.0, 0.0, 0.0)}};

      AeroState s_off1 = s_off0;
      s_off1.control_deflections_rad[2] = 0.15;

      AeroState s_on0 = s_off0;
      s_on0.propeller_states[0].effective_thrust = 6.0;

      AeroState s_on1 = s_off1;
      s_on1.propeller_states[0].effective_thrust = 6.0;

      const double dmy_off = FixedWingAero::Compute(p, s_off1).total.torque.y -
          FixedWingAero::Compute(p, s_off0).total.torque.y;
      const double dmy_on = FixedWingAero::Compute(p, s_on1).total.torque.y -
          FixedWingAero::Compute(p, s_on0).total.torque.y;
      const double ratio = dmy_on / dmy_off;
      const double expected_ratio =
          (1.0 - 0.85) + 0.85 * ((v + sr.dv_s) / v) * ((v + sr.dv_s) / v);
      EXPECT_NEAR(ratio, expected_ratio, 1e-12);
      EXPECT_TRUE(ratio > 1.0);
      EXPECT_TRUE(ratio < prev_ratio);
      prev_ratio = ratio;
    }
  }
}

// 8. Blown-wing stall delay (T5).
void TestBlownWingStallDelay()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  PropellerConfig prop = MakePullerProp();
  prop.wing_immersion = 0.25;
  p.propellers.push_back(prop);

  const double v = 10.0;
  const double alpha = 24.0 * kDegToRad;  // > alpha_stall (~19.43 deg)
  const Vec3 v_air(v * std::cos(alpha), 0.0, v * std::sin(alpha));

  AeroState s0;
  s0.v_air_frd = v_air;
  s0.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
  s0.propeller_states = {PropellerState{0.0, false, Vec3(1.0, 0.0, 0.0)}};

  AeroState s6 = s0;
  s6.propeller_states[0].effective_thrust = 6.0;

  AeroState s10 = s0;
  s10.propeller_states[0].effective_thrust = 10.0;

  const SlipstreamResult sr6 = Slipstream::Compute(
      v_air, v_air, prop, 6.0, p.rho);
  const SlipstreamResult sr10 = Slipstream::Compute(
      v_air, v_air, prop, 10.0, p.rho);
  const double alpha_loc6 = std::atan2(sr6.v_local_frd.z, sr6.v_local_frd.x);
  const double alpha_loc10 =
      std::atan2(sr10.v_local_frd.z, sr10.v_local_frd.x);

  EXPECT_TRUE(alpha > p.alpha_stall);
  EXPECT_TRUE(alpha_loc6 < p.alpha_stall);
  EXPECT_TRUE(alpha_loc10 < alpha_loc6);

  // Upward lift is along -Z in FRD.
  const AeroOutput o0 = FixedWingAero::Compute(p, s0);
  const AeroOutput o6 = FixedWingAero::Compute(p, s6);
  const AeroOutput o10 = FixedWingAero::Compute(p, s10);

  const double lift0 = -o0.total.force.z;
  const double lift6 = -o6.total.force.z;
  const double lift10 = -o10.total.force.z;

  EXPECT_TRUE(lift6 > lift0);
  EXPECT_TRUE(lift10 > lift6);
  EXPECT_NEAR(o6.wing_slipstream_delta.force.z,
      o6.total.force.z - o0.total.force.z, 1e-12);
}

// 9. Stall attenuation x propwash recovery (T6).
void TestStallAttenuationAndPropwashRecovery()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  PropellerConfig prop = MakePullerProp();
  p.propellers.push_back(prop);

  // Ailerons: unblown, post_stall_effectiveness = 0.25
  p.control_surfaces[0].post_stall_effectiveness = 0.25;
  p.control_surfaces[1].post_stall_effectiveness = 0.25;
  // Elevator: blown (0.85), post_stall_effectiveness = 0.55
  p.control_surfaces[2].propeller_index = 0;
  p.control_surfaces[2].propwash_factor = 0.85;
  p.control_surfaces[2].post_stall_effectiveness = 0.55;

  // Reference params with post_stall_effectiveness = 1.0 (unattenuated).
  FixedWingParams p_full = p;
  p_full.control_surfaces[0].post_stall_effectiveness = 1.0;
  p_full.control_surfaces[1].post_stall_effectiveness = 1.0;
  p_full.control_surfaces[2].post_stall_effectiveness = 1.0;

  const double v = 10.0;
  const double alpha = 28.0 * kDegToRad;
  const Vec3 v_air(v * std::cos(alpha), 0.0, v * std::sin(alpha));

  auto deltaTorque = [](const FixedWingParams &_params,
                        const Vec3 &_vAir,
                        double _thrust,
                        const std::vector<double> &_defl) -> Vec3
  {
    AeroState s0;
    s0.v_air_frd = _vAir;
    s0.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
    s0.propeller_states = {PropellerState{_thrust, false, Vec3(1.0, 0.0, 0.0)}};
    AeroState s1 = s0;
    s1.control_deflections_rad = _defl;
    return FixedWingAero::Compute(_params, s1).total.torque -
        FixedWingAero::Compute(_params, s0).total.torque;
  };

  // At T = 0, both aileron and elevator are strongly attenuated.
  const Vec3 ail_full0 = deltaTorque(p_full, v_air, 0.0, {0.2, -0.2, 0.0, 0.0});
  const Vec3 ail_att0 = deltaTorque(p, v_air, 0.0, {0.2, -0.2, 0.0, 0.0});
  const Vec3 elv_full0 = deltaTorque(p_full, v_air, 0.0, {0.0, 0.0, 0.2, 0.0});
  const Vec3 elv_att0 = deltaTorque(p, v_air, 0.0, {0.0, 0.0, 0.2, 0.0});

  EXPECT_TRUE(std::abs(ail_att0.x) < 0.35 * std::abs(ail_full0.x));
  EXPECT_TRUE(std::abs(elv_att0.y) < 0.65 * std::abs(elv_full0.y));

  // At T = 8 N, unblown aileron stays identically attenuated, while blown
  // elevator recovers strongly (both eta_stall -> 1 and higher q_local).
  const Vec3 ail_att8 = deltaTorque(p, v_air, 8.0, {0.2, -0.2, 0.0, 0.0});
  const Vec3 elv_att8 = deltaTorque(p, v_air, 8.0, {0.0, 0.0, 0.2, 0.0});

  EXPECT_NEAR(ail_att8.x, ail_att0.x, 1e-12);
  EXPECT_TRUE(std::abs(elv_att8.y) > 2.5 * std::abs(elv_att0.y));
}

// 10. Quadratic parasitic drag non-negativity + total drag non-negativity (T7).
void TestQuadraticDragAndTotalDragNonNegative()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  p.control_surfaces[2].CD_ctrl_quad = 0.08;

  // (a) Quadratic parasitic drag term strictly non-negative for +/- delta.
  const ControlCoeffs c_pos = ControlSurfaceModel::ComputeCoeffs(
      p.control_surfaces[2], +0.3, 0.05, p.alpha_stall, p.M);
  const ControlCoeffs c_neg = ControlSurfaceModel::ComputeCoeffs(
      p.control_surfaces[2], -0.3, 0.05, p.alpha_stall, p.M);
  EXPECT_NEAR(c_pos.dCD_quad, 0.08 * 0.09, 1e-15);
  EXPECT_NEAR(c_neg.dCD_quad, 0.08 * 0.09, 1e-15);
  EXPECT_TRUE(c_pos.dCD_quad > 0.0 && c_neg.dCD_quad > 0.0);

  // (b) Total steady-state drag coefficient clamped >= 0 even with absurdly
  // negative linear CD_ctrl.
  FixedWingParams p_neg = MakeAdvancedPlaneParams();
  p_neg.CD0 = 0.005;
  p_neg.control_surfaces[2].CD_ctrl_rad = -5.0;
  p_neg.control_surfaces[2].CD_ctrl_quad = 0.0;
  AeroState st;
  st.v_air_frd = Vec3(16.0, 0.0, 0.0);
  st.control_deflections_rad = {0.0, 0.0, -0.5, 0.0};  // dir=-1 => -5 * +0.5
  const AeroOutput o_neg = FixedWingAero::Compute(p_neg, st);
  EXPECT_TRUE(o_neg.CD_base >= 0.0);
  EXPECT_TRUE(o_neg.total.force.x <= 0.0);  // never negative drag (thrust)

  // (c) Unloading a high-CL wing via elevator can legitimately reduce total
  // drag relative to neutral (delta CD < 0) while total CD remains >= 0.
  FixedWingParams p_unload = MakeAdvancedPlaneParams();
  p_unload.control_surfaces[2].CD_ctrl_quad = 0.01;
  AeroState s_hi0;
  s_hi0.v_air_frd = Vec3(15.0 * std::cos(0.25), 0.0, 15.0 * std::sin(0.25));
  s_hi0.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
  AeroState s_hi1 = s_hi0;
  // dir = -1, CL_ctrl > 0 => positive deflection reduces CL (unloads wing).
  s_hi1.control_deflections_rad[2] = 0.35;
  const AeroOutput o_hi0 = FixedWingAero::Compute(p_unload, s_hi0);
  const AeroOutput o_hi1 = FixedWingAero::Compute(p_unload, s_hi1);
  EXPECT_TRUE(o_hi1.CL_base < o_hi0.CL_base);
  EXPECT_TRUE(o_hi1.CD_base < o_hi0.CD_base);
  EXPECT_TRUE(o_hi1.CD_base > 0.0);
}

// 11. Swirl yaw polarity and symmetric counter-rotating cancellation (T9).
void TestSwirlPolarityAndCounterRotatingCancellation()
{
  FixedWingParams p_ccw = MakeAdvancedPlaneParams();
  PropellerConfig prop_ccw = MakePullerProp();
  prop_ccw.wing_immersion = 0.25;
  prop_ccw.turning_direction = 1.0;  // ccw => left yaw (tau_z < 0)
  prop_ccw.swirl_factor = 0.06;
  p_ccw.propellers.push_back(prop_ccw);

  AeroState st;
  st.v_air_frd = Vec3(0.0, 0.0, 0.0);
  st.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
  st.propeller_states = {PropellerState{8.0, false, Vec3(1.0, 0.0, 0.0)}};

  const AeroOutput o_ccw = FixedWingAero::Compute(p_ccw, st);
  EXPECT_TRUE(o_ccw.total.torque.z < -1e-4);  // left yaw

  FixedWingParams p_cw = p_ccw;
  p_cw.propellers[0].turning_direction = -1.0;  // cw => right yaw (tau_z > 0)
  const AeroOutput o_cw = FixedWingAero::Compute(p_cw, st);
  EXPECT_NEAR(o_cw.total.torque.z, -o_ccw.total.torque.z, 1e-12);
  EXPECT_NEAR(o_cw.total.force.y, -o_ccw.total.force.y, 1e-12);

  // Symmetric counter-rotating twin props: exact cancellation of Fy, Mx, Mz.
  FixedWingParams p_twin = MakeAdvancedPlaneParams();
  PropellerConfig prop_l = MakePullerProp();
  prop_l.name = "left_prop";
  prop_l.position_frd = Vec3(0.15, -0.35, 0.0);
  prop_l.immersed_cp_frd = Vec3(-0.12, -0.35, 0.0);
  prop_l.wing_immersion = 0.20;
  prop_l.turning_direction = 1.0;
  prop_l.swirl_factor = 0.06;

  PropellerConfig prop_r = prop_l;
  prop_r.name = "right_prop";
  prop_r.position_frd = Vec3(0.15, 0.35, 0.0);
  prop_r.immersed_cp_frd = Vec3(-0.12, 0.35, 0.0);
  prop_r.turning_direction = -1.0;

  p_twin.propellers = {prop_l, prop_r};
  AeroState st_twin;
  st_twin.v_air_frd = Vec3(0.0, 0.0, 0.0);
  st_twin.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
  st_twin.propeller_states = {
      PropellerState{8.0, false, Vec3(1.0, 0.0, 0.0)},
      PropellerState{8.0, false, Vec3(1.0, 0.0, 0.0)},
  };

  const AeroOutput o_twin = FixedWingAero::Compute(p_twin, st_twin);
  EXPECT_NEAR(o_twin.total.force.y, 0.0, 1e-12);
  EXPECT_NEAR(o_twin.total.torque.x, 0.0, 1e-12);
  EXPECT_NEAR(o_twin.total.torque.z, 0.0, 1e-12);
}

// 12. Differential twin-prop rolling moment (T8).
void TestDifferentialTwinPropRollingMoment()
{
  FixedWingParams p = MakeAdvancedPlaneParams();

  PropellerConfig prop_l = MakePullerProp();
  prop_l.name = "left_prop";
  prop_l.position_frd = Vec3(0.15, -0.35, 0.0);
  prop_l.immersed_cp_frd = Vec3(-0.12, -0.35, 0.0);
  prop_l.wing_immersion = 0.22;

  PropellerConfig prop_r = prop_l;
  prop_r.name = "right_prop";
  prop_r.position_frd = Vec3(0.15, 0.35, 0.0);
  prop_r.immersed_cp_frd = Vec3(-0.12, 0.35, 0.0);

  p.propellers = {prop_l, prop_r};

  AeroState st;
  st.v_air_frd = Vec3(12.0, 0.0, 1.5);
  st.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
  st.propeller_states = {
      PropellerState{8.0, false, Vec3(1.0, 0.0, 0.0)},
      PropellerState{2.0, false, Vec3(1.0, 0.0, 0.0)},
  };

  // Higher thrust on left wing (-Y) generates more upward lift (-Z) at -Y,
  // producing positive roll torque (+X, rolling right wing down).
  const AeroOutput o_diff = FixedWingAero::Compute(p, st);
  EXPECT_TRUE(o_diff.wing_slipstream_delta.torque.x > 0.02);

  // Equal thrust cancels roll moment identically.
  st.propeller_states[1].effective_thrust = 8.0;
  const AeroOutput o_eq = FixedWingAero::Compute(p, st);
  EXPECT_NEAR(o_eq.wing_slipstream_delta.torque.x, 0.0, 1e-12);
}

// 13. Post-stall roll damping scaling and Cen_ctrl_alpha adverse yaw.
void TestRollDampingPostStallAndAdverseYaw()
{
  FixedWingParams p_std = MakeAdvancedPlaneParams();
  FixedWingParams p_mod = MakeAdvancedPlaneParams();
  p_mod.roll_damping_post_stall = 0.25;
  p_mod.control_surfaces[0].Cen_ctrl_alpha = -0.30;

  // Deep stall alpha = 35 deg, pure roll rate p = 1.0 rad/s.
  const double alpha = 35.0 * kDegToRad;
  AeroState st;
  st.v_air_frd = Vec3(12.0 * std::cos(alpha), 0.0, 12.0 * std::sin(alpha));
  st.omega_frd = Vec3(1.0, 0.0, 0.0);
  st.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};

  const AeroOutput o_std = FixedWingAero::Compute(p_std, st);
  const AeroOutput o_mod = FixedWingAero::Compute(p_mod, st);
  const double sigma = ComputeStallSigmoid(alpha, p_std.alpha_stall, p_std.M);
  const double expected_scale = (1.0 - sigma) + sigma * 0.25;
  EXPECT_NEAR(o_mod.total.torque.x / o_std.total.torque.x,
      expected_scale, 1e-12);

  // Adverse yaw Cen_ctrl_alpha check at alpha = 0.2 rad.
  const ControlCoeffs cc = ControlSurfaceModel::ComputeCoeffs(
      p_mod.control_surfaces[0], 0.2, 0.2, p_mod.alpha_stall, p_mod.M);
  const ControlCoeffs cc_ref = ControlSurfaceModel::ComputeCoeffs(
      p_std.control_surfaces[0], 0.2, 0.2, p_std.alpha_stall, p_std.M);
  EXPECT_NEAR(cc.dCen - cc_ref.dCen,
      cc.eta_stall * (-0.30 * 0.2) * 0.2, 1e-12);
}

// 14. Review Item #2 regression: low-speed blown elevator drag non-negativity.
void TestLowSpeedBlownElevatorDragNonNegative()
{
  const std::vector<double> quad_values = {0.0, 0.04};
  const std::vector<double> deltas = {0.0, +0.25, -0.25};

  for (double cd_quad : quad_values)
  {
    FixedWingParams p = MakeAdvancedPlaneParams();
    PropellerConfig prop = MakePullerProp();
    prop.wing_immersion = 0.0;
    prop.swirl_factor = 0.0;
    p.propellers.push_back(prop);
    p.control_surfaces[2].propeller_index = 0;
    p.control_surfaces[2].propwash_factor = 0.85;
    p.control_surfaces[2].CD_ctrl_quad = cd_quad;

    AeroState s0;
    s0.v_air_frd = Vec3(1.0, 0.0, 0.0);  // V=1 m/s, alpha=0 deg
    s0.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
    s0.propeller_states = {PropellerState{6.0, false, Vec3(1.0, 0.0, 0.0)}};
    const AeroOutput o_neutral = FixedWingAero::Compute(p, s0);

    for (double d : deltas)
    {
      AeroState st = s0;
      st.control_deflections_rad[2] = d;
      const AeroOutput o = FixedWingAero::Compute(p, st);

      const double d_total = -o.total.force.x;
      EXPECT_TRUE(o.total.IsFinite());
      EXPECT_TRUE(d_total >= 0.0);
      EXPECT_TRUE(o.control_slipstream_delta.force.x <= 1e-15);

      if (cd_quad > 0.0 && std::abs(d) > 0.0)
      {
        const double d_slip = -o.control_slipstream_delta.force.x;
        EXPECT_TRUE(d_slip > 0.0);
        // Comparing against neutral with same quad=0.04 verifies positive
        // parasitic drag increase for both positive and negative deflections.
        EXPECT_TRUE(d_total > -o_neutral.total.force.x);
      }
    }
  }
}

// 15. Tilt wake alignment exit (T8).
void TestTiltWakeAlignmentExit()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  PropellerConfig prop = MakePullerProp();
  prop.wing_immersion = 0.25;
  p.propellers.push_back(prop);
  p.control_surfaces[2].propeller_index = 0;
  p.control_surfaces[2].propwash_factor = 0.85;

  const Vec3 v_air(10.0, 0.0, 0.0);
  const std::vector<double> tilt_degs = {0.0, 45.0, 90.0, 120.0};
  const std::vector<double> exp_align = {
      1.0, std::cos(45.0 * kDegToRad), 0.0, 0.0};

  AeroState s_base;
  s_base.v_air_frd = v_air;
  s_base.control_deflections_rad = {0.0, 0.0, 0.20, 0.0};
  s_base.propeller_states = {PropellerState{0.0, false, Vec3(1.0, 0.0, 0.0)}};
  const AeroOutput o_off = FixedWingAero::Compute(p, s_base);

  double ctrl_my_0deg = 0.0;
  for (size_t k = 0; k < tilt_degs.size(); ++k)
  {
    const double rad = tilt_degs[k] * kDegToRad;
    // Tilt upward in FRD (-Z is up).
    const Vec3 tilted_axis(std::cos(rad), 0.0, -std::sin(rad));

    const SlipstreamResult sr = Slipstream::Compute(
        v_air, v_air, prop, 8.0, p.rho, -1.0, &tilted_axis);
    EXPECT_NEAR(sr.wake_alignment, exp_align[k], 1e-12);

    AeroState st = s_base;
    st.propeller_states[0] = PropellerState{8.0, true, tilted_axis};
    const AeroOutput o = FixedWingAero::Compute(p, st);
    EXPECT_NEAR(o.propeller_diags[0].wake_alignment, exp_align[k], 1e-12);

    if (k == 0)
    {
      ctrl_my_0deg = o.control_slipstream_delta.torque.y;
      EXPECT_TRUE(std::abs(ctrl_my_0deg) > 0.05);
    }
    else if (tilt_degs[k] >= 90.0)
    {
      EXPECT_VEC_NEAR(o.control_slipstream_delta.force,
          Vec3(0.0, 0.0, 0.0), 1e-15);
      EXPECT_VEC_NEAR(o.control_slipstream_delta.torque,
          Vec3(0.0, 0.0, 0.0), 1e-15);
      EXPECT_VEC_NEAR(o.wing_slipstream_delta.force,
          Vec3(0.0, 0.0, 0.0), 1e-15);
      EXPECT_VEC_NEAR(o.wing_slipstream_delta.torque,
          Vec3(0.0, 0.0, 0.0), 1e-15);
      EXPECT_VEC_NEAR(o.total.torque, o_off.total.torque, 1e-15);
    }
    else
    {
      // At 45 deg tilt, wake alignment reduces slipstream authority.
      EXPECT_TRUE(std::abs(o.control_slipstream_delta.torque.y) > 0.0);
      EXPECT_TRUE(std::abs(o.control_slipstream_delta.torque.y) <
          std::abs(ctrl_my_0deg));
    }
  }
}

// 16. PropulsionRotorModel: voltage, expo, delay, slew, lag, inertia, pause,
// timeout, reset (T11).
void TestPropulsionVoltageExpoSlewLagInertialTorque()
{
  // (a) Static voltage scaling and MOT_THST_EXPO.
  PropulsionConfig cfg;
  cfg.max_thrust = 10.0;
  cfg.max_rpm = 12000.0;
  cfg.thrust_expo = 0.30;
  cfg.turning_direction = 1.0;
  cfg.torque_ratio = 0.018;
  cfg.rotor_inertia = 3.0e-5;
  cfg.prop_radius = 0.11;
  cfg.nominal_voltage = 12.6;

  const std::vector<double> ratios = {1.0, 0.85, 0.70};
  const std::vector<double> throttles = {0.0, 0.25, 0.50, 0.80, 1.0};
  for (double r : ratios)
  {
    for (double u : throttles)
    {
      PropulsionState st;
      PropulsionInput in;
      in.cmd_throttle = u;
      in.has_new_cmd = true;
      in.battery_voltage = cfg.nominal_voltage * r;
      in.sim_time_s = 0.001;
      in.dt_s = 0.001;
      const PropulsionOutput out = PropulsionRotorModel::Step(cfg, st, in);
      const double f_expo = (1.0 - cfg.thrust_expo) * u +
          cfg.thrust_expo * u * u;
      const double exp_t = cfg.max_thrust * r * r * f_expo;
      EXPECT_NEAR(out.thrust_static, exp_t, 1e-12);
      EXPECT_NEAR(out.effective_thrust, exp_t, 1e-12);
    }
  }

  // Voltage below min_voltage_ratio (< 0.1) cuts off thrust.
  {
    PropulsionState st;
    PropulsionInput in;
    in.cmd_throttle = 1.0;
    in.has_new_cmd = true;
    in.battery_voltage = 1.0;  // 1.0 / 12.6 < 0.1
    in.sim_time_s = 0.001;
    in.dt_s = 0.001;
    const PropulsionOutput out = PropulsionRotorModel::Step(cfg, st, in);
    EXPECT_NEAR(out.effective_thrust, 0.0, 1e-15);
  }

  // (b) Pure delay + slew_max + asymmetric lag + inertial torque pulse.
  PropulsionConfig dcfg = cfg;
  dcfg.delay = 0.010;
  dcfg.slew_max = 10.0;  // 0.01 per 1 ms step
  dcfg.time_constant_up = 0.04;
  dcfg.time_constant_down = 0.10;
  dcfg.cmd_timeout = 0.05;

  PropulsionState dst;
  const double dt = 0.001;
  double t = 0.0;

  // Step to u = 1.0 at t = 0.0; during t < 0.010 s output must stay 0.
  for (int k = 0; k < 10; ++k)
  {
    PropulsionInput in;
    in.cmd_throttle = 1.0;
    in.has_new_cmd = true;
    in.battery_voltage = 12.6;
    in.sim_time_s = t;
    in.dt_s = dt;
    const PropulsionOutput out = PropulsionRotorModel::Step(dcfg, dst, in);
    EXPECT_NEAR(out.u_delayed, 0.0, 1e-15);
    EXPECT_NEAR(out.effective_thrust, 0.0, 1e-15);
    t += dt;
  }

  // At t = 0.010 s delay releases u = 1.0, slew limits u_slewed to 0.01.
  {
    PropulsionInput in;
    in.cmd_throttle = 1.0;
    in.has_new_cmd = true;
    in.battery_voltage = 12.6;
    in.sim_time_s = t;
    in.dt_s = dt;
    const PropulsionOutput out = PropulsionRotorModel::Step(dcfg, dst, in);
    EXPECT_NEAR(out.u_delayed, 1.0, 1e-12);
    EXPECT_NEAR(out.u_slewed, 0.01, 1e-12);
    EXPECT_TRUE(out.omega_dot > 0.0);
    // ccw (+1) about +X produces negative roll torque on spin-up.
    const double exp_tau_x = -(dcfg.torque_ratio * out.effective_thrust +
        dcfg.rotor_inertia * out.omega_dot);
    EXPECT_NEAR(out.torque_prop_frd.x, exp_tau_x, 1e-12);
    EXPECT_TRUE(out.torque_prop_frd.x < 0.0);
    t += dt;
  }

  // Pause (dt = 0) must NOT advance thrust_static and must set omega_dot = 0.
  const double saved_thrust = dst.thrust_static;
  const double saved_slewed = dst.u_slewed;
  {
    PropulsionInput in;
    in.cmd_throttle = 1.0;
    in.has_new_cmd = false;
    in.battery_voltage = 12.6;
    in.sim_time_s = t;
    in.dt_s = 0.0;
    const PropulsionOutput out = PropulsionRotorModel::Step(dcfg, dst, in);
    EXPECT_NEAR(out.thrust_static, saved_thrust, 1e-15);
    EXPECT_NEAR(out.u_slewed, saved_slewed, 1e-15);
    EXPECT_NEAR(out.omega_dot, 0.0, 1e-15);
  }

  // Verify asymmetric lag: tau_up (0.04 s) converges faster than tau_down
  // (0.10 s) when delay & slew are disabled.
  PropulsionConfig lag_cfg = cfg;
  lag_cfg.time_constant_up = 0.04;
  lag_cfg.time_constant_down = 0.10;
  PropulsionState st_up;
  PropulsionInput in_up;
  in_up.cmd_throttle = 1.0;
  in_up.has_new_cmd = true;
  in_up.battery_voltage = 12.6;
  in_up.sim_time_s = 0.04;
  in_up.dt_s = 0.04;
  const PropulsionOutput o_up = PropulsionRotorModel::Step(
      lag_cfg, st_up, in_up);
  const double frac_up = o_up.thrust_static / lag_cfg.max_thrust;
  EXPECT_NEAR(frac_up, 1.0 - std::exp(-1.0), 1e-12);

  PropulsionState st_dn;
  st_dn.thrust_static = lag_cfg.max_thrust;
  st_dn.has_cmd = true;
  st_dn.active_cmd = 1.0;
  PropulsionInput in_dn = in_up;
  in_dn.cmd_throttle = 0.0;
  const PropulsionOutput o_dn = PropulsionRotorModel::Step(
      lag_cfg, st_dn, in_dn);
  const double frac_dn = 1.0 - o_dn.thrust_static / lag_cfg.max_thrust;
  EXPECT_NEAR(frac_dn, 1.0 - std::exp(-0.04 / 0.10), 1e-12);
  EXPECT_TRUE(frac_up > frac_dn);

  // Command timeout drops thrust demand to 0; Reset clears all state.
  PropulsionState st_to;
  PropulsionInput in_to;
  in_to.cmd_throttle = 1.0;
  in_to.has_new_cmd = true;
  in_to.battery_voltage = 12.6;
  in_to.sim_time_s = 0.1;
  in_to.dt_s = 0.001;
  PropulsionConfig to_cfg = cfg;
  to_cfg.cmd_timeout = 0.05;
  EXPECT_NEAR(PropulsionRotorModel::Step(
      to_cfg, st_to, in_to).effective_thrust, 10.0, 1e-12);
  in_to.has_new_cmd = false;
  in_to.sim_time_s = 0.2;
  const PropulsionOutput o_to = PropulsionRotorModel::Step(
      to_cfg, st_to, in_to);
  EXPECT_TRUE(o_to.cmd_timed_out);
  EXPECT_NEAR(o_to.effective_thrust, 0.0, 1e-12);

  dst.Reset();
  EXPECT_NEAR(dst.thrust_static, 0.0, 1e-15);
  EXPECT_NEAR(dst.omega, 0.0, 1e-15);
  EXPECT_TRUE(!dst.has_cmd);
  EXPECT_TRUE(dst.delay_queue.empty());
}

// 17. PropulsionRotorModel: pitch_speed axial inflow decay & zero guard (T12).
void TestPropulsionAxialInflowPitchSpeedDecay()
{
  PropulsionConfig cfg;
  cfg.max_thrust = 10.0;
  cfg.max_rpm = 12000.0;
  cfg.pitch_speed = 40.0;
  cfg.prop_radius = 0.11;
  cfg.nominal_voltage = 12.6;

  const std::vector<double> va_vals = {-10.0, 0.0, 10.0, 20.0, 40.0, 50.0};
  const std::vector<double> exp_scales = {1.2, 1.0, 0.75, 0.50, 0.0, 0.0};

  for (size_t i = 0; i < va_vals.size(); ++i)
  {
    PropulsionState st;
    PropulsionInput in;
    in.cmd_throttle = 1.0;
    in.has_new_cmd = true;
    in.battery_voltage = 12.6;
    in.v_disk_frd = Vec3(va_vals[i], 0.0, 0.0);
    in.axis_frd = Vec3(1.0, 0.0, 0.0);
    in.sim_time_s = 0.01;
    in.dt_s = 0.01;
    const PropulsionOutput out = PropulsionRotorModel::Step(cfg, st, in);
    EXPECT_NEAR(out.effective_thrust, 10.0 * exp_scales[i], 1e-12);
  }

  // Zero-thrust divide-by-zero protection (u = 0, T_static = 0, V_a = 16 m/s).
  PropulsionState st0;
  PropulsionInput in0;
  in0.cmd_throttle = 0.0;
  in0.has_new_cmd = true;
  in0.battery_voltage = 12.6;
  in0.v_disk_frd = Vec3(16.0, 0.0, 0.0);
  in0.axis_frd = Vec3(1.0, 0.0, 0.0);
  in0.sim_time_s = 0.01;
  in0.dt_s = 0.01;
  const PropulsionOutput out0 = PropulsionRotorModel::Step(cfg, st0, in0);
  EXPECT_TRUE(std::isfinite(out0.effective_thrust));
  EXPECT_NEAR(out0.effective_thrust, 0.0, 1e-15);
  EXPECT_TRUE(out0.wrench_at_cp.IsFinite());
}

// 18. PropulsionRotorModel: H-force puller destabilizing vs pusher stabilizing
// (T13).
void TestPropulsionHForcePullerVsPusher()
{
  PropulsionConfig cfg;
  cfg.max_thrust = 8.0;
  cfg.max_rpm = 10000.0;
  cfg.momentum_drag_coeff = 0.20;
  cfg.prop_radius = 0.11;
  cfg.nominal_voltage = 12.6;

  const double v = 15.0;
  const double ang = 15.0 * kDegToRad;
  const double rho = 1.2041;
  const double area = kPi * cfg.prop_radius * cfg.prop_radius;
  const double km_term = cfg.momentum_drag_coeff * std::sqrt(rho * area * 8.0);

  const Vec3 cp_frd(-0.12, 0.0, 0.0);
  const Vec3 puller_pos(+0.22, 0.0, 0.0);  // x_lever = +0.34 m (ahead)
  const Vec3 pusher_pos(-0.46, 0.0, 0.0);  // x_lever = -0.34 m (aft)

  // (a) Pure positive AoA: alpha = +15 deg, beta = 0.
  {
    const Vec3 v_aoa(v * std::cos(ang), 0.0, v * std::sin(ang));
    const double exp_fz = -km_term * (v * std::sin(ang));

    PropulsionState st_pull, st_push;
    PropulsionInput in;
    in.cmd_throttle = 1.0;
    in.has_new_cmd = true;
    in.battery_voltage = 12.6;
    in.rho = rho;
    in.v_disk_frd = v_aoa;
    in.axis_frd = Vec3(1.0, 0.0, 0.0);
    in.cp_frd = cp_frd;
    in.sim_time_s = 0.01;
    in.dt_s = 0.01;

    in.disk_pos_frd = puller_pos;
    const PropulsionOutput o_pull = PropulsionRotorModel::Step(
        cfg, st_pull, in);
    in.disk_pos_frd = pusher_pos;
    const PropulsionOutput o_push = PropulsionRotorModel::Step(
        cfg, st_push, in);

    EXPECT_NEAR(o_pull.force_h_frd.z, exp_fz, 1e-12);
    EXPECT_NEAR(o_push.force_h_frd.z, exp_fz, 1e-12);
    // Puller pitches nose-up (My > 0, destabilizing); pusher pitches nose-down
    // (My < 0, stabilizing).
    EXPECT_NEAR(o_pull.wrench_at_cp.torque.y, -0.34 * exp_fz, 1e-12);
    EXPECT_NEAR(o_push.wrench_at_cp.torque.y, +0.34 * exp_fz, 1e-12);
    EXPECT_TRUE(o_pull.wrench_at_cp.torque.y > 0.0);
    EXPECT_TRUE(o_push.wrench_at_cp.torque.y < 0.0);
  }

  // (b) Pure positive sideslip: alpha = 0, beta = +15 deg.
  {
    const Vec3 v_beta(v * std::cos(ang), v * std::sin(ang), 0.0);
    const double exp_fy = -km_term * (v * std::sin(ang));

    PropulsionState st_pull, st_push;
    PropulsionInput in;
    in.cmd_throttle = 1.0;
    in.has_new_cmd = true;
    in.battery_voltage = 12.6;
    in.rho = rho;
    in.v_disk_frd = v_beta;
    in.axis_frd = Vec3(1.0, 0.0, 0.0);
    in.cp_frd = cp_frd;
    in.sim_time_s = 0.01;
    in.dt_s = 0.01;

    in.disk_pos_frd = puller_pos;
    const PropulsionOutput o_pull = PropulsionRotorModel::Step(
        cfg, st_pull, in);
    in.disk_pos_frd = pusher_pos;
    const PropulsionOutput o_push = PropulsionRotorModel::Step(
        cfg, st_push, in);

    EXPECT_NEAR(o_pull.force_h_frd.y, exp_fy, 1e-12);
    EXPECT_NEAR(o_push.force_h_frd.y, exp_fy, 1e-12);
    // Puller yaws nose-left (Mz < 0, destabilizing away from beta > 0);
    // pusher yaws nose-right (Mz > 0, stabilizing weathercock into wind).
    EXPECT_NEAR(o_pull.wrench_at_cp.torque.z, +0.34 * exp_fy, 1e-12);
    EXPECT_NEAR(o_push.wrench_at_cp.torque.z, -0.34 * exp_fy, 1e-12);
    EXPECT_TRUE(o_pull.wrench_at_cp.torque.z < 0.0);
    EXPECT_TRUE(o_push.wrench_at_cp.torque.z > 0.0);
  }
}

// 19. ActuatorDynamics: delay, slew, lag, clamp, deadband, timeout, pause,
// reset (T10).
void TestActuatorDynamicsChain()
{
  // (a) Pure delay + slew rate + first-order lag + clamp.
  ActuatorConfig cfg;
  cfg.init_angle = 0.0;
  cfg.min_angle = -0.5;
  cfg.max_angle = 0.5;
  cfg.delay = 0.015;
  cfg.max_rate = 8.0;
  cfg.time_constant = 0.030;

  ActuatorState st;
  st.Reset(cfg.init_angle);
  const double dt = 0.001;
  double t = 0.0;

  // Command 0.8 rad (clamped to 0.5 rad) at t = 0; must remain 0 for 15 ms.
  for (int k = 0; k < 15; ++k)
  {
    const ActuatorOutput o = ActuatorDynamics::Step(
        cfg, st, 0.8, true, t, dt);
    EXPECT_NEAR(o.cmd_effective, 0.5, 1e-12);
    EXPECT_NEAR(o.actual_angle, 0.0, 1e-15);
    t += dt;
  }

  // At t = 0.015 s delay releases; slewed moves by max_rate*dt = 0.008 rad.
  const ActuatorOutput o15 = ActuatorDynamics::Step(cfg, st, 0.8, true, t, dt);
  EXPECT_NEAR(o15.cmd_delayed, 0.5, 1e-12);
  EXPECT_NEAR(o15.slewed_angle, 0.008, 1e-12);
  const double exp_lag1 = 0.008 * (1.0 - std::exp(-dt / cfg.time_constant));
  EXPECT_NEAR(o15.actual_angle, exp_lag1, 1e-12);
  t += dt;

  // A pause must retain the limited command and ignore new messages.
  const double last_cmd_time = st.last_cmd_time_s;
  const ActuatorOutput o_pause = ActuatorDynamics::Step(
      cfg, st, -0.8, true, t, 0.0);
  EXPECT_NEAR(o_pause.cmd_effective, 0.5, 1e-12);
  EXPECT_NEAR(st.last_cmd_time_s, last_cmd_time, 1e-15);
  EXPECT_NEAR(o_pause.cmd_delayed, o15.cmd_delayed, 1e-15);
  EXPECT_NEAR(o_pause.actual_angle, o15.actual_angle, 1e-15);
  EXPECT_NEAR(o_pause.slewed_angle, o15.slewed_angle, 1e-15);

  // Run 500 ms more: converges to clamped max_angle = 0.5 rad.
  ActuatorOutput o_end = o15;
  for (int k = 0; k < 500; ++k)
  {
    o_end = ActuatorDynamics::Step(cfg, st, 0.8, true, t, dt);
    t += dt;
  }
  EXPECT_NEAR(o_end.actual_angle, 0.5, 1e-4);

  // (b) Pure first-order lag exact exponential check (delay=0, max_rate=0).
  ActuatorConfig lag_cfg;
  lag_cfg.time_constant = 0.030;
  ActuatorState lag_st;
  lag_st.Reset(0.0);
  ActuatorOutput o_lag;
  for (int k = 0; k < 30; ++k)
  {
    o_lag = ActuatorDynamics::Step(lag_cfg, lag_st, 0.4, true, k * dt, dt);
  }
  EXPECT_NEAR(o_lag.actual_angle, 0.4 * (1.0 - std::exp(-1.0)), 1e-12);

  // (c) Deadband ignores tiny step <= deadband and moves on larger step.
  ActuatorConfig db_cfg;
  db_cfg.deadband = 0.01;
  ActuatorState db_st;
  db_st.Reset(0.0);
  EXPECT_NEAR(ActuatorDynamics::Step(
      db_cfg, db_st, 0.005, true, 0.001, 0.001).actual_angle, 0.0, 1e-15);
  EXPECT_NEAR(ActuatorDynamics::Step(
      db_cfg, db_st, 0.25, true, 0.002, 0.001).actual_angle, 0.25, 1e-12);

  // (d) Timeout return-to-init & Reset.
  ActuatorConfig to_cfg;
  to_cfg.init_angle = 0.05;
  to_cfg.cmd_timeout = 0.1;
  to_cfg.timeout_return_to_init = true;
  ActuatorState to_st;
  to_st.Reset(to_cfg.init_angle);
  EXPECT_NEAR(ActuatorDynamics::Step(
      to_cfg, to_st, 0.30, true, 0.01, 0.01).actual_angle, 0.30, 1e-12);
  const ActuatorOutput o_to = ActuatorDynamics::Step(
      to_cfg, to_st, 0.30, false, 0.20, 0.01);
  EXPECT_TRUE(o_to.cmd_timed_out);
  EXPECT_NEAR(o_to.actual_angle, 0.05, 1e-12);

  // A timed-out hold still respects the lower limit on a nonpositive dt.
  to_cfg.min_angle = -0.5;
  to_cfg.timeout_return_to_init = false;
  ActuatorDynamics::Step(to_cfg, to_st, -0.8, true, 0.21, dt);
  const ActuatorOutput held = ActuatorDynamics::Step(
      to_cfg, to_st, 0.0, false, 0.40, -dt);
  EXPECT_TRUE(held.cmd_timed_out);
  EXPECT_NEAR(held.cmd_effective, -0.5, 1e-12);

  st.Reset(0.02);
  EXPECT_NEAR(st.actual_angle, 0.02, 1e-15);
  EXPECT_TRUE(!st.has_cmd);
  EXPECT_TRUE(st.delay_queue.empty());
}

// 20. T14 full-envelope continuity: 360-deg alpha sweep, pure sideflow,
// reverse flow sideslip continuity, and local inflow cancellation.
void TestFullEnvelopeContinuityT14()
{
  FixedWingParams p = MakeAdvancedPlaneParams();
  p.full_envelope_mode = true;
  p.Cem_fp = -0.25;

  const double v = 10.0;
  const double span = std::sqrt(p.area * p.AR);

  auto evalAlpha = [&](double _deg) -> AeroOutput
  {
    const double rad = _deg * kDegToRad;
    AeroState st;
    st.v_air_frd = Vec3(v * std::cos(rad), 0.0, v * std::sin(rad));
    st.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
    return FixedWingAero::Compute(p, st);
  };

  // (a) Full [-180, +180] deg sweep: zero NaN, smooth across +-180 & +-90.
  for (int deg = -180; deg <= 180; ++deg)
  {
    const AeroOutput o = evalAlpha(static_cast<double>(deg));
    EXPECT_TRUE(o.total.IsFinite());
  }

  const AeroOutput o_pos1799 = evalAlpha(+179.9);
  const AeroOutput o_neg1799 = evalAlpha(-179.9);
  EXPECT_TRUE(std::abs(o_pos1799.total.torque.y - o_neg1799.total.torque.y) <
      0.01);
  EXPECT_TRUE(std::abs(o_pos1799.total.force.z - o_neg1799.total.force.z) <
      0.01);

  const AeroOutput o_899 = evalAlpha(89.9);
  const AeroOutput o_901 = evalAlpha(90.1);
  EXPECT_TRUE(std::abs(o_901.total.torque.y - o_899.total.torque.y) < 0.02);

  // (b) Pure sideflow V = (0, +-10, 0): non-zero physical Fy, Mx, Mz, exact
  // antisymmetry, zero longitudinal forces, zero NaN.
  AeroState s_side_p;
  s_side_p.v_air_frd = Vec3(0.0, +10.0, 0.0);
  s_side_p.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
  AeroState s_side_n = s_side_p;
  s_side_n.v_air_frd = Vec3(0.0, -10.0, 0.0);

  const AeroOutput o_sp = FixedWingAero::Compute(p, s_side_p);
  const AeroOutput o_sn = FixedWingAero::Compute(p, s_side_n);
  EXPECT_TRUE(o_sp.total.IsFinite());
  EXPECT_TRUE(o_sn.total.IsFinite());
  EXPECT_NEAR(o_sp.beta, +0.5 * kPi, 1e-12);
  EXPECT_NEAR(o_sn.beta, -0.5 * kPi, 1e-12);
  EXPECT_NEAR(o_sp.total.force.x, 0.0, 1e-12);
  EXPECT_NEAR(o_sp.total.force.z, 0.0, 1e-12);

  const double q_side = 0.5 * p.rho * 100.0;
  const double exp_fy = p.CYb * (0.5 * kPi) * q_side * p.area;
  const double exp_mx = p.Cellb * (0.5 * kPi) * q_side * p.area * span;
  const double exp_mz = p.Cenb * (0.5 * kPi) * q_side * p.area * span;
  EXPECT_NEAR(o_sp.total.force.y, exp_fy, 1e-12);
  EXPECT_NEAR(o_sp.total.torque.x, exp_mx, 1e-12);
  EXPECT_NEAR(o_sp.total.torque.z, exp_mz, 1e-12);
  EXPECT_TRUE(o_sp.total.force.y < 0.0);   // resists +Y sideslip
  EXPECT_TRUE(o_sp.total.torque.z > 0.0);  // weathercock yaw right
  EXPECT_NEAR(o_sn.total.force.y, -o_sp.total.force.y, 1e-12);
  EXPECT_NEAR(o_sn.total.torque.x, -o_sp.total.torque.x, 1e-12);
  EXPECT_NEAR(o_sn.total.torque.z, -o_sp.total.torque.z, 1e-12);

  // (c) Reverse flow with tiny sideslip (-10, +-0.01, 0): continuous beta,
  // no +-2*pi jump!
  AeroState s_rev_p;
  s_rev_p.v_air_frd = Vec3(-10.0, +0.01, 0.0);
  s_rev_p.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
  AeroState s_rev_n = s_rev_p;
  s_rev_n.v_air_frd = Vec3(-10.0, -0.01, 0.0);

  const AeroOutput o_rp = FixedWingAero::Compute(p, s_rev_p);
  const AeroOutput o_rn = FixedWingAero::Compute(p, s_rev_n);
  EXPECT_TRUE(o_rp.total.IsFinite() && o_rn.total.IsFinite());
  EXPECT_TRUE(std::abs(o_rp.beta - o_rn.beta) < 0.003);
  EXPECT_TRUE(std::abs(o_rp.total.torque.z - o_rn.total.torque.z) < 0.05);

  // (d) Local inflow cancellation (V_air directly cancels slipstream so
  // V_local ~= 0): finite, zero NaN.
  FixedWingParams p_blow = p;
  PropellerConfig prop = MakePullerProp();
  prop.wing_immersion = 0.25;
  p_blow.propellers.push_back(prop);
  p_blow.control_surfaces[2].propeller_index = 0;
  p_blow.control_surfaces[2].propwash_factor = 0.85;

  const SlipstreamResult sr = Slipstream::Compute(
      Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0), prop, 6.0, p.rho);
  AeroState s_cancel;
  // Backward freestream V_x = -dv_s makes V_a = max(0, -dv_s) = 0, so
  // V_local = (-dv_s, 0, 0) + (+dv_s, 0, 0) == (0, 0, 0)!
  s_cancel.v_air_frd = Vec3(-sr.dv_s, 0.0, 0.0);
  s_cancel.control_deflections_rad = {0.0, 0.0, 0.2, 0.0};
  s_cancel.propeller_states = {
      PropellerState{6.0, false, Vec3(1.0, 0.0, 0.0)}};
  const AeroOutput o_cancel = FixedWingAero::Compute(p_blow, s_cancel);
  EXPECT_TRUE(o_cancel.total.IsFinite());
  EXPECT_TRUE(o_cancel.wing_slipstream_delta.IsFinite());
  EXPECT_TRUE(o_cancel.control_slipstream_delta.IsFinite());
}

// 21. Propulsion throttle clamping for out-of-range inputs (<0, >1, raw PWM).
void TestPropulsionThrottleOutOfRangeClamp()
{
  PropulsionConfig cfg;
  cfg.max_thrust = 10.0;
  cfg.max_rpm = 12000.0;
  cfg.thrust_expo = 0.30;
  cfg.prop_radius = 0.11;
  cfg.nominal_voltage = 12.6;

  const std::vector<double> neg_vals = {-100.0, -0.5, -1e-6};
  for (double u : neg_vals)
  {
    PropulsionState st;
    PropulsionInput in;
    in.cmd_throttle = u;
    in.has_new_cmd = true;
    in.battery_voltage = 12.6;
    in.sim_time_s = 0.01;
    in.dt_s = 0.01;
    const PropulsionOutput out = PropulsionRotorModel::Step(cfg, st, in);
    EXPECT_TRUE(out.wrench_at_cp.IsFinite());
    EXPECT_NEAR(out.effective_thrust, 0.0, 1e-15);
  }

  const std::vector<double> hi_vals = {1.05, 2.0, 1500.0, 2000.0};
  for (double u : hi_vals)
  {
    PropulsionState st;
    PropulsionInput in;
    in.cmd_throttle = u;
    in.has_new_cmd = true;
    in.battery_voltage = 12.6;
    in.sim_time_s = 0.01;
    in.dt_s = 0.01;
    const PropulsionOutput out = PropulsionRotorModel::Step(cfg, st, in);
    EXPECT_TRUE(out.wrench_at_cp.IsFinite());
    EXPECT_NEAR(out.effective_thrust, cfg.max_thrust, 1e-12);
  }
}

// 22. T14 6-DoF spherical limit convergence across reverse flow and pure
// sideflow poles (all 5 limits.cc cases + CYa/Cella/Cena + propwash).
void TestFullEnvelopeSphericalLimitConvergence()
{
  enum class LimitPath
  {
    ReverseZ,  // (-10, 0, +-eps)
    SideX,     // (+-eps, 10, 0)
    SideZ,     // (0, 10, +-eps)
  };

  auto checkConvergence = [](const FixedWingParams &_p,
                             const AeroState &_baseState,
                             LimitPath _path)
  {
    const std::vector<double> epsilons = {1e-2, 1e-4, 1e-6, 1e-8};
    double prev_df = 1e9;
    double prev_dmx = 1e9;
    double prev_dmy = 1e9;
    double prev_dmz = 1e9;

    for (double eps : epsilons)
    {
      auto eval = [&](double _h) -> Wrench
      {
        AeroState st = _baseState;
        if (_path == LimitPath::ReverseZ)
        {
          st.v_air_frd = Vec3(-10.0, 0.0, _h);
        }
        else if (_path == LimitPath::SideX)
        {
          st.v_air_frd = Vec3(_h, 10.0, 0.0);
        }
        else
        {
          st.v_air_frd = Vec3(0.0, 10.0, _h);
        }
        const AeroOutput out = FixedWingAero::Compute(_p, st);
        EXPECT_TRUE(out.total.IsFinite());
        return out.total;
      };

      const Wrench wp = eval(+eps);
      const Wrench wm = eval(-eps);
      const double df = (wp.force - wm.force).Norm();
      const double dmx = std::abs(wp.torque.x - wm.torque.x);
      const double dmy = std::abs(wp.torque.y - wm.torque.y);
      const double dmz = std::abs(wp.torque.z - wm.torque.z);

      EXPECT_TRUE(df <= prev_df + 1e-12);
      EXPECT_TRUE(dmx <= prev_dmx + 1e-12);
      EXPECT_TRUE(dmy <= prev_dmy + 1e-12);
      EXPECT_TRUE(dmz <= prev_dmz + 1e-12);

      prev_df = df;
      prev_dmx = dmx;
      prev_dmy = dmy;
      prev_dmz = dmz;
    }

    EXPECT_TRUE(prev_df < 1e-5);
    EXPECT_TRUE(prev_dmx < 1e-5);
    EXPECT_TRUE(prev_dmy < 1e-5);
    EXPECT_TRUE(prev_dmz < 1e-5);
  };

  // (1) Neutral reverse & sideflow.
  FixedWingParams p = MakeAdvancedPlaneParams();
  p.full_envelope_mode = true;
  p.Cem_fp = -0.25;
  AeroState s_empty;
  s_empty.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
  checkConvergence(p, s_empty, LimitPath::ReverseZ);
  checkConvergence(p, s_empty, LimitPath::SideX);
  checkConvergence(p, s_empty, LimitPath::SideZ);

  // (2) Aileron reverse without and with Cen_ctrl_alpha = -0.30.
  AeroState s_ail = s_empty;
  s_ail.control_deflections_rad = {0.2, 0.0, 0.0, 0.0};
  checkConvergence(p, s_ail, LimitPath::ReverseZ);
  FixedWingParams p_ail = p;
  p_ail.control_surfaces[0].Cen_ctrl_alpha = -0.30;
  checkConvergence(p_ail, s_ail, LimitPath::ReverseZ);
  checkConvergence(p_ail, s_ail, LimitPath::SideX);
  checkConvergence(p_ail, s_ail, LimitPath::SideZ);

  // (3) Elevator sideflow with post_stall_effectiveness = 0.55.
  FixedWingParams p_elev = p;
  p_elev.control_surfaces[2].post_stall_effectiveness = 0.55;
  AeroState s_elev = s_empty;
  s_elev.control_deflections_rad = {0.0, 0.0, 0.25, 0.0};
  checkConvergence(p_elev, s_elev, LimitPath::SideX);
  checkConvergence(p_elev, s_elev, LimitPath::SideZ);
  checkConvergence(p_elev, s_elev, LimitPath::ReverseZ);

  // (4) Roll rate sideflow with roll_damping_post_stall = 0.25.
  FixedWingParams p_roll = p;
  p_roll.roll_damping_post_stall = 0.25;
  AeroState s_roll = s_empty;
  s_roll.omega_frd.x = 1.0;
  checkConvergence(p_roll, s_roll, LimitPath::SideX);
  checkConvergence(p_roll, s_roll, LimitPath::SideZ);
  checkConvergence(p_roll, s_roll, LimitPath::ReverseZ);

  // (5) Non-zero CYa, Cella, Cena across all 3 poles.
  FixedWingParams p_asym = p;
  p_asym.CYa = 0.15;
  p_asym.Cella = -0.08;
  p_asym.Cena = 0.12;
  checkConvergence(p_asym, s_empty, LimitPath::ReverseZ);
  checkConvergence(p_asym, s_empty, LimitPath::SideX);
  checkConvergence(p_asym, s_empty, LimitPath::SideZ);

  // (6) Blown control surface & immersed wing with T = 6 N across all 3 poles.
  FixedWingParams p_blown = p_asym;
  PropellerConfig prop = MakePullerProp();
  prop.wing_immersion = 0.25;
  p_blown.propellers.push_back(prop);
  p_blown.control_surfaces[0].Cen_ctrl_alpha = -0.30;
  p_blown.control_surfaces[0].post_stall_effectiveness = 0.30;
  p_blown.control_surfaces[0].propeller_index = 0;
  p_blown.control_surfaces[0].propwash_factor = 0.50;
  p_blown.control_surfaces[2].post_stall_effectiveness = 0.55;
  p_blown.control_surfaces[2].propeller_index = 0;
  p_blown.control_surfaces[2].propwash_factor = 0.85;
  AeroState s_blown;
  s_blown.control_deflections_rad = {0.2, 0.0, 0.25, 0.0};
  s_blown.propeller_states = {
      PropellerState{6.0, false, Vec3(1.0, 0.0, 0.0)}};
  checkConvergence(p_blown, s_blown, LimitPath::ReverseZ);
  checkConvergence(p_blown, s_blown, LimitPath::SideX);
  checkConvergence(p_blown, s_blown, LimitPath::SideZ);
}

// 23. Reverse-flow steepness sensitivity across M in {3, 5, 15} for both
// whole-airframe Compute and immersed wing, plus compatibility mode parity.
void TestFullEnvelopeReverseFlowSteepnessSensitivity()
{
  const std::vector<double> steepnesses = {3.0, 5.0, 15.0};
  const std::vector<double> epsilons = {1e-2, 1e-4, 1e-6, 1e-8};

  auto checkWrenchConvergence = [&](auto &&_evalWrench)
  {
    double prev[6] = {1e9, 1e9, 1e9, 1e9, 1e9, 1e9};
    for (double eps : epsilons)
    {
      const Wrench wp = _evalWrench(+eps);
      const Wrench wm = _evalWrench(-eps);
      EXPECT_TRUE(wp.IsFinite());
      EXPECT_TRUE(wm.IsFinite());

      const Wrench dw = wp - wm;
      const double mag[6] = {
          std::abs(dw.force.x),
          std::abs(dw.force.y),
          std::abs(dw.force.z),
          std::abs(dw.torque.x),
          std::abs(dw.torque.y),
          std::abs(dw.torque.z),
      };
      for (int c = 0; c < 6; ++c)
      {
        EXPECT_TRUE(mag[c] <= prev[c] + 1e-12);
        prev[c] = mag[c];
      }
    }
    for (int c = 0; c < 6; ++c)
    {
      EXPECT_TRUE(prev[c] < 1e-5);
    }
  };

  for (double m : steepnesses)
  {
    // (a) Whole-airframe Compute at (-10, 0, +-eps).
    FixedWingParams p = MakeAdvancedPlaneParams();
    p.full_envelope_mode = true;
    p.M = m;
    p.Cem_fp = -0.25;
    p.CYa = 0.15;
    p.Cella = -0.08;
    p.Cena = 0.12;

    AeroState s_empty;
    s_empty.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
    checkWrenchConvergence([&](double _h) -> Wrench
    {
      AeroState st = s_empty;
      st.v_air_frd = Vec3(-10.0, 0.0, _h);
      return FixedWingAero::Compute(p, st).total;
    });

    // (b) Immersed wing (wing_immersion > 0) via Compute AND direct
    // ComputeWingSteadyWrench at (-10, 0, +-eps).
    const double span = std::sqrt(p.area * p.AR);
    checkWrenchConvergence([&](double _h) -> Wrench
    {
      return FixedWingAero::ComputeWingSteadyWrench(
          p, Vec3(-10.0, 0.0, _h), 0.25, span, p.mac);
    });

    FixedWingParams p_imm = p;
    PropellerConfig prop = MakePullerProp();
    prop.wing_immersion = 0.25;
    prop.immersed_cp_frd = Vec3(-0.18, 0.10, -0.02);
    p_imm.propellers.push_back(prop);
    for (double thrust : {2.0, 6.0})
    {
      checkWrenchConvergence([&](double _h) -> Wrench
      {
        AeroState st = s_empty;
        st.v_air_frd = Vec3(-10.0, 0.0, _h);
        st.propeller_states = {
            PropellerState{thrust, false, Vec3(1.0, 0.0, 0.0)}};
        const AeroOutput out = FixedWingAero::Compute(p_imm, st);
        EXPECT_TRUE(out.wing_slipstream_delta.IsFinite());
        return out.total;
      });
      checkWrenchConvergence([&](double _h) -> Wrench
      {
        AeroState st = s_empty;
        st.v_air_frd = Vec3(-10.0, 0.0, _h);
        st.propeller_states = {
            PropellerState{thrust, false, Vec3(1.0, 0.0, 0.0)}};
        return FixedWingAero::Compute(p_imm, st).wing_slipstream_delta;
      });
    }
  }

  // (c) Small-angle derivatives at alpha = 0 in full_envelope_mode match CLa
  // and Cema (sin(alpha) = alpha + O(alpha^3)).
  {
    FixedWingParams p = MakeAdvancedPlaneParams();
    p.full_envelope_mode = true;
    p.Cem_fp = -0.25;
    const double v = 16.0;
    const double da = 1e-6;
    const double q = 0.5 * p.rho * v * v;
    const double sigma0 = ComputeStallSigmoid(0.0, p.alpha_stall, p.M);

    AeroState sp, sm;
    sp.v_air_frd = Vec3(v * std::cos(+da), 0.0, v * std::sin(+da));
    sm.v_air_frd = Vec3(v * std::cos(-da), 0.0, v * std::sin(-da));
    sp.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
    sm.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};
    const AeroOutput op = FixedWingAero::Compute(p, sp);
    const AeroOutput om = FixedWingAero::Compute(p, sm);

    const double dcl_da = (op.CL_base - om.CL_base) / (2.0 * da);
    const double dcm_da = (op.total.torque.y - om.total.torque.y) /
        (2.0 * da * q * p.area * p.mac);
    const double exp_dcl = (1.0 - sigma0) * p.CLa;
    const double exp_dcm = (1.0 - sigma0) * p.Cema + sigma0 * 2.0 * p.Cem_fp;
    EXPECT_NEAR(dcl_da, exp_dcl, 1e-7);
    EXPECT_NEAR(dcm_da, exp_dcm, 1e-7);
  }

  // (d) Compatibility mode (full_envelope_mode = false) remains bit-identical
  // to upstream formulas (including pre-stall alpha and piecewise Cem).
  {
    FixedWingParams p = MakeAdvancedPlaneParams();
    p.full_envelope_mode = false;
    p.M = 3.0;
    const double span = std::sqrt(p.area * p.AR);
    const Vec3 v_air(14.0, 1.1, 2.8);
    AeroState st;
    st.v_air_frd = v_air;
    st.control_deflections_rad = {0.0, 0.0, 0.0, 0.0};

    const AeroOutput out = FixedWingAero::Compute(p, st);
    const Wrench wing_w = FixedWingAero::ComputeWingSteadyWrench(
        p, v_air, 1.0, span, p.mac);

    const double speed_ld = std::hypot(v_air.x, v_air.z);
    const double alpha = std::atan2(v_air.z, v_air.x);
    const double beta = std::atan2(v_air.y, v_air.x);
    const double q = 0.5 * p.rho * speed_ld * speed_ld;
    const double sigma = ComputeStallSigmoid(alpha, p.alpha_stall, p.M);
    const double sin_a = std::sin(alpha);
    const double cos_a = std::cos(alpha);
    const double exp_cl = (1.0 - sigma) * (p.CL0 + p.CLa * alpha) +
        sigma * (2.0 * (alpha / std::abs(alpha)) * sin_a * sin_a * cos_a) +
        p.CLb * beta;
    const double exp_cem = p.Cem0 + p.Cema * alpha;
    const double exp_pm = (exp_cem * q + p.Cemb * beta * q) *
        (p.area * p.mac);

    EXPECT_TRUE(out.CL_base == exp_cl);
    EXPECT_TRUE(out.total.torque.y == exp_pm);
    EXPECT_VEC_NEAR(wing_w.force, out.total.force, 1e-14);
    EXPECT_VEC_NEAR(wing_w.torque, out.total.torque, 1e-14);
  }
}

void RunTest(const std::string &_name, void (*_fn)())
{
  ++gTestsRun;
  try
  {
    _fn();
    std::cout << "[  PASSED  ] " << _name << std::endl;
  }
  catch (const std::exception &e)
  {
    ++gTestsFailed;
    std::cerr << "[  FAILED  ] " << _name << ": " << e.what() << std::endl;
  }
}

}  // namespace

int main()
{
  RunTest("DegToRadConversion", TestDegToRadConversion);
  RunTest("ZeroThrustAsymmetricImmersedCp", TestZeroThrustAsymmetricImmersedCp);
  RunTest("ImmersedWingOrigin", TestImmersedWingOrigin);
  RunTest("ZeroSpeedBoundary", TestZeroSpeedBoundary);
  RunTest("AlphaZeroNoNan", TestAlphaZeroNoNan);
  RunTest("UpstreamBaselineParity", TestUpstreamBaselineParity);
  RunTest("RankineFroudeStaticLinearThrustLaw",
      TestRankineFroudeStaticLinearThrustLaw);
  RunTest("ForwardSpeedDecay", TestForwardSpeedDecay);
  RunTest("BlownWingStallDelay", TestBlownWingStallDelay);
  RunTest("StallAttenuationAndPropwashRecovery",
      TestStallAttenuationAndPropwashRecovery);
  RunTest("QuadraticDragAndTotalDragNonNegative",
      TestQuadraticDragAndTotalDragNonNegative);
  RunTest("SwirlPolarityAndCounterRotatingCancellation",
      TestSwirlPolarityAndCounterRotatingCancellation);
  RunTest("DifferentialTwinPropRollingMoment",
      TestDifferentialTwinPropRollingMoment);
  RunTest("RollDampingPostStallAndAdverseYaw",
      TestRollDampingPostStallAndAdverseYaw);
  RunTest("LowSpeedBlownElevatorDragNonNegative",
      TestLowSpeedBlownElevatorDragNonNegative);
  RunTest("TiltWakeAlignmentExit", TestTiltWakeAlignmentExit);
  RunTest("PropulsionVoltageExpoSlewLagInertialTorque",
      TestPropulsionVoltageExpoSlewLagInertialTorque);
  RunTest("PropulsionAxialInflowPitchSpeedDecay",
      TestPropulsionAxialInflowPitchSpeedDecay);
  RunTest("PropulsionHForcePullerVsPusher", TestPropulsionHForcePullerVsPusher);
  RunTest("ActuatorDynamicsChain", TestActuatorDynamicsChain);
  RunTest("FullEnvelopeContinuityT14", TestFullEnvelopeContinuityT14);
  RunTest("PropulsionThrottleOutOfRangeClamp",
      TestPropulsionThrottleOutOfRangeClamp);
  RunTest("FullEnvelopeSphericalLimitConvergence",
      TestFullEnvelopeSphericalLimitConvergence);
  RunTest("FullEnvelopeReverseFlowSteepnessSensitivity",
      TestFullEnvelopeReverseFlowSteepnessSensitivity);

  std::cout << "\nSummary: " << (gTestsRun - gTestsFailed) << "/" << gTestsRun
            << " tests passed." << std::endl;
  return (gTestsFailed == 0) ? 0 : 1;
}
