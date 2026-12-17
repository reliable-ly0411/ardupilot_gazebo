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

#include "aero/FixedWingAero.hh"

#include <algorithm>
#include <cmath>
#include <vector>

#include "aero/ControlSurface.hh"
#include "aero/Slipstream.hh"

namespace ardupilot_gazebo
{
namespace aero
{

namespace
{

/// \brief Shared flow kinematics extracted for both whole-airframe baseline
/// and immersed-wing steady wrench calculations.
struct FlowKinematics
{
  bool active{false};
  double v_mag{0.0};
  double speed_ld{0.0};
  Vec3 stab_x{1.0, 0.0, 0.0};
  Vec3 stab_y{0.0, 1.0, 0.0};
  Vec3 stab_z{0.0, 0.0, 1.0};
  double alpha{0.0};
  double beta{0.0};
  double stall_angle{0.0};
  double alpha_linear{0.0};
  double q_ld{0.0};
  double hrv_ld{0.0};
  double q_tot{0.0};
  double hrv_tot{0.0};
  double sigma{0.0};
};

FlowKinematics ComputeFlowKinematics(
    const FixedWingParams &_params,
    const Vec3 &_vAirFrd)
{
  FlowKinematics k;
  k.v_mag = _vAirFrd.Norm();
  k.speed_ld = std::hypot(_vAirFrd.x, _vAirFrd.z);
  k.active = _params.full_envelope_mode
      ? (k.v_mag > kMinSpeedEps)
      : (k.speed_ld > kMinSpeedEps);
  if (!k.active)
  {
    return k;
  }

  const bool has_ld = (k.speed_ld > kMinSpeedEps);
  k.stab_x = has_ld
      ? Vec3(_vAirFrd.x / k.speed_ld, 0.0, _vAirFrd.z / k.speed_ld)
      : Vec3(1.0, 0.0, 0.0);
  k.stab_y = Vec3(0.0, 1.0, 0.0);
  k.stab_z = k.stab_x.Cross(k.stab_y);

  k.alpha = has_ld ? std::atan2(_vAirFrd.z, _vAirFrd.x) : 0.0;
  k.q_ld = 0.5 * _params.rho * k.speed_ld * k.speed_ld;
  k.hrv_ld = 0.5 * _params.rho * k.speed_ld;

  if (_params.full_envelope_mode)
  {
    k.beta = std::asin(std::clamp(_vAirFrd.y / k.v_mag, -1.0, 1.0));
    const double v_yz = std::hypot(_vAirFrd.y, _vAirFrd.z);
    k.stall_angle = std::atan2(v_yz, _vAirFrd.x);
    k.alpha_linear = _vAirFrd.z / k.v_mag;
    k.q_tot = 0.5 * _params.rho * k.v_mag * k.v_mag;
    k.hrv_tot = 0.5 * _params.rho * k.v_mag;
  }
  else
  {
    k.beta = std::atan2(_vAirFrd.y, _vAirFrd.x);
    k.stall_angle = k.alpha;
    k.alpha_linear = k.alpha;
    k.q_tot = k.q_ld;
    k.hrv_tot = k.hrv_ld;
  }

  k.sigma = ComputeStallSigmoid(
      k.stall_angle, _params.alpha_stall, _params.M);
  return k;
}

double ComputeFlatPlateCD(
    double _ar, double _k1, double _k2)
{
  const double ar_term = (_ar > kMinSpeedEps)
      ? std::max(_ar, 1.0 / _ar)
      : 0.0;
  return 2.0 / (1.0 + std::exp(_k1 + _k2 * ar_term));
}

double ComputePiecewiseCem(
    double _alpha,
    double _alphaStall,
    double _cem0,
    double _cema,
    double _cemaStall)
{
  if (_alpha > _alphaStall)
  {
    return _cem0 + (_cema * _alphaStall +
        _cemaStall * (_alpha - _alphaStall));
  }
  else if (_alpha < -_alphaStall)
  {
    return _cem0 + (-_cema * _alphaStall +
        _cemaStall * (_alpha + _alphaStall));
  }
  return _cem0 + _cema * _alpha;
}

double ComputeSteadyCL(
    const FixedWingParams &_params,
    const FlowKinematics &_fk)
{
  const double sin_a = std::sin(_fk.alpha);
  const double cos_a = std::cos(_fk.alpha);
  const double cl_pre = _params.CL0 + _params.CLa * _fk.alpha_linear;
  const double cl_post = 2.0 * SgnEps(_fk.alpha) * sin_a * sin_a * cos_a;
  return (1.0 - _fk.sigma) * cl_pre + _fk.sigma * cl_post +
      _params.CLb * _fk.beta;
}

double ComputeCemAlpha(
    const FixedWingParams &_params,
    const FlowKinematics &_fk)
{
  if (_params.full_envelope_mode)
  {
    const double cem_pre = _params.Cem0 + _params.Cema * _fk.alpha_linear;
    const double cem_post = _params.Cem_fp * std::sin(2.0 * _fk.alpha);
    return (1.0 - _fk.sigma) * cem_pre + _fk.sigma * cem_post;
  }
  return ComputePiecewiseCem(
      _fk.alpha, _params.alpha_stall, _params.Cem0,
      _params.Cema, _params.Cema_stall);
}

}  // namespace

//////////////////////////////////////////////////
Wrench FixedWingAero::ComputeWingSteadyWrench(
    const FixedWingParams &_params,
    const Vec3 &_vAirFrd,
    double _weight,
    double _span,
    double _mac)
{
  Wrench w;
  if (_weight <= 0.0)
  {
    return w;
  }

  const FlowKinematics fk = ComputeFlowKinematics(_params, _vAirFrd);
  if (!fk.active)
  {
    return w;
  }

  const double cl = ComputeSteadyCL(_params, fk);

  const double cd_fp = ComputeFlatPlateCD(
      _params.AR, _params.CD_fp_k1, _params.CD_fp_k2);
  const double cd_induced = (_params.AR > kMinSpeedEps &&
      _params.eff > kMinSpeedEps)
      ? (cl * cl) / (kPi * _params.AR * _params.eff)
      : 0.0;
  double cd = (1.0 - fk.sigma) * (_params.CD0 + cd_induced) +
      fk.sigma * std::abs(cd_fp * (0.5 - 0.5 * std::cos(2.0 * fk.alpha)));
  cd = std::max(0.0, cd);

  const double cem_alpha = ComputeCemAlpha(_params, fk);

  const double area_w = _weight * _params.area;
  const Vec3 lift = (cl * fk.q_ld * area_w) * (-fk.stab_z);
  const Vec3 drag = (cd * fk.q_ld * area_w) * (-fk.stab_x);
  const double cy_dyn = _params.CYa * fk.alpha_linear * fk.q_ld +
      _params.CYb * fk.beta * fk.q_tot;
  const Vec3 side = (cy_dyn * area_w) * fk.stab_y;

  const double cell_dyn = _params.Cella * fk.alpha_linear * fk.q_ld +
      _params.Cellb * fk.beta * fk.q_tot;
  const double cem_dyn = cem_alpha * fk.q_ld +
      _params.Cemb * fk.beta * fk.q_tot;
  const double cen_dyn = _params.Cena * fk.alpha_linear * fk.q_ld +
      _params.Cenb * fk.beta * fk.q_tot;

  w.force = lift + drag + side;
  w.torque = Vec3(
      cell_dyn * area_w * _span,
      cem_dyn * area_w * _mac,
      cen_dyn * area_w * _span);
  return w;
}

//////////////////////////////////////////////////
AeroOutput FixedWingAero::Compute(
    const FixedWingParams &_params,
    const AeroState &_state)
{
  AeroOutput out;

  const double span = (_params.area > 0.0 && _params.AR > 0.0)
      ? std::sqrt(_params.area * _params.AR)
      : 0.0;
  const double mac = (std::fabs(_params.mac) <= kMinSpeedEps &&
      span > kMinSpeedEps)
      ? (_params.area / span)
      : _params.mac;

  // Precompute propeller slipstreams at each propeller's nominal downstream
  // distance so we can both check the combined zero-speed exit guard and reuse
  // disk velocities.
  const size_t num_props = _params.propellers.size();
  std::vector<Vec3> prop_v_disk(num_props);
  std::vector<SlipstreamResult> prop_slips(num_props);
  out.propeller_diags.resize(num_props);
  bool any_slipstream = false;

  for (size_t j = 0; j < num_props; ++j)
  {
    const auto &prop = _params.propellers[j];
    const double thrust = (j < _state.propeller_states.size())
        ? _state.propeller_states[j].effective_thrust
        : 0.0;
    const Vec3 *axis_override = (j < _state.propeller_states.size() &&
        _state.propeller_states[j].override_axis)
        ? &_state.propeller_states[j].axis_frd
        : nullptr;

    prop_v_disk[j] = _state.v_air_frd +
        _state.omega_frd.Cross(prop.position_frd - _params.cp_frd);
    prop_slips[j] = Slipstream::Compute(
        _state.v_air_frd, prop_v_disk[j], prop, thrust, _params.rho,
        -1.0, axis_override);
    out.propeller_diags[j].wake_alignment = prop_slips[j].wake_alignment;
    out.propeller_diags[j].dv_s = prop_slips[j].dv_s;
    if (prop_slips[j].dv_s > kMinSpeedEps && prop_slips[j].wake_alignment > 0.0)
    {
      any_slipstream = true;
    }
  }

  const FlowKinematics fk = ComputeFlowKinematics(_params, _state.v_air_frd);
  if (!fk.active && !any_slipstream)
  {
    return out;
  }

  // 1. Whole-airframe baseline at unified cp under freestream V_air.
  if (fk.active)
  {
    out.alpha = fk.alpha;
    out.beta = fk.beta;
    out.q_inf = fk.q_tot;

    double cl = ComputeSteadyCL(_params, fk);

    double cl_ctrl_tot = 0.0;
    double cd_ctrl_tot = 0.0;
    double cy_ctrl_tot = 0.0;
    double cell_ctrl_tot = 0.0;
    double cem_ctrl_tot = 0.0;
    double cen_ctrl_tot = 0.0;

    for (size_t i = 0; i < _params.control_surfaces.size(); ++i)
    {
      const double delta_rad = (i < _state.control_deflections_rad.size())
          ? _state.control_deflections_rad[i]
          : 0.0;
      const ControlCoeffs cc =
          ControlSurfaceModel::ComputeCoeffsWithStallAngle(
              _params.control_surfaces[i], delta_rad,
              fk.stall_angle, fk.alpha_linear,
              _params.alpha_stall, _params.M, 1.0);
      cl_ctrl_tot += cc.dCL;
      cd_ctrl_tot += cc.dCD;
      cy_ctrl_tot += cc.dCY;
      cell_ctrl_tot += cc.dCell;
      cem_ctrl_tot += cc.dCem;
      cen_ctrl_tot += cc.dCen;
    }

    cl += cl_ctrl_tot;
    out.CL_base = cl;

    const double rr = _state.omega_frd.x;
    const double pr = _state.omega_frd.y;
    const double yr = _state.omega_frd.z;
    const double half_span_rr_ld = 0.5 * span * rr * fk.hrv_ld;
    const double half_mac_pr_ld = 0.5 * mac * pr * fk.hrv_ld;
    const double half_span_yr_ld = 0.5 * span * yr * fk.hrv_ld;
    const double half_span_rr_tot = 0.5 * span * rr * fk.hrv_tot;
    const double half_mac_pr_tot = 0.5 * mac * pr * fk.hrv_tot;
    const double half_span_yr_tot = 0.5 * span * yr * fk.hrv_tot;

    const Vec3 lift = (cl * fk.q_ld + _params.CLp * half_span_rr_ld +
        _params.CLq * half_mac_pr_ld + _params.CLr * half_span_yr_ld) *
        (_params.area * (-fk.stab_z));

    const double cd_fp = ComputeFlatPlateCD(
        _params.AR, _params.CD_fp_k1, _params.CD_fp_k2);
    const double cd_induced = (_params.AR > kMinSpeedEps &&
        _params.eff > kMinSpeedEps)
        ? (cl * cl) / (kPi * _params.AR * _params.eff)
        : 0.0;
    double cd = (1.0 - fk.sigma) * (_params.CD0 + cd_induced) +
        fk.sigma * std::abs(cd_fp * (0.5 - 0.5 * std::cos(2.0 * fk.alpha))) +
        cd_ctrl_tot;
    cd = std::max(0.0, cd);
    out.CD_base = cd;

    const Vec3 drag = (cd * fk.q_ld + _params.CDp * half_span_rr_ld +
        _params.CDq * half_mac_pr_ld + _params.CDr * half_span_yr_ld) *
        (_params.area * (-fk.stab_x));

    const double cy_dyn = _params.CYa * fk.alpha_linear * fk.q_ld +
        (_params.CYb * fk.beta + cy_ctrl_tot) * fk.q_tot;
    const Vec3 sideforce = (cy_dyn + _params.CYp * half_span_rr_tot +
        _params.CYq * half_mac_pr_tot + _params.CYr * half_span_yr_tot) *
        (_params.area * fk.stab_y);

    const double cem_alpha = ComputeCemAlpha(_params, fk);
    const double cem_dyn = cem_alpha * fk.q_ld +
        (_params.Cemb * fk.beta + cem_ctrl_tot) * fk.q_tot;
    const double pm = (cem_dyn + _params.Cemp * half_span_rr_tot +
        _params.Cemq * half_mac_pr_tot + _params.Cemr * half_span_yr_tot) *
        (_params.area * mac);

    const double cell_dyn = _params.Cella * fk.alpha_linear * fk.q_ld +
        (_params.Cellb * fk.beta + cell_ctrl_tot) * fk.q_tot;
    const double cellp_eff = _params.Cellp *
        ((1.0 - fk.sigma) + fk.sigma * _params.roll_damping_post_stall);
    const double rm = (cell_dyn + cellp_eff * half_span_rr_tot +
        _params.Cellq * half_mac_pr_tot + _params.Cellr * half_span_yr_tot) *
        (_params.area * span);

    const double cen_dyn = _params.Cena * fk.alpha_linear * fk.q_ld +
        (_params.Cenb * fk.beta + cen_ctrl_tot) * fk.q_tot;
    const double ym = (cen_dyn + _params.Cenp * half_span_rr_tot +
        _params.Cenq * half_mac_pr_tot + _params.Cenr * half_span_yr_tot) *
        (_params.area * span);

    out.base.force = lift + drag + sideforce;
    out.base.torque = Vec3(rm, pm, ym);
  }

  // 2. Per-control-surface slipstream delta:
  //    H_i(V_local_surf, delta_i) - H_i(V_air, delta_i)
  if (any_slipstream)
  {
    ControlSurfaceContext surf_ctx;
    surf_ctx.rho = _params.rho;
    surf_ctx.area = _params.area;
    surf_ctx.mac = mac;
    surf_ctx.span = span;
    surf_ctx.alpha_stall = _params.alpha_stall;
    surf_ctx.M = _params.M;
    surf_ctx.full_envelope_mode = _params.full_envelope_mode;

    for (size_t i = 0; i < _params.control_surfaces.size(); ++i)
    {
      const auto &cfg = _params.control_surfaces[i];
      if (cfg.propwash_factor <= 0.0 ||
          cfg.propeller_index < 0 ||
          static_cast<size_t>(cfg.propeller_index) >= num_props)
      {
        continue;
      }

      const size_t j = static_cast<size_t>(cfg.propeller_index);
      const SlipstreamResult *slip_ptr = &prop_slips[j];
      SlipstreamResult custom_slip;
      if (cfg.downstream_distance >= 0.0)
      {
        const double thrust = (j < _state.propeller_states.size())
            ? _state.propeller_states[j].effective_thrust
            : 0.0;
        const Vec3 *axis_override = (j < _state.propeller_states.size() &&
            _state.propeller_states[j].override_axis)
            ? &_state.propeller_states[j].axis_frd
            : nullptr;
        custom_slip = Slipstream::Compute(
            _state.v_air_frd, prop_v_disk[j], _params.propellers[j],
            thrust, _params.rho, cfg.downstream_distance, axis_override);
        slip_ptr = &custom_slip;
      }

      const double effective_pw =
          cfg.propwash_factor * slip_ptr->wake_alignment;
      if (slip_ptr->dv_s <= kMinSpeedEps || effective_pw <= 0.0)
      {
        continue;
      }

      const double delta_rad = (i < _state.control_deflections_rad.size())
          ? _state.control_deflections_rad[i]
          : 0.0;

      // 只叠加局部流场带来的增量，避免重复计入整机基线。
      const Wrench w_loc = ControlSurfaceModel::ComputeWrench(
          cfg, delta_rad, slip_ptr->v_local_frd, surf_ctx, effective_pw);
      const Wrench w_inf = ControlSurfaceModel::ComputeWrench(
          cfg, delta_rad, _state.v_air_frd, surf_ctx, effective_pw);

      out.control_slipstream_delta += (w_loc - w_inf);
    }

    // 3. Per-propeller immersed wing delta:
    //    W_wing_j(V_local_j) - W_wing_j(V_air) transferred from immersed_cp_j
    //    to unified cp via (immersed_cp_j - cp) x dF_wing_j.
    for (size_t j = 0; j < num_props; ++j)
    {
      const auto &prop = _params.propellers[j];
      const double effective_wi =
          prop.wing_immersion * prop_slips[j].wake_alignment;
      if (effective_wi <= 0.0 || prop_slips[j].dv_s <= kMinSpeedEps)
      {
        continue;
      }

      const Wrench w_loc = ComputeWingSteadyWrench(
          _params, prop_slips[j].v_local_frd, effective_wi, span, mac);
      const Wrench w_inf = ComputeWingSteadyWrench(
          _params, _state.v_air_frd, effective_wi, span, mac);

      Wrench dw = w_loc - w_inf;
      const Vec3 lever_frd = prop.immersed_cp_frd - _params.cp_frd;
      dw.torque += lever_frd.Cross(dw.force);

      out.wing_slipstream_delta += dw;
    }
  }

  out.total = out.base + out.control_slipstream_delta +
      out.wing_slipstream_delta;
  return out;
}

}  // namespace aero
}  // namespace ardupilot_gazebo
