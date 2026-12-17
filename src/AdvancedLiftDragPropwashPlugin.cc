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

#include "AdvancedLiftDragPropwashPlugin.hh"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Profiler.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Wind.hh>

#include "AdvancedLiftDragPropwashSdf.hh"
#include "AdvancedLiftDragPropwashStatus.hh"
#include "aero/ActuatorDynamics.hh"
#include "aero/FixedWingAero.hh"
#include "aero/PropulsionRotorModel.hh"

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{

namespace detail = advanced_lift_drag_detail;

namespace
{

struct FrdWorldBasis
{
  math::Vector3d bx{math::Vector3d::UnitX};
  math::Vector3d by{math::Vector3d::UnitY};
  math::Vector3d bz{math::Vector3d::UnitZ};
};

struct StepContext
{
  double simTimeSec{0.0};
  double dtSec{0.0};
  double batteryVoltage{0.0};
  FrdWorldBasis basis;
};

}  // namespace

class AdvancedLiftDragPropwash::Impl
{
  public: void ResetRuntimeState();

  public: void Update(const UpdateInfo &_info,
                      EntityComponentManager &_ecm);

  private: double UpdateBatteryVoltage(double _simTimeSec);

  private: void UpdateControlSurfaces(
      const StepContext &_step,
      EntityComponentManager &_ecm,
      ardupilot_gazebo::aero::AeroState &_state);

  private: void UpdatePropellerAxis(
      size_t _index,
      const FrdWorldBasis &_basis,
      const EntityComponentManager &_ecm,
      ardupilot_gazebo::aero::PropellerState &_propState) const;

  private: double UpdateBuiltinPropeller(
      size_t _index,
      const StepContext &_step,
      const ardupilot_gazebo::aero::AeroState &_state,
      EntityComponentManager &_ecm,
      ardupilot_gazebo::aero::Wrench &_propulsionWrenchFrd);

  private: ardupilot_gazebo::aero::Wrench UpdatePropellers(
      const StepContext &_step,
      EntityComponentManager &_ecm,
      ardupilot_gazebo::aero::AeroState &_state);

  private: void ApplyWorldWrench(
      const FrdWorldBasis &_basis,
      const math::Vector3d &_cpWorld,
      const ardupilot_gazebo::aero::Wrench &_totalWrenchFrd,
      EntityComponentManager &_ecm) const;

  public: detail::PluginData data;
};

//////////////////////////////////////////////////
void AdvancedLiftDragPropwash::Impl::ResetRuntimeState()
{
  auto &d = this->data;
  if (d.voltageRx)
  {
    d.voltageRx->rxCount.store(0, std::memory_order_relaxed);
    d.voltageRx->rejectedCount.store(0, std::memory_order_relaxed);
    d.lastVoltageSeq = d.voltageRx->cmdSeq.load(std::memory_order_acquire);
  }
  d.batteryHasMsg = false;
  d.batteryLastCmdSimTimeSec = 0.0;
  d.batteryVoltage = d.nominalVoltage;

  for (auto &rt : d.propellerRuntimes)
  {
    rt.hasCmd = false;
    rt.lastCmdTimedOut = false;
    rt.warnedThrottleRange = false;
    rt.activeCmd = 0.0;
    rt.lastCmdSimTimeSec = 0.0;
    rt.lastEffectiveThrust = 0.0;
    rt.lastThrustStatic = 0.0;
    rt.lastOmega = 0.0;
    rt.propState.Reset();
    if (rt.rx)
    {
      rt.rx->rxCount.store(0, std::memory_order_relaxed);
      rt.rx->rejectedCount.store(0, std::memory_order_relaxed);
      rt.lastSeenSeq = rt.rx->cmdSeq.load(std::memory_order_acquire);
    }
  }

  for (auto &crt : d.controlRuntimes)
  {
    crt.actState.Reset(crt.actConfig.init_angle);
    crt.lastCmdTimedOut = false;
    crt.lastCmdRad = crt.actConfig.init_angle;
    crt.lastActualRad = crt.actConfig.init_angle;
    if (crt.rx)
    {
      crt.rx->rxCount.store(0, std::memory_order_relaxed);
      crt.rx->rejectedCount.store(0, std::memory_order_relaxed);
      crt.lastSeenSeq = crt.rx->cmdSeq.load(std::memory_order_acquire);
    }
  }

  d.hasStepped = false;
  d.lastSimTime = std::chrono::steady_clock::duration::zero();
  d.lastStatusPubSimTimeSec = -1.0;
  d.simStep = 0;
}

//////////////////////////////////////////////////
double AdvancedLiftDragPropwash::Impl::UpdateBatteryVoltage(
    double _simTimeSec)
{
  auto &d = this->data;
  if (d.voltageRx)
  {
    const uint64_t seq = d.voltageRx->cmdSeq.load(std::memory_order_acquire);
    if (seq != d.lastVoltageSeq)
    {
      d.batteryVoltage =
          d.voltageRx->latestVal.load(std::memory_order_relaxed);
      d.lastVoltageSeq = seq;
      d.batteryHasMsg = true;
      d.batteryLastCmdSimTimeSec = _simTimeSec;
    }
  }
  return d.batteryHasMsg ? d.batteryVoltage : d.nominalVoltage;
}

//////////////////////////////////////////////////
void AdvancedLiftDragPropwash::Impl::UpdateControlSurfaces(
    const StepContext &_step,
    EntityComponentManager &_ecm,
    ardupilot_gazebo::aero::AeroState &_state)
{
  auto &d = this->data;
  _state.control_deflections_rad.resize(d.controlRuntimes.size(), 0.0);
  for (size_t i = 0; i < d.controlRuntimes.size(); ++i)
  {
    auto &crt = d.controlRuntimes[i];
    if (crt.mode == detail::ActuatorMode::JointFollow)
    {
      double angle = 0.0;
      if (crt.jointEntity != kNullEntity)
      {
        const auto *jointPos =
            _ecm.Component<components::JointPosition>(crt.jointEntity);
        if (jointPos != nullptr && !jointPos->Data().empty())
        {
          angle = jointPos->Data()[0];
        }
      }
      crt.lastCmdTimedOut = false;
      crt.lastCmdRad = angle;
      crt.lastActualRad = angle;
      _state.control_deflections_rad[i] = angle;
    }
    else
    {
      bool hasNewCmd = false;
      double cmdRad = crt.actState.active_cmd;
      if (crt.rx)
      {
        const uint64_t seq = crt.rx->cmdSeq.load(std::memory_order_acquire);
        if (seq != crt.lastSeenSeq)
        {
          cmdRad = crt.rx->latestVal.load(std::memory_order_relaxed);
          crt.lastSeenSeq = seq;
          hasNewCmd = true;
        }
      }
      const auto actOut = ardupilot_gazebo::aero::ActuatorDynamics::Step(
          crt.actConfig, crt.actState, cmdRad, hasNewCmd,
          _step.simTimeSec, _step.dtSec);
      crt.lastCmdTimedOut = actOut.cmd_timed_out;
      crt.lastCmdRad = actOut.cmd_effective;
      crt.lastActualRad = actOut.actual_angle;
      _state.control_deflections_rad[i] = actOut.actual_angle;

      if (crt.jointEntity != kNullEntity)
      {
        _ecm.SetComponentData<components::JointPositionReset>(
            crt.jointEntity, std::vector<double>{actOut.actual_angle});
      }
    }
  }
}

//////////////////////////////////////////////////
void AdvancedLiftDragPropwash::Impl::UpdatePropellerAxis(
    size_t _index,
    const FrdWorldBasis &_basis,
    const EntityComponentManager &_ecm,
    ardupilot_gazebo::aero::PropellerState &_propState) const
{
  const auto &rt = this->data.propellerRuntimes[_index];
  if (rt.axisLinkEntity == kNullEntity)
  {
    return;
  }

  const math::Pose3d axisLinkWorldPose =
      gz::sim::worldPose(rt.axisLinkEntity, _ecm);
  const math::Vector3d axisWorld =
      axisLinkWorldPose.Rot().RotateVector(rt.axisInLink);
  const ardupilot_gazebo::aero::Vec3 dynAxisFrd =
      ardupilot_gazebo::aero::Vec3(
          axisWorld.Dot(_basis.bx),
          axisWorld.Dot(_basis.by),
          axisWorld.Dot(_basis.bz)).Normalized();
  if (dynAxisFrd.NormSq() > 1e-12)
  {
    _propState.override_axis = true;
    _propState.axis_frd = dynAxisFrd;
  }
}

//////////////////////////////////////////////////
double AdvancedLiftDragPropwash::Impl::UpdateBuiltinPropeller(
    size_t _index,
    const StepContext &_step,
    const ardupilot_gazebo::aero::AeroState &_state,
    EntityComponentManager &_ecm,
    ardupilot_gazebo::aero::Wrench &_propulsionWrenchFrd)
{
  auto &d = this->data;
  auto &rt = d.propellerRuntimes[_index];
  const auto &propCfg = d.params.propellers[_index];
  const auto &propState = _state.propeller_states[_index];
  const ardupilot_gazebo::aero::Vec3 liveAxisFrd =
      propState.override_axis ? propState.axis_frd : propCfg.axis_frd;

  bool hasNewCmd = false;
  double cmdThrottle = rt.propState.active_cmd;
  if (rt.rx)
  {
    const uint64_t seq = rt.rx->cmdSeq.load(std::memory_order_acquire);
    if (seq != rt.lastSeenSeq)
    {
      cmdThrottle = rt.rx->latestVal.load(std::memory_order_relaxed);
      rt.lastSeenSeq = seq;
      rt.lastCmdSimTimeSec = _step.simTimeSec;
      rt.hasCmd = true;
      hasNewCmd = true;

      if (!rt.warnedThrottleRange &&
          (cmdThrottle < -0.05 || cmdThrottle > 1.05))
      {
        rt.warnedThrottleRange = true;
        gzwarn << "Propeller [" << propCfg.name
               << "] received out-of-range throttle command ["
               << cmdThrottle
               << "] (expected normalized [0, 1]; check for accidental "
               << "raw PWM). Clamping to [0, 1].\n";
      }
    }
  }

  ardupilot_gazebo::aero::PropulsionInput propIn;
  propIn.cmd_throttle = cmdThrottle;
  propIn.has_new_cmd = hasNewCmd;
  propIn.battery_voltage = _step.batteryVoltage;
  propIn.rho = d.params.rho;
  propIn.v_disk_frd = _state.v_air_frd +
      _state.omega_frd.Cross(propCfg.position_frd - d.params.cp_frd);
  propIn.axis_frd = liveAxisFrd;
  propIn.disk_pos_frd = propCfg.position_frd;
  propIn.cp_frd = d.params.cp_frd;
  propIn.sim_time_s = _step.simTimeSec;
  propIn.dt_s = _step.dtSec;

  const auto propOut = ardupilot_gazebo::aero::PropulsionRotorModel::Step(
      rt.propConfig, rt.propState, propIn);

  _propulsionWrenchFrd += propOut.wrench_at_cp;

  rt.activeCmd = rt.propState.active_cmd;
  rt.lastCmdTimedOut = propOut.cmd_timed_out;
  rt.lastEffectiveThrust = propOut.effective_thrust;
  rt.lastThrustStatic = propOut.thrust_static;
  rt.lastOmega = propOut.omega;

  if (rt.visualJointEntity != kNullEntity)
  {
    _ecm.SetComponentData<components::JointVelocityCmd>(
        rt.visualJointEntity,
        std::vector<double>{propCfg.turning_direction * propOut.omega});
  }

  return propOut.effective_thrust;
}

//////////////////////////////////////////////////
ardupilot_gazebo::aero::Wrench
AdvancedLiftDragPropwash::Impl::UpdatePropellers(
    const StepContext &_step,
    EntityComponentManager &_ecm,
    ardupilot_gazebo::aero::AeroState &_state)
{
  auto &d = this->data;
  ardupilot_gazebo::aero::Wrench propulsionWrenchFrd;
  _state.propeller_states.resize(d.propellerRuntimes.size());

  for (size_t j = 0; j < d.propellerRuntimes.size(); ++j)
  {
    auto &rt = d.propellerRuntimes[j];
    this->UpdatePropellerAxis(
        j, _step.basis, _ecm, _state.propeller_states[j]);

    double thrust = 0.0;
    rt.lastCmdTimedOut = false;

    if (rt.mode == detail::PropellerMode::ExternalThrust)
    {
      if (rt.rx)
      {
        const uint64_t seq = rt.rx->cmdSeq.load(std::memory_order_acquire);
        if (seq != rt.lastSeenSeq)
        {
          rt.activeCmd = rt.rx->latestVal.load(std::memory_order_relaxed);
          rt.lastSeenSeq = seq;
          rt.lastCmdSimTimeSec = _step.simTimeSec;
          rt.hasCmd = true;
        }
      }
      if (rt.hasCmd)
      {
        if (rt.cmdTimeout > 0.0 &&
            (_step.simTimeSec - rt.lastCmdSimTimeSec) > rt.cmdTimeout)
        {
          rt.lastCmdTimedOut = true;
          thrust = 0.0;
        }
        else
        {
          thrust = std::clamp(rt.activeCmd, rt.minThrust, rt.maxThrust);
        }
      }
      rt.lastEffectiveThrust = thrust;
      rt.lastThrustStatic = thrust;
      rt.lastOmega = 0.0;
    }
    else if (rt.mode == detail::PropellerMode::JointVelocity)
    {
      const auto *jointVel =
          _ecm.Component<components::JointVelocity>(rt.jointEntity);
      double omega = 0.0;
      if (jointVel != nullptr && !jointVel->Data().empty())
      {
        omega = jointVel->Data()[0];
        thrust = std::clamp(
            rt.motorConstant * omega * omega, rt.minThrust, rt.maxThrust);
      }
      rt.lastEffectiveThrust = thrust;
      rt.lastThrustStatic = thrust;
      rt.lastOmega = omega;
    }
    else if (rt.mode == detail::PropellerMode::Builtin)
    {
      thrust = this->UpdateBuiltinPropeller(
          j, _step, _state, _ecm, propulsionWrenchFrd);
    }

    _state.propeller_states[j].effective_thrust = thrust;
  }

  return propulsionWrenchFrd;
}

//////////////////////////////////////////////////
void AdvancedLiftDragPropwash::Impl::ApplyWorldWrench(
    const FrdWorldBasis &_basis,
    const math::Vector3d &_cpWorld,
    const ardupilot_gazebo::aero::Wrench &_totalWrenchFrd,
    EntityComponentManager &_ecm) const
{
  math::Vector3d forceWorld =
      _totalWrenchFrd.force.x * _basis.bx +
      _totalWrenchFrd.force.y * _basis.by +
      _totalWrenchFrd.force.z * _basis.bz;
  math::Vector3d torqueWorld =
      _totalWrenchFrd.torque.x * _basis.bx +
      _totalWrenchFrd.torque.y * _basis.by +
      _totalWrenchFrd.torque.z * _basis.bz;

  forceWorld.Correct();
  torqueWorld.Correct();

  const math::Vector3d totalTorqueWorld =
      torqueWorld + _cpWorld.Cross(forceWorld);
  Link link(this->data.linkEntity);
  link.AddWorldWrench(_ecm, forceWorld, totalTorqueWorld);
}

//////////////////////////////////////////////////
void AdvancedLiftDragPropwash::Impl::Update(
    const UpdateInfo &_info,
    EntityComponentManager &_ecm)
{
  GZ_PROFILE("AdvancedLiftDragPropwash::Impl::Update");

  auto &d = this->data;
  const auto *worldLinVel =
      _ecm.Component<components::WorldLinearVelocity>(d.linkEntity);
  const auto *worldAngVel =
      _ecm.Component<components::WorldAngularVelocity>(d.linkEntity);
  const auto *linkWorldPose =
      _ecm.Component<components::WorldPose>(d.linkEntity);

  if (!worldLinVel || !worldAngVel || !linkWorldPose)
  {
    return;
  }

  ++d.simStep;

  StepContext step;
  step.simTimeSec = std::chrono::duration<double>(_info.simTime).count();
  step.dtSec = std::chrono::duration<double>(_info.dt).count();
  step.batteryVoltage = this->UpdateBatteryVoltage(step.simTimeSec);

  math::Vector3d windVelWorld = math::Vector3d::Zero;
  const Entity windEntity = _ecm.EntityByComponents(components::Wind());
  if (windEntity != kNullEntity)
  {
    const auto *windComp =
        _ecm.Component<components::WorldLinearVelocity>(windEntity);
    if (windComp != nullptr)
    {
      windVelWorld = windComp->Data();
    }
  }

  const auto &pose = linkWorldPose->Data();
  step.basis.bx = pose.Rot().RotateVector(d.bxLink);
  step.basis.by = pose.Rot().RotateVector(d.byLink);
  step.basis.bz = pose.Rot().RotateVector(d.bzLink);

  const math::Vector3d cpWorld = pose.Rot().RotateVector(d.cpLink);
  const math::Vector3d airVelWorld = worldLinVel->Data() +
      worldAngVel->Data().Cross(cpWorld) - windVelWorld;
  const math::Vector3d &angVelWorld = worldAngVel->Data();

  ardupilot_gazebo::aero::AeroState state;
  state.v_air_frd = ardupilot_gazebo::aero::Vec3(
      airVelWorld.Dot(step.basis.bx),
      airVelWorld.Dot(step.basis.by),
      airVelWorld.Dot(step.basis.bz));
  state.omega_frd = ardupilot_gazebo::aero::Vec3(
      angVelWorld.Dot(step.basis.bx),
      angVelWorld.Dot(step.basis.by),
      angVelWorld.Dot(step.basis.bz));

  this->UpdateControlSurfaces(step, _ecm, state);
  const ardupilot_gazebo::aero::Wrench propulsionWrenchFrd =
      this->UpdatePropellers(step, _ecm, state);

  const auto aeroOut = ardupilot_gazebo::aero::FixedWingAero::Compute(
      d.params, state);
  const ardupilot_gazebo::aero::Wrench totalWrenchFrd =
      aeroOut.total + propulsionWrenchFrd;

  this->ApplyWorldWrench(step.basis, cpWorld, totalWrenchFrd, _ecm);

  detail::MaybePublishStatus(
      step.simTimeSec, step.batteryVoltage, d,
      aeroOut, propulsionWrenchFrd, totalWrenchFrd);
}

//////////////////////////////////////////////////
AdvancedLiftDragPropwash::AdvancedLiftDragPropwash()
    : System(), dataPtr(std::make_unique<Impl>())
{
}

//////////////////////////////////////////////////
AdvancedLiftDragPropwash::~AdvancedLiftDragPropwash() = default;

//////////////////////////////////////////////////
void AdvancedLiftDragPropwash::Configure(
    const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &,
    EventManager &)
{
  this->dataPtr->data.model = Model(_entity);
  this->dataPtr->data.sdfConfig = _sdf->Clone();
}

//////////////////////////////////////////////////
void AdvancedLiftDragPropwash::PreUpdate(
    const UpdateInfo &_info,
    EntityComponentManager &_ecm)
{
  GZ_PROFILE("AdvancedLiftDragPropwash::PreUpdate");

  auto &d = this->dataPtr->data;
  if (!d.initialized)
  {
    d.validConfig = detail::LoadPluginConfig(_ecm, d.sdfConfig, d);
    d.initialized = true;

    if (d.validConfig)
    {
      Link link(d.linkEntity);
      link.EnableVelocityChecks(_ecm, true);

      for (const auto &crt : d.controlRuntimes)
      {
        if (crt.mode == detail::ActuatorMode::JointFollow &&
            crt.jointEntity != kNullEntity &&
            !_ecm.Component<components::JointPosition>(crt.jointEntity))
        {
          _ecm.CreateComponent(crt.jointEntity, components::JointPosition());
        }
      }
      for (const auto &rt : d.propellerRuntimes)
      {
        if (rt.mode == detail::PropellerMode::JointVelocity &&
            rt.jointEntity != kNullEntity &&
            !_ecm.Component<components::JointVelocity>(rt.jointEntity))
        {
          _ecm.CreateComponent(rt.jointEntity, components::JointVelocity());
        }
      }
    }
  }

  const bool isRewind =
      (_info.dt < std::chrono::steady_clock::duration::zero()) ||
      (d.hasStepped &&
       (_info.simTime == std::chrono::steady_clock::duration::zero() ||
        _info.simTime < d.lastSimTime));
  if (isRewind)
  {
    this->dataPtr->ResetRuntimeState();
    if (_info.dt < std::chrono::steady_clock::duration::zero())
    {
      gzwarn << "AdvancedLiftDragPropwash: detected jump back in time ["
             << std::chrono::duration<double>(_info.dt).count()
             << "s]. Resetting cached commands.\n";
    }
  }

  // 初始化和复位照常执行。仅在时间推进时消费新命令。
  if (_info.paused || _info.dt <= std::chrono::steady_clock::duration::zero())
  {
    return;
  }

  if (d.initialized && d.validConfig)
  {
    d.hasStepped = true;
    d.lastSimTime = _info.simTime;
    this->dataPtr->Update(_info, _ecm);
  }
}

}  // namespace systems
}
}  // namespace sim
}  // namespace gz

GZ_ADD_PLUGIN(
    gz::sim::systems::AdvancedLiftDragPropwash,
    gz::sim::System,
    gz::sim::systems::AdvancedLiftDragPropwash::ISystemConfigure,
    gz::sim::systems::AdvancedLiftDragPropwash::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
    gz::sim::systems::AdvancedLiftDragPropwash,
    "gz::sim::systems::AdvancedLiftDragPropwash")
