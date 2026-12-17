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

#ifndef SRC_ADVANCEDLIFTDRAGPROPWASHSDF_HH_
#define SRC_ADVANCEDLIFTDRAGPROPWASHSDF_HH_

#include <gz/msgs/double.pb.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

#include "aero/ActuatorDynamics.hh"
#include "aero/PropulsionRotorModel.hh"
#include "aero/Types.hh"

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{
namespace advanced_lift_drag_detail
{

enum class PropellerMode
{
  ExternalThrust,
  JointVelocity,
  Builtin,
};

const char *PropellerModeName(PropellerMode _mode);

enum class ActuatorMode
{
  JointFollow,
  BuiltinActuator,
};

const char *ActuatorModeName(ActuatorMode _mode);

struct DoubleReceiver
{
  DoubleReceiver() = default;
  explicit DoubleReceiver(std::string _label)
      : label(std::move(_label))
  {
  }

  void OnMsg(const msgs::Double &_msg);

  std::string label;
  std::atomic<double> latestVal{0.0};
  std::atomic<uint64_t> rxCount{0};
  std::atomic<uint64_t> rejectedCount{0};
  std::atomic<uint64_t> cmdSeq{0};
};

struct PropellerRuntime
{
  PropellerMode mode{PropellerMode::ExternalThrust};
  std::string thrustTopic;
  std::string cmdTopic;
  double minThrust{0.0};
  double maxThrust{1e6};
  double cmdTimeout{0.0};
  Entity jointEntity{kNullEntity};
  Entity visualJointEntity{kNullEntity};
  double motorConstant{0.0};

  // Optional dynamic tilt link tracking (fixed disk center).
  Entity axisLinkEntity{kNullEntity};
  math::Vector3d axisInLink{math::Vector3d::UnitX};

  // Builtin propulsion configuration & mutable state.
  ardupilot_gazebo::aero::PropulsionConfig propConfig;
  ardupilot_gazebo::aero::PropulsionState propState;

  // Thread-safe transport receiver and physics-thread latched state.
  std::shared_ptr<DoubleReceiver> rx;
  uint64_t lastSeenSeq{0};
  bool hasCmd{false};
  bool lastCmdTimedOut{false};
  bool warnedThrottleRange{false};
  double lastCmdSimTimeSec{0.0};
  double activeCmd{0.0};

  // Diagnostics for status_topic.
  double lastEffectiveThrust{0.0};
  double lastThrustStatic{0.0};
  double lastOmega{0.0};
};

struct ControlSurfaceRuntime
{
  Entity jointEntity{kNullEntity};
  ActuatorMode mode{ActuatorMode::JointFollow};
  std::string cmdTopic;
  ardupilot_gazebo::aero::ActuatorConfig actConfig;
  ardupilot_gazebo::aero::ActuatorState actState;

  std::shared_ptr<DoubleReceiver> rx;
  uint64_t lastSeenSeq{0};
  bool lastCmdTimedOut{false};

  // Diagnostics for status_topic.
  double lastCmdRad{0.0};
  double lastActualRad{0.0};
};

struct PluginData
{
  Model model{kNullEntity};
  Entity linkEntity{kNullEntity};
  sdf::ElementPtr sdfConfig;

  math::Vector3d cpLink{math::Vector3d::Zero};
  math::Vector3d forwardLink{math::Vector3d::UnitX};
  math::Vector3d upwardLink{math::Vector3d::UnitZ};

  // Orthonormal FRD basis vectors expressed in the link frame.
  math::Vector3d bxLink{math::Vector3d::UnitX};
  math::Vector3d byLink{-math::Vector3d::UnitY};
  math::Vector3d bzLink{-math::Vector3d::UnitZ};

  // Battery state and telemetry.
  double nominalVoltage{12.6};
  std::string voltageTopic;
  std::shared_ptr<DoubleReceiver> voltageRx;
  uint64_t lastVoltageSeq{0};
  bool batteryHasMsg{false};
  double batteryLastCmdSimTimeSec{0.0};
  double batteryVoltage{12.6};

  // Diagnostic status publisher config.
  std::string statusTopic;
  double statusRateHz{20.0};
  double lastStatusPubSimTimeSec{-1.0};
  uint64_t simStep{0};

  ardupilot_gazebo::aero::FixedWingParams params;
  std::vector<ControlSurfaceRuntime> controlRuntimes;
  std::vector<PropellerRuntime> propellerRuntimes;

  bool initialized{false};
  bool validConfig{false};
  bool hasStepped{false};
  std::chrono::steady_clock::duration lastSimTime{0};

  // Declared last so transport subscriptions tear down before receivers.
  transport::Node node;
  transport::Node::Publisher statusPub;
};

/// \brief Project a link-frame vector into the FRD basis stored in _data.
ardupilot_gazebo::aero::Vec3 LinkToFrd(
    const PluginData &_data,
    const math::Vector3d &_v);

/// \brief Parse SDF, validate configuration strictly, resolve entities, and
/// set up transport subscriptions/advertisements. Returns true if valid.
bool LoadPluginConfig(
    const EntityComponentManager &_ecm,
    const sdf::ElementPtr &_sdf,
    PluginData &_data);

}  // namespace advanced_lift_drag_detail
}  // namespace systems
}
}  // namespace sim
}  // namespace gz

#endif  // SRC_ADVANCEDLIFTDRAGPROPWASHSDF_HH_
