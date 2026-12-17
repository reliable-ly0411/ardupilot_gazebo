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

#ifndef ADVANCEDLIFTDRAGPROPWASHPLUGIN_HH_
#define ADVANCEDLIFTDRAGPROPWASHPLUGIN_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{

/// \brief 6-DoF fixed-wing aerodynamics plugin with Rankine-Froude propeller
/// slipstream, delta-load superposition, optional swirl, stall effectiveness
/// attenuation, and quadratic control-surface parasitic drag.
class AdvancedLiftDragPropwash
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate
{
  /// \brief Constructor.
  public: AdvancedLiftDragPropwash();

  /// \brief Destructor.
  public: ~AdvancedLiftDragPropwash() override;

  // Documentation inherited.
  public: void Configure(const Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &_ecm,
                         EventManager &_eventMgr) override;

  // Documentation inherited.
  public: void PreUpdate(const UpdateInfo &_info,
                         EntityComponentManager &_ecm) final;

  /// \brief Private implementation.
  private: class Impl;
  private: std::unique_ptr<Impl> dataPtr;
};

}  // namespace systems
}
}  // namespace sim
}  // namespace gz

#endif  // ADVANCEDLIFTDRAGPROPWASHPLUGIN_HH_
