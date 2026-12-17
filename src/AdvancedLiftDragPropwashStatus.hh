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

#ifndef SRC_ADVANCEDLIFTDRAGPROPWASHSTATUS_HH_
#define SRC_ADVANCEDLIFTDRAGPROPWASHSTATUS_HH_

#include <string>

#include "AdvancedLiftDragPropwashSdf.hh"

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{
namespace advanced_lift_drag_detail
{

/// \brief Serialize diagnostic status snapshot into compact JSON.
std::string SerializeStatusJson(
    double _simTimeSec,
    double _batteryVoltage,
    const PluginData &_data,
    const ardupilot_gazebo::aero::AeroOutput &_aeroOut,
    const ardupilot_gazebo::aero::Wrench &_propWrench,
    const ardupilot_gazebo::aero::Wrench &_totalWrench);

/// \brief Rate-limited publish of diagnostic JSON status to <status_topic>.
void MaybePublishStatus(
    double _simTimeSec,
    double _batteryVoltage,
    PluginData &_data,
    const ardupilot_gazebo::aero::AeroOutput &_aeroOut,
    const ardupilot_gazebo::aero::Wrench &_propWrench,
    const ardupilot_gazebo::aero::Wrench &_totalWrench);

}  // namespace advanced_lift_drag_detail
}  // namespace systems
}
}  // namespace sim
}  // namespace gz

#endif  // SRC_ADVANCEDLIFTDRAGPROPWASHSTATUS_HH_
