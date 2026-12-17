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

#include "AdvancedLiftDragPropwashSdf.hh"

#include <gz/msgs/stringmsg.pb.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Joint.hh>
#include <gz/sim/components/Link.hh>

namespace gz
{
namespace sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{
namespace advanced_lift_drag_detail
{

namespace
{

std::string ToLowerCopy(const std::string &_s)
{
  std::string out = _s;
  std::transform(out.begin(), out.end(), out.begin(),
      [](unsigned char _c)
      {
        return static_cast<char>(std::tolower(_c));
      });
  return out;
}

void RecordSubscribedTopic(
    std::vector<std::string> &_subscribedTopics,
    const std::string &_topic)
{
  if (std::find(_subscribedTopics.begin(), _subscribedTopics.end(), _topic) ==
      _subscribedTopics.end())
  {
    _subscribedTopics.push_back(_topic);
  }
}

bool ParsePropellers(
    const EntityComponentManager &_ecm,
    const sdf::ElementPtr &_sdf,
    PluginData &_data,
    std::unordered_map<std::string, int> &_propNameToIdx,
    std::vector<std::string> &_subscribedTopics)
{
  if (!_sdf->HasElement("propeller"))
  {
    return true;
  }

  auto &p = _data.params;
  int propIdx = 0;
  for (auto elem = _sdf->GetElement("propeller"); elem;
       elem = elem->GetNextElement("propeller"), ++propIdx)
  {
    ardupilot_gazebo::aero::PropellerConfig cfg;
    PropellerRuntime rt;

    cfg.name = elem->Get<std::string>(
        "name", "prop_" + std::to_string(propIdx)).first;
    if (_propNameToIdx.count(cfg.name) > 0)
    {
      gzerr << "Duplicate <propeller><name> [" << cfg.name
            << "] in AdvancedLiftDragPropwash.\n";
      return false;
    }

    const std::string modeStr = ToLowerCopy(
        elem->Get<std::string>("mode", "external_thrust").first);
    rt.thrustTopic = elem->Get<std::string>("thrust_topic", "").first;
    rt.cmdTopic = elem->Get<std::string>("cmd_topic", "").first;
    rt.minThrust = elem->Get<double>("min_thrust", 0.0).first;
    rt.maxThrust = elem->Get<double>("max_thrust", 1e6).first;
    if (rt.minThrust > rt.maxThrust)
    {
      gzerr << "Propeller [" << cfg.name << "] has inverted thrust bounds: "
            << "<min_thrust> (" << rt.minThrust << ") > <max_thrust> ("
            << rt.maxThrust << ").\n";
      return false;
    }
    rt.cmdTimeout = elem->Get<double>("cmd_timeout", 0.0).first;
    rt.motorConstant = elem->Get<double>("motor_constant", 0.0).first;

    const double diameter = elem->Get<double>(
        "propeller_diameter", 0.0).first;
    cfg.prop_radius = 0.5 * diameter;

    const auto posLink = elem->Get<math::Vector3d>(
        "position", math::Vector3d::Zero).first;
    cfg.position_frd = LinkToFrd(_data, posLink);

    auto axisLink = elem->Get<math::Vector3d>(
        "axis", _data.forwardLink).first;
    if (axisLink.Length() < 1e-9)
    {
      gzwarn << "Propeller [" << cfg.name
             << "] has zero <axis>; falling back to <forward>.\n";
      axisLink = _data.forwardLink;
    }
    else
    {
      axisLink.Normalize();
    }
    cfg.axis_frd = LinkToFrd(_data, axisLink).Normalized();

    // Optional dynamic <axis_link> (updates orientation about fixed disk pos).
    if (elem->HasElement("axis_link"))
    {
      const std::string axisLinkName =
          elem->Get<std::string>("axis_link", "").first;
      if (!axisLinkName.empty())
      {
        const auto entities = entitiesFromScopedName(
            axisLinkName, _ecm, _data.model.Entity());
        if (entities.empty())
        {
          gzerr << "Propeller [" << cfg.name << "] <axis_link> ["
                << axisLinkName << "] not found.\n";
          return false;
        }
        const Entity axisEnt = *entities.begin();
        if (!_ecm.EntityHasComponentType(axisEnt, components::Link::typeId))
        {
          gzerr << "Propeller [" << cfg.name << "] <axis_link> ["
                << axisLinkName << "] is not a link.\n";
          return false;
        }
        rt.axisLinkEntity = axisEnt;
        rt.axisInLink = elem->Get<math::Vector3d>(
            "axis_in_link", axisLink).first;
        if (rt.axisInLink.Length() < 1e-9)
        {
          rt.axisInLink = axisLink;
        }
        else
        {
          rt.axisInLink.Normalize();
        }
      }
    }

    const auto immCpLink = elem->Get<math::Vector3d>(
        "immersed_cp", _data.cpLink).first;
    cfg.immersed_cp_frd = LinkToFrd(_data, immCpLink);

    cfg.wing_immersion = elem->Get<double>("wing_immersion", 0.0).first;
    cfg.downstream_distance = elem->Get<double>(
        "downstream_distance", 0.0).first;
    cfg.wake_efficiency = elem->Get<double>("wake_efficiency", 1.0).first;
    cfg.swirl_factor = elem->Get<double>("swirl_factor", 0.0).first;

    const std::string turnDir = ToLowerCopy(
        elem->Get<std::string>("turning_direction", "ccw").first);
    if (turnDir == "cw")
    {
      cfg.turning_direction = -1.0;
    }
    else if (turnDir == "ccw")
    {
      cfg.turning_direction = 1.0;
    }
    else
    {
      gzerr << "Propeller [" << cfg.name << "] invalid <turning_direction> ["
            << turnDir << "]; expected ccw or cw.\n";
      return false;
    }

    if (modeStr == "external_thrust")
    {
      rt.mode = PropellerMode::ExternalThrust;
      if (!rt.thrustTopic.empty())
      {
        rt.rx = std::make_shared<DoubleReceiver>(
            "propeller[" + cfg.name + "] thrust (" + rt.thrustTopic + ")");
        if (!_data.node.Subscribe(
                rt.thrustTopic, &DoubleReceiver::OnMsg, rt.rx.get()))
        {
          gzerr << "AdvancedLiftDragPropwash failed to subscribe to ["
                << rt.thrustTopic << "] for propeller [" << cfg.name << "].\n";
          return false;
        }
        RecordSubscribedTopic(_subscribedTopics, rt.thrustTopic);
      }
    }
    else if (modeStr == "joint_velocity")
    {
      rt.mode = PropellerMode::JointVelocity;
      const std::string jointName = elem->Get<std::string>(
          "joint_name", "").first;
      if (jointName.empty())
      {
        gzerr << "Propeller [" << cfg.name
              << "] mode=joint_velocity requires <joint_name>.\n";
        return false;
      }
      const auto entities = entitiesFromScopedName(
          jointName, _ecm, _data.model.Entity());
      if (entities.empty())
      {
        gzerr << "Propeller [" << cfg.name << "] joint [" << jointName
              << "] not found.\n";
        return false;
      }
      rt.jointEntity = *entities.begin();
      if (!_ecm.EntityHasComponentType(
              rt.jointEntity, components::Joint::typeId))
      {
        gzerr << "Propeller [" << cfg.name << "] entity [" << jointName
              << "] is not a joint.\n";
        return false;
      }
    }
    else if (modeStr == "builtin")
    {
      rt.mode = PropellerMode::Builtin;
      auto &pc = rt.propConfig;
      pc.max_thrust = elem->Get<double>("max_thrust", 0.0).first;
      pc.max_rpm = elem->Get<double>("max_rpm", 0.0).first;
      pc.thrust_expo = elem->Get<double>("thrust_expo", 0.0).first;
      pc.slew_max = elem->Get<double>("slew_max", 0.0).first;
      pc.delay = elem->Get<double>("delay", 0.0).first;
      pc.time_constant_up = elem->Get<double>("time_constant_up", 0.0).first;
      pc.time_constant_down = elem->Get<double>(
          "time_constant_down", 0.0).first;
      pc.turning_direction = cfg.turning_direction;
      pc.torque_ratio = elem->Get<double>("torque_ratio", 0.0).first;
      pc.rotor_inertia = elem->Get<double>("rotor_inertia", 0.0).first;
      pc.pitch_speed = elem->Get<double>("pitch_speed", 0.0).first;
      pc.momentum_drag_coeff = elem->Get<double>(
          "momentum_drag_coeff", 0.0).first;
      pc.prop_radius = cfg.prop_radius;
      pc.nominal_voltage = elem->Get<double>(
          "nominal_voltage", _data.nominalVoltage).first;
      pc.cmd_timeout = rt.cmdTimeout;
      pc.min_voltage_ratio = elem->Get<double>(
          "min_voltage_ratio", 0.1).first;
      rt.propState.Reset();

      const std::string visJointName = elem->Get<std::string>(
          "visual_joint_name", "").first;
      if (!visJointName.empty() && pc.rotor_inertia > 0.0)
      {
        gzerr << "Propeller [" << cfg.name
              << "]: <visual_joint_name> cannot be combined with "
              << "<rotor_inertia> > 0 because driving a physical joint with "
              << "inertia double-counts inertial reaction torque; omit "
              << "<visual_joint_name> or set <rotor_inertia> to 0.\n";
        return false;
      }

      if (!rt.cmdTopic.empty())
      {
        rt.rx = std::make_shared<DoubleReceiver>(
            "propeller[" + cfg.name + "] cmd (" + rt.cmdTopic + ")");
        if (!_data.node.Subscribe(
                rt.cmdTopic, &DoubleReceiver::OnMsg, rt.rx.get()))
        {
          gzerr << "AdvancedLiftDragPropwash failed to subscribe to ["
                << rt.cmdTopic << "] for builtin propeller [" << cfg.name
                << "].\n";
          return false;
        }
        RecordSubscribedTopic(_subscribedTopics, rt.cmdTopic);
      }
      else
      {
        gzwarn << "Builtin propeller [" << cfg.name
               << "] has empty <cmd_topic>; thrust will remain 0.\n";
      }

      if (!visJointName.empty())
      {
        const auto entities = entitiesFromScopedName(
            visJointName, _ecm, _data.model.Entity());
        if (!entities.empty() &&
            _ecm.EntityHasComponentType(
                *entities.begin(), components::Joint::typeId))
        {
          rt.visualJointEntity = *entities.begin();
        }
        else
        {
          gzwarn << "Builtin propeller [" << cfg.name
                 << "] <visual_joint_name> [" << visJointName
                 << "] not found or not a joint; skipping visual spin.\n";
        }
      }
    }
    else
    {
      gzerr << "Propeller [" << cfg.name << "] unsupported <mode> ["
            << modeStr << "]; expected external_thrust, joint_velocity, "
            << "or builtin.\n";
      return false;
    }

    _propNameToIdx[cfg.name] = static_cast<int>(p.propellers.size());
    p.propellers.push_back(cfg);
    _data.propellerRuntimes.push_back(rt);
  }

  return true;
}

bool ParseControlSurfaces(
    const EntityComponentManager &_ecm,
    const sdf::ElementPtr &_sdf,
    PluginData &_data,
    const std::unordered_map<std::string, int> &_propNameToIdx,
    std::vector<std::string> &_subscribedTopics)
{
  auto &p = _data.params;
  if (_sdf->HasElement("control_surface"))
  {
    // 多个气动区可跟随同一关节，但只能有一个内置驱动。
    // Each joint may have multiple readers but only one actuator.
    std::unordered_set<Entity> drivenJoints;
    std::unordered_set<std::string> actuatorNames;
    int surfIdx = 0;
    for (auto elem = _sdf->GetElement("control_surface"); elem;
         elem = elem->GetNextElement("control_surface"), ++surfIdx)
    {
      ControlSurfaceRuntime crt;
      const bool jointOptional =
          elem->Get<bool>("joint_optional", false).first;
      const std::string ctrlName = elem->Get<std::string>(
          "name", "ctrl_" + std::to_string(surfIdx)).first;

      if (elem->HasElement("actuator"))
      {
        const auto actElem = elem->GetElement("actuator");
        const std::string actModeStr = ToLowerCopy(
            actElem->Get<std::string>("mode", "joint_follow").first);
        if (actModeStr == "builtin_actuator")
        {
          crt.mode = ActuatorMode::BuiltinActuator;
        }
        else if (actModeStr == "joint_follow")
        {
          crt.mode = ActuatorMode::JointFollow;
        }
        else
        {
          gzerr << "Control surface [" << ctrlName
                << "] unsupported actuator <mode> [" << actModeStr
                << "]; expected joint_follow or builtin_actuator.\n";
          return false;
        }

        crt.cmdTopic = actElem->Get<std::string>("cmd_topic", "").first;
        crt.actConfig.init_angle =
            actElem->Get<double>("init_angle", 0.0).first;
        crt.actConfig.min_angle = actElem->Get<double>(
            "min_angle", -ardupilot_gazebo::aero::kPi).first;
        crt.actConfig.max_angle = actElem->Get<double>(
            "max_angle", ardupilot_gazebo::aero::kPi).first;
        if (crt.actConfig.min_angle > crt.actConfig.max_angle)
        {
          gzerr << "Control surface [" << ctrlName
                << "] has inverted actuator angle bounds: <min_angle> ("
                << crt.actConfig.min_angle << ") > <max_angle> ("
                << crt.actConfig.max_angle << ").\n";
          return false;
        }
        crt.actConfig.delay = actElem->Get<double>("delay", 0.0).first;
        crt.actConfig.time_constant =
            actElem->Get<double>("time_constant", 0.0).first;
        crt.actConfig.max_rate = actElem->Get<double>("max_rate", 0.0).first;
        crt.actConfig.deadband = actElem->Get<double>("deadband", 0.0).first;
        crt.actConfig.cmd_timeout =
            actElem->Get<double>("cmd_timeout", 0.0).first;
        crt.actConfig.timeout_return_to_init =
            actElem->Get<bool>("timeout_return_to_init", true).first;
      }
      crt.actState.Reset(crt.actConfig.init_angle);
      crt.lastCmdRad = crt.actConfig.init_angle;
      crt.lastActualRad = crt.actConfig.init_angle;

      const bool allowNoJoint =
          (crt.mode == ActuatorMode::BuiltinActuator && jointOptional);
      if (!elem->HasElement("name") && !allowNoJoint)
      {
        gzerr << "AdvancedLiftDragPropwash <control_surface> #" << surfIdx
              << " missing <name>.\n";
        return false;
      }

      if (elem->HasElement("name"))
      {
        const auto entities = entitiesFromScopedName(
            ctrlName, _ecm, _data.model.Entity());
        if (entities.empty())
        {
          if (!allowNoJoint)
          {
            gzerr << "Joint with name [" << ctrlName << "] not found. "
                  << "AdvancedLiftDragPropwash will not generate forces.\n";
            return false;
          }
        }
        else
        {
          if (entities.size() > 1)
          {
            gzwarn << "Multiple joint entities with name [" << ctrlName
                   << "] found. Using the first one.\n";
          }
          const Entity jointEntity = *entities.begin();
          if (!_ecm.EntityHasComponentType(
                  jointEntity, components::Joint::typeId))
          {
            if (!allowNoJoint)
            {
              gzerr << "Entity with name [" << ctrlName
                    << "] is not a joint.\n";
              return false;
            }
          }
          else
          {
            crt.jointEntity = jointEntity;
          }
        }
      }

      ardupilot_gazebo::aero::ControlSurfaceConfig cfg;
      cfg.name = ctrlName;
      cfg.direction = elem->Get<double>("direction", 1.0).first;

      const double cdDeg = elem->Get<double>("CD_ctrl", 0.0).first;
      const double cyDeg = elem->Get<double>("CY_ctrl", 0.0).first;
      const double clDeg = elem->Get<double>("CL_ctrl", 0.0).first;
      const double cellDeg = elem->Get<double>("Cell_ctrl", 0.0).first;
      const double cemDeg = elem->Get<double>("Cem_ctrl", 0.0).first;
      const double cenDeg = elem->Get<double>("Cen_ctrl", 0.0).first;
      cfg.SetDerivativesFromPerDegree(
          cdDeg, cyDeg, clDeg, cellDeg, cemDeg, cenDeg);

      cfg.CD_ctrl_quad = elem->Get<double>("CD_ctrl_quad", 0.0).first;
      cfg.post_stall_effectiveness = elem->Get<double>(
          "post_stall_effectiveness", 1.0).first;
      cfg.Cen_ctrl_alpha = elem->Get<double>("Cen_ctrl_alpha", 0.0).first;
      cfg.propwash_factor = elem->Get<double>("propwash_factor", 0.0).first;
      cfg.downstream_distance = elem->Get<double>(
          "downstream_distance", -1.0).first;

      const std::string propName =
          elem->Get<std::string>("propeller", "").first;
      if (!propName.empty())
      {
        const auto it = _propNameToIdx.find(propName);
        if (it == _propNameToIdx.end())
        {
          gzerr << "Control surface [" << ctrlName
                << "] references unknown <propeller> [" << propName << "].\n";
          return false;
        }
        cfg.propeller_index = it->second;
      }
      else if (cfg.propwash_factor > 0.0)
      {
        if (p.propellers.size() == 1)
        {
          cfg.propeller_index = 0;
        }
        else
        {
          gzerr << "Control surface [" << ctrlName
                << "] sets <propwash_factor> > 0 without <propeller>, which "
                << "is invalid when " << p.propellers.size()
                << " propellers are configured.\n";
          return false;
        }
      }

      if (crt.mode == ActuatorMode::BuiltinActuator)
      {
        // 虚拟舵面也靠名称区分遥测，例如 left 和 right。
        if (!actuatorNames.insert(ctrlName).second)
        {
          gzerr << "Duplicate builtin_actuator name [" << ctrlName
                << "]. Use unique control surface names.\n";
          return false;
        }
        if (crt.jointEntity != kNullEntity &&
            !drivenJoints.insert(crt.jointEntity).second)
        {
          gzerr << "Duplicate builtin_actuator for joint [" << ctrlName
                << "]. Only one actuator may drive a joint.\n";
          return false;
        }
        if (!crt.cmdTopic.empty())
        {
          crt.rx = std::make_shared<DoubleReceiver>(
              "control_surface[" + ctrlName + "] actuator (" +
              crt.cmdTopic + ")");
          if (!_data.node.Subscribe(
                  crt.cmdTopic, &DoubleReceiver::OnMsg, crt.rx.get()))
          {
            gzerr << "AdvancedLiftDragPropwash failed to subscribe to ["
                  << crt.cmdTopic << "] for actuator [" << ctrlName << "].\n";
            return false;
          }
          RecordSubscribedTopic(_subscribedTopics, crt.cmdTopic);
        }
        else
        {
          gzwarn << "Control surface [" << ctrlName
                 << "] builtin_actuator mode has empty <cmd_topic>.\n";
        }
      }

      _data.controlRuntimes.push_back(crt);
      p.control_surfaces.push_back(cfg);
    }
  }

  if (_sdf->HasElement("num_ctrl_surfaces"))
  {
    const int declared = _sdf->Get<int>("num_ctrl_surfaces", 0).first;
    if (declared != static_cast<int>(p.control_surfaces.size()))
    {
      gzwarn << "AdvancedLiftDragPropwash: <num_ctrl_surfaces> (" << declared
             << ") does not match parsed <control_surface> count ("
             << p.control_surfaces.size() << "). Using parsed count.\n";
    }
  }

  return true;
}

}  // namespace

//////////////////////////////////////////////////
void DoubleReceiver::OnMsg(const msgs::Double &_msg)
{
  const double v = _msg.data();
  if (!std::isfinite(v))
  {
    const uint64_t count =
        rejectedCount.fetch_add(1, std::memory_order_relaxed) + 1;
    if (count == 1 || count == 2 || count == 3 ||
        count == 10 || count == 100 || (count % 1000 == 0))
    {
      gzwarn << "AdvancedLiftDragPropwash rejected non-finite input on ["
             << label << "] (value=" << v
             << ", rejected_count=" << count << ").\n";
    }
    return;
  }

  latestVal.store(v, std::memory_order_relaxed);
  rxCount.fetch_add(1, std::memory_order_relaxed);
  cmdSeq.fetch_add(1, std::memory_order_release);
}

//////////////////////////////////////////////////
const char *PropellerModeName(PropellerMode _mode)
{
  switch (_mode)
  {
    case PropellerMode::ExternalThrust:
      return "external_thrust";
    case PropellerMode::JointVelocity:
      return "joint_velocity";
    case PropellerMode::Builtin:
      return "builtin";
  }
  return "external_thrust";
}

//////////////////////////////////////////////////
const char *ActuatorModeName(ActuatorMode _mode)
{
  switch (_mode)
  {
    case ActuatorMode::JointFollow:
      return "joint_follow";
    case ActuatorMode::BuiltinActuator:
      return "builtin_actuator";
  }
  return "joint_follow";
}

//////////////////////////////////////////////////
ardupilot_gazebo::aero::Vec3 LinkToFrd(
    const PluginData &_data,
    const math::Vector3d &_v)
{
  return ardupilot_gazebo::aero::Vec3(
      _v.Dot(_data.bxLink),
      _v.Dot(_data.byLink),
      _v.Dot(_data.bzLink));
}

//////////////////////////////////////////////////
bool LoadPluginConfig(
    const EntityComponentManager &_ecm,
    const sdf::ElementPtr &_sdf,
    PluginData &_data)
{
  if (!_data.model.Valid(_ecm))
  {
    gzerr << "AdvancedLiftDragPropwash system should be attached to a model "
          << "entity. Failed to initialize.\n";
    return false;
  }

  auto &p = _data.params;
  p = ardupilot_gazebo::aero::FixedWingParams();

  // Standard AdvancedLiftDrag parameters.
  p.CL0 = _sdf->Get<double>("CL0", p.CL0).first;
  p.CD0 = _sdf->Get<double>("CD0", p.CD0).first;
  p.Cem0 = _sdf->Get<double>("Cem0", p.Cem0).first;

  p.CLa = _sdf->Get<double>("CLa", p.CLa).first;
  p.CYa = _sdf->Get<double>("CYa", p.CYa).first;
  p.Cella = _sdf->Get<double>("Cella", p.Cella).first;
  p.Cema = _sdf->Get<double>("Cema", p.Cema).first;
  p.Cena = _sdf->Get<double>("Cena", p.Cena).first;

  p.CLb = _sdf->Get<double>("CLb", p.CLb).first;
  p.CYb = _sdf->Get<double>("CYb", p.CYb).first;
  p.Cellb = _sdf->Get<double>("Cellb", p.Cellb).first;
  p.Cemb = _sdf->Get<double>("Cemb", p.Cemb).first;
  p.Cenb = _sdf->Get<double>("Cenb", p.Cenb).first;

  p.alpha_stall = _sdf->Get<double>("alpha_stall", p.alpha_stall).first;
  p.Cema_stall = _sdf->Get<double>("Cema_stall", p.Cema_stall).first;
  p.M = _sdf->Get<double>("M", p.M).first;
  p.roll_damping_post_stall = _sdf->Get<double>(
      "roll_damping_post_stall", p.roll_damping_post_stall).first;
  p.full_envelope_mode = _sdf->Get<bool>(
      "full_envelope_mode", p.full_envelope_mode).first;
  p.Cem_fp = _sdf->Get<double>("Cem_fp", p.Cem_fp).first;

  p.CDp = _sdf->Get<double>("CDp", p.CDp).first;
  p.CYp = _sdf->Get<double>("CYp", p.CYp).first;
  p.CLp = _sdf->Get<double>("CLp", p.CLp).first;
  p.Cellp = _sdf->Get<double>("Cellp", p.Cellp).first;
  p.Cemp = _sdf->Get<double>("Cemp", p.Cemp).first;
  p.Cenp = _sdf->Get<double>("Cenp", p.Cenp).first;

  p.CDq = _sdf->Get<double>("CDq", p.CDq).first;
  p.CYq = _sdf->Get<double>("CYq", p.CYq).first;
  p.CLq = _sdf->Get<double>("CLq", p.CLq).first;
  p.Cellq = _sdf->Get<double>("Cellq", p.Cellq).first;
  p.Cemq = _sdf->Get<double>("Cemq", p.Cemq).first;
  p.Cenq = _sdf->Get<double>("Cenq", p.Cenq).first;

  p.CDr = _sdf->Get<double>("CDr", p.CDr).first;
  p.CYr = _sdf->Get<double>("CYr", p.CYr).first;
  p.CLr = _sdf->Get<double>("CLr", p.CLr).first;
  p.Cellr = _sdf->Get<double>("Cellr", p.Cellr).first;
  p.Cemr = _sdf->Get<double>("Cemr", p.Cemr).first;
  p.Cenr = _sdf->Get<double>("Cenr", p.Cenr).first;

  p.AR = _sdf->Get<double>("AR", p.AR).first;
  p.mac = _sdf->Get<double>("mac", p.mac).first;
  p.eff = _sdf->Get<double>("eff", p.eff).first;
  p.rho = _sdf->Get<double>("air_density", p.rho).first;
  p.area = _sdf->Get<double>("area", p.area).first;

  // Frame orientation vectors in link frame.
  _data.forwardLink = _sdf->Get<math::Vector3d>(
      "forward", _data.forwardLink).first;
  if (_data.forwardLink.Length() < 1e-9)
  {
    gzerr << "AdvancedLiftDragPropwash: <forward> vector length is zero.\n";
    return false;
  }
  _data.forwardLink.Normalize();

  _data.upwardLink = _sdf->Get<math::Vector3d>(
      "upward", _data.upwardLink).first;
  if (_data.upwardLink.Length() < 1e-9)
  {
    gzerr << "AdvancedLiftDragPropwash: <upward> vector length is zero.\n";
    return false;
  }
  _data.upwardLink.Normalize();

  _data.bxLink = _data.forwardLink;
  const math::Vector3d bzRaw = -_data.upwardLink;
  _data.byLink = bzRaw.Cross(_data.bxLink);
  if (_data.byLink.Length() < 1e-9)
  {
    gzerr << "AdvancedLiftDragPropwash: <forward> and <upward> are "
          << "collinear.\n";
    return false;
  }
  _data.byLink.Normalize();
  _data.bzLink = _data.bxLink.Cross(_data.byLink);

  if (_sdf->HasElement("ref_pt") && !_sdf->HasElement("cp"))
  {
    gzwarn << "AdvancedLiftDragPropwash: found <ref_pt> without <cp>. "
           << "This plugin uses <cp> (ignoring <ref_pt>).\n";
  }
  _data.cpLink = _sdf->Get<math::Vector3d>("cp", _data.cpLink).first;
  p.cp_frd = LinkToFrd(_data, _data.cpLink);

  // Target link resolution.
  if (!_sdf->HasElement("link_name"))
  {
    gzerr << "AdvancedLiftDragPropwash requires the <link_name> parameter.\n";
    return false;
  }
  {
    const auto linkName = _sdf->Get<std::string>("link_name");
    const auto entities = entitiesFromScopedName(
        linkName, _ecm, _data.model.Entity());
    if (entities.empty())
    {
      gzerr << "Link with name [" << linkName << "] not found. "
            << "AdvancedLiftDragPropwash will not generate forces.\n";
      return false;
    }
    if (entities.size() > 1)
    {
      gzwarn << "Multiple link entities with name [" << linkName
             << "] found. Using the first one.\n";
    }
    _data.linkEntity = *entities.begin();
    if (!_ecm.EntityHasComponentType(
            _data.linkEntity, components::Link::typeId))
    {
      _data.linkEntity = kNullEntity;
      gzerr << "Entity with name [" << linkName << "] is not a link.\n";
      return false;
    }
  }

  std::vector<std::string> subscribedTopics;
  auto cleanupOnFailure = [&]()
  {
    for (const auto &topic : subscribedTopics)
    {
      _data.node.Unsubscribe(topic);
    }
    _data.statusPub = {};
  };

  // Optional <battery> configuration.
  if (_sdf->HasElement("battery"))
  {
    const auto battElem = _sdf->GetElement("battery");
    _data.nominalVoltage = battElem->Get<double>(
        "nominal_voltage", _data.nominalVoltage).first;
    _data.batteryVoltage = _data.nominalVoltage;
    _data.voltageTopic = battElem->Get<std::string>("voltage_topic", "").first;
    if (!_data.voltageTopic.empty())
    {
      _data.voltageRx = std::make_shared<DoubleReceiver>(
          "battery voltage (" + _data.voltageTopic + ")");
      if (!_data.node.Subscribe(
              _data.voltageTopic,
              &DoubleReceiver::OnMsg,
              _data.voltageRx.get()))
      {
        gzerr << "AdvancedLiftDragPropwash failed to subscribe to battery "
              << "voltage topic [" << _data.voltageTopic << "].\n";
        cleanupOnFailure();
        return false;
      }
      RecordSubscribedTopic(subscribedTopics, _data.voltageTopic);
    }
  }

  std::unordered_map<std::string, int> propNameToIdx;
  if (!ParsePropellers(_ecm, _sdf, _data, propNameToIdx, subscribedTopics))
  {
    cleanupOnFailure();
    return false;
  }
  if (!ParseControlSurfaces(_ecm, _sdf, _data, propNameToIdx, subscribedTopics))
  {
    cleanupOnFailure();
    return false;
  }

  // Optional diagnostic <status_topic> and <status_rate_hz>.
  // Advertise only after all configuration and subscriptions succeed.
  _data.statusTopic = _sdf->Get<std::string>("status_topic", "").first;
  _data.statusRateHz = _sdf->Get<double>("status_rate_hz", 20.0).first;
  if (!_data.statusTopic.empty())
  {
    _data.statusPub =
        _data.node.Advertise<msgs::StringMsg>(_data.statusTopic);
    if (!_data.statusPub)
    {
      gzerr << "AdvancedLiftDragPropwash failed to advertise status topic ["
            << _data.statusTopic << "].\n";
      cleanupOnFailure();
      return false;
    }
  }

  return true;
}

}  // namespace advanced_lift_drag_detail
}  // namespace systems
}
}  // namespace sim
}  // namespace gz
