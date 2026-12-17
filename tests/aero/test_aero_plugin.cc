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

#include <chrono>
#include <cmath>
#include <iostream>

#include <gz/math/Helpers.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/Name.hh>

namespace sim = gz::sim;

int main()
{
  // 零重力风洞。机身与桨同心，总质量 1 kg，来流 10 m/s。
  const char *world = R"(
<sdf version="1.9">
  <world name="wind_tunnel">
    <physics type="ignored" name="step">
      <max_step_size>0.001</max_step_size>
    </physics>
    <gravity>0 0 0</gravity>
    <wind><linear_velocity>-10 0 0</linear_velocity></wind>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <model name="rig">
      <link name="body"><inertial><mass>0.99</mass></inertial></link>
      <link name="rotor"><inertial><mass>0.01</mass><inertia>
        <ixx>0.00001</ixx><iyy>0.00001</iyy><izz>0.00001</izz>
      </inertia></inertial></link>
      <joint name="shaft" type="revolute">
        <parent>body</parent><child>rotor</child><axis><xyz>1 0 0</xyz></axis>
      </joint>
      <plugin filename="AdvancedLiftDragPropwashPlugin"
              name="gz::sim::systems::AdvancedLiftDragPropwash">
        <link_name>body</link_name>
        <air_density>1</air_density><area>0.5</area><CL0>1</CL0>
        <propeller>
          <mode>joint_velocity</mode><joint_name>shaft</joint_name>
          <propeller_diameter>0.5</propeller_diameter>
          <motor_constant>0.1</motor_constant><wing_immersion>1</wing_immersion>
        </propeller>
      </plugin>
    </model>
    <model name="duplicate_actuators">
      <link name="invalid"/>
      <plugin filename="AdvancedLiftDragPropwashPlugin"
              name="gz::sim::systems::AdvancedLiftDragPropwash">
        <link_name>invalid</link_name>
        <air_density>1</air_density><area>0.5</area><CL0>1</CL0>
        <control_surface>
          <name>elevator</name><joint_optional>true</joint_optional>
          <actuator>
            <mode>builtin_actuator</mode><cmd_topic>/a/left</cmd_topic>
          </actuator>
        </control_surface>
        <control_surface>
          <name>elevator</name><joint_optional>true</joint_optional>
          <actuator>
            <mode>builtin_actuator</mode><cmd_topic>/a/right</cmd_topic>
          </actuator>
        </control_surface>
      </plugin>
    </model>
  </world>
</sdf>)";

  sim::ServerConfig config;
  if (!config.SetSdfString(world))
    return 1;

  double base = 0;
  double wake = 0;
  unsigned int samples = 0;
  sim::TestFixture fixture(config);
  fixture.OnPreUpdate([](const sim::UpdateInfo &,
      sim::EntityComponentManager &_ecm)
  {
    // 首步读静止桨，物理引擎随后执行转速命令。次步读 10 rad/s。
    sim::Joint shaft(_ecm.EntityByComponents(sim::components::Name("shaft")));
    shaft.SetVelocity(_ecm, {10.0});
    // 配置失败时插件不会启用速度观测，测试须独立读取对照机体。
    sim::Link(_ecm.EntityByComponents(sim::components::Name("invalid")))
        .EnableVelocityChecks(_ecm);
  });
  fixture.OnPostUpdate([&](const sim::UpdateInfo &_info,
      const sim::EntityComponentManager &_ecm)
  {
    const sim::Link body(
        _ecm.EntityByComponents(sim::components::Name("body")));
    const sim::Link bad(
        _ecm.EntityByComponents(sim::components::Name("invalid")));
    const auto velocity = body.WorldLinearVelocity(_ecm);
    const auto control = bad.WorldLinearVelocity(_ecm);
    if (!velocity || !control)
    {
      std::cerr << "Missing link velocity at step " << _info.iterations << '\n';
      return;
    }
    if (!(control->Length() < 1e-9))
    {
      std::cerr << "Duplicate actuators should disable loads, got velocity "
                << *control << " m/s\n";
      return;
    }

    const double dt = std::chrono::duration<double>(_info.dt).count();
    if (_info.iterations == 1)
      base = velocity->Z() / dt;
    else
      wake = velocity->Z() / dt - base;
    ++samples;
  }).Finalize();

  if (!fixture.Server()->Run(true, 2, false))
    return 1;

  // 升力 q S CL = 25 N。全浸润时 Δq = T / A，T = 0.1 × 10² N。
  // 允许次步速度变化导致的微小迎角偏差。
  const double expectedWake = 25.0 + 0.5 * 10.0 / (GZ_PI * 0.25 * 0.25);
  std::cout << "Valid samples: " << samples << "/2, lift: " << base
            << " N (baseline), " << wake << " N (slipstream)\n";
  return samples == 2 && std::abs(base - 25.0) < 0.01 &&
      std::abs(wake - expectedWake) < 0.01 ? 0 : 1;
}
