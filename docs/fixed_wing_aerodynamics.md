# Fixed-wing aerodynamics and propeller slipstream

Use the `AdvancedLiftDragPropwashPlugin` model system to add local propeller
flow to a fixed-wing aerodynamic model. The existing `ArduPilotPlugin`
continues to handle JSON, PWM mapping and simulation lockstep. The aerodynamic
system can also run with Gazebo alone.

## Try the two-step test

After the [normal build](../README.md), run the following in the repository root.

```sh
ctest --test-dir build -V -R '^test_aero_'
```

The [headless test](../tests/aero/test_aero_plugin.cc) creates its own world.
A 1 kg rig in a 10 m/s wind produces 25 N of lift with the shaft at rest.
On the next step a rotating shaft produces a calculated thrust of 10 N and
the measured lift rises to about 50.46 N. The second model deliberately
defines two actuators with the same name. Expect a duplicate-actuator
diagnostic and zero acceleration on that model.

The [numerical tests](../tests/aero/test_aero_core.cc) can also run without
Gazebo or ArduPilot. The top-level CMake build still finds the simulation
dependencies. To test just the C++17 library, run

```sh
c++ -std=c++17 -Iinclude src/aero/*.cc tests/aero/test_aero_core.cc -o test_aero_core
./test_aero_core
```

## Add slipstream to an aircraft

Replace the aerodynamic system on the airframe link. Keep one whole-airframe
model and one thrust source per propeller. Start with the aircraft's own
geometry and coefficients, with all immersion factors set to zero. Check
the baseline forces and control signs before enabling slipstream.

This fragment illustrates a tractor propeller with an existing external
thruster. Substitute the actual link, joint and thrust topic. The example
coefficients illustrate the units and do not define a trimmed aircraft.

```xml
<plugin filename="AdvancedLiftDragPropwashPlugin"
        name="gz::sim::systems::AdvancedLiftDragPropwash">
  <link_name>body</link_name>
  <forward>1 0 0</forward>
  <upward>0 0 1</upward>
  <cp>0 0 0</cp>
  <area>0.50</area>
  <AR>6.0</AR>
  <mac>0.29</mac>
  <air_density>1.225</air_density>
  <CL0>0.2</CL0>
  <CLa>4.8</CLa>
  <CD0>0.03</CD0>
  <propeller>
    <name>nose</name>
    <mode>external_thrust</mode>
    <thrust_topic>/plane/thrust_n</thrust_topic>
    <cmd_timeout>0.5</cmd_timeout>
    <propeller_diameter>0.22</propeller_diameter>
    <position>0.22 0 0</position>
    <axis>1 0 0</axis>
    <wake_efficiency>0.85</wake_efficiency>
  </propeller>
  <control_surface>
    <name>elevator_joint</name>
    <direction>1</direction>
    <Cem_ctrl>-0.01</Cem_ctrl>
    <propeller>nose</propeller>
    <propwash_factor>0.85</propwash_factor>
    <downstream_distance>0.72</downstream_distance>
  </control_surface>
  <status_topic>/plane/aero</status_topic>
  <status_rate_hz>20</status_rate_hz>
</plugin>
```

- Supply `cp`, propeller `position` and `immersed_cp` in metres from the
  link origin, in link coordinates. `forward` and `upward` define the body
  axes. The core uses forward-right-down (FRD) axes and SI units.
  An omitted `immersed_cp` in SDF inherits `cp`. When using
  [PropellerConfig](../include/aero/Types.hh) directly, set the station
  explicitly to get the same behaviour with a nonzero `cp_frd`.
- `area` is in m², `mac` in m, `AR` is the aspect ratio and `air_density`
  is in kg/m³. Whole-airframe angle derivatives are per radian. The six
  legacy linear `*_ctrl` derivatives in SDF are per degree. The loader
  converts them once. Deflections, stall angle and actuator limits use radians.
- Set `propwash_factor` for each surface and `wing_immersion` for each
  propeller as fractions in [0, 1]. Both default to zero. The plugin adds
  the difference between local-flow and free-stream loads at each station.
  Give each propeller a unique name and bind each affected surface to it.
  A single propeller is selected implicitly when the binding is omitted.
- Use a positive `propeller_diameter` in m. A positive `downstream_distance`
  in m sets the wake development length. A surface inherits the propeller's
  distance unless overridden. The optional `axis_link` rotates the disk axis
  while its position stays fixed.

## Choose who applies thrust

| Propeller mode | Input | Who applies the propulsive wrench |
|---|---|---|
| `external_thrust` (default) | `thrust_topic`, thrust in N | External system |
| `joint_velocity` | `joint_name`, shaft speed in rad/s. `motor_constant` times speed squared gives thrust in N | External system |
| `builtin` | `cmd_topic`, normalized throttle in [0, 1] | This plugin |

For `builtin` set `max_thrust` in N and `max_rpm` in RPM. Remove any
thruster driving the same propeller. Configure `turning_direction` as
`ccw` or `cw` looking from ahead of the disk. If modelling inertial reaction
with `rotor_inertia` in kg·m², omit `visual_joint_name` to avoid a second
inertial torque. An optional `battery` block supplies `nominal_voltage`
and a `voltage_topic` in V.

A control surface reads its joint angle by default. For an internal servo,
add an `actuator` block with `mode` set to `builtin_actuator` and a
`cmd_topic` in radians. Remove any other controller driving the joint.
Set `joint_optional` on the surface for a virtual actuator. Multiple
surface sections may follow one joint, but each internal actuator needs
a distinct name and exclusive control of its joint.

## Inspect a running model

Command and voltage topics carry `gz.msgs.Double`. A positive `cmd_timeout`
is measured in simulation seconds. A non-finite message does not refresh
the accepted command. A time rewind clears cached commands and dynamic state.

To observe the example above, run `gz topic -e -t /plane/aero`. The optional
`gz.msgs.StringMsg` contains JSON with `sim_time_s`, `sim_step`, air angles,
per-propeller `effective_thrust_N` and `dv_s_mps`, and control surface
deflections. Inspect `ctrl_slip_torque_frd` and `wing_slip_force_frd`
alongside the base and propulsion loads. Monitor command age and receive
counts only for topic-driven inputs. A stale command can leave a nonzero
state while the motor spins down.

Aerodynamic coefficients, propeller curves and immersion fractions require
aircraft-specific calibration. Passing the numerical continuity tests
does not establish accuracy during deep stall or a VTOL transition.
