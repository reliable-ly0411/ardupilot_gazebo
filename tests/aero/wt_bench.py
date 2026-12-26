#!/usr/bin/env python3
"""Reusable headless 0g Gazebo virtual wind-tunnel bench infrastructure.

Provides:
  - Portable Gazebo binary and `check_sdf.sh` environment resolution.
  - Configuration dataclasses (`PropConfig`, `ActuatorSpec`, `SurfOverride`, `RunConfig`).
  - Clean 0g rigid-body SDF generator (with overdamped DART implicit spring-damper
    joint holding, optional `<full_envelope_mode>`, optional `tilt_nacelle`, and
    optional real `rotor_puller` link/joint attachment).
  - Deterministic paused multi-step (`pause: true, multi_step: N`) execution for
    both single-point (`run_single_condition`) and multi-chunk transient
    (`run_transient_trace`) measurements with step-synchronization and gap detection.
"""

from __future__ import annotations

import copy
import json
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import aero_reference as ar  # noqa: E402
import gz_env  # noqa: E402

resolve_gz_bin = gz_env.resolve_gz_bin
resolve_plugin_env = gz_env.resolve_plugin_env
run_check_sdf = gz_env.run_check_sdf

GZ_BIN = gz_env.resolve_gz_bin()
GZ_JETTY_BIN = GZ_BIN  # Compatibility alias for existing callers

MODEL_SDF_PATH = REPO_ROOT / "models" / "advanced_plane_with_ardupilot" / "model.sdf"
CHECK_SDF_SH = gz_env.CHECK_SDF_SH

UPSTREAM_PLUGIN_FILE = "gz-sim-advanced-lift-drag-system"
UPSTREAM_PLUGIN_NAME = "gz::sim::systems::AdvancedLiftDrag"
PROPWASH_PLUGIN_FILE = "AdvancedLiftDragPropwashPlugin"
PROPWASH_PLUGIN_NAME = "gz::sim::systems::AdvancedLiftDragPropwash"

# Clean single-rigid-body inertial properties (matching advanced_plane totals)
BENCH_MASS = 1.0050
BENCH_IXX = 0.2080
BENCH_IYY = 0.1596
BENCH_IZZ = 0.1671
SURF_TINY_MASS = 1.0e-6
SURF_TINY_INERTIA = 1.0e-9
DT = 0.001

# Overdamped DART implicit spring-damper for exact zero-overshoot joint holding:
# I = 1e-9, k = 0.10, c = 2.5e-5 => zeta = 1.25 (overdamped), tau = 0.25 ms,
# settles within <1e-5 rad by step 6 and <1e-6 rad by step 8 for any angle.
JOINT_HOLD_STIFFNESS = 0.10
JOINT_HOLD_DAMPING = 2.5e-5
JOINT_ANGLE_TOL_RAD = 1.0e-3

# Default absolute & relative error tolerances
ABS_ACCEL_TOL = 1.0e-3   # m/s^2 for near-zero linear acceleration
ABS_ALPHA_TOL = 1.0e-2   # rad/s^2 for near-zero angular acceleration
NEAR_ZERO_ACCEL = 0.05   # m/s^2 threshold to switch from rel to abs check
NEAR_ZERO_ALPHA = 0.20   # rad/s^2 threshold to switch from rel to abs check

WT_STATUS_TOPIC = "/wt/status"
WT_VOLTAGE_TOPIC = "/wt/battery_voltage"

has_dynamic_propulsion = ar.has_dynamic_propulsion
eval_static_propulsion = ar.eval_static_propulsion


class AcquisitionError(RuntimeError):
    """Raised when Gazebo stream subscription or synchronized step acquisition fails,
    distinct from numerical or aerodynamic verification failures."""


@dataclass
class PropConfig:
    name: str = "puller_prop"
    mode: str = "external_thrust"
    thrust_topic: str = "/model/advanced_plane/joint/rotor_puller_joint/cmd_thrust"
    cmd_topic: str = "/wt/cmd_throttle"
    cmd_timeout: float = 0.0
    min_thrust: float = 0.0
    max_thrust: float = 20.0
    max_rpm: float = 12000.0
    thrust_expo: float = 0.0
    slew_max: float = 0.0
    delay: float = 0.0
    time_constant_up: float = 0.0
    time_constant_down: float = 0.0
    torque_ratio: float = 0.0
    rotor_inertia: float = 0.0
    pitch_speed: float = 0.0
    momentum_drag_coeff: float = 0.0
    nominal_voltage: float = 12.6
    min_voltage_ratio: float = 0.1
    visual_joint_name: str = ""
    propeller_diameter: float = 0.22
    position: Tuple[float, float, float] = (0.22, 0.0, 0.0)
    axis: Tuple[float, float, float] = (1.0, 0.0, 0.0)
    axis_link: str = ""
    axis_in_link: Tuple[float, float, float] = (1.0, 0.0, 0.0)
    immersed_cp: Tuple[float, float, float] = (-0.12, 0.0, 0.0)
    wing_immersion: float = 0.0
    downstream_distance: float = 0.50
    wake_efficiency: float = 0.85
    turning_direction: str = "ccw"
    swirl_factor: float = 0.0


@dataclass
class ActuatorSpec:
    mode: str = "builtin_actuator"
    cmd_topic: str = "/wt/cmd_servo_2"
    init_angle: float = 0.0
    min_angle: float = -0.53
    max_angle: float = 0.53
    delay: float = 0.015
    time_constant: float = 0.030
    max_rate: float = 8.0
    deadband: float = 0.0
    cmd_timeout: float = 0.0
    timeout_return_to_init: bool = True


@dataclass
class SurfOverride:
    propeller: str = ""
    propwash_factor: float = 0.0
    downstream_distance: Optional[float] = None
    post_stall_effectiveness: Optional[float] = None
    CD_ctrl_quad: Optional[float] = None
    Cen_ctrl_alpha: Optional[float] = None
    actuator: Optional[ActuatorSpec] = None


@dataclass
class RunConfig:
    label: str
    use_propwash_plugin: bool = False
    v_inf: float = 16.0
    alpha_deg: float = 2.0
    beta_deg: float = 0.0
    deltas: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    propellers: List[PropConfig] = field(default_factory=list)
    surf_overrides: Dict[str, SurfOverride] = field(default_factory=dict)
    prop_thrusts: Dict[str, float] = field(default_factory=dict)
    prop_cmds: Dict[str, float] = field(default_factory=dict)
    battery_voltage: Optional[float] = None
    nominal_voltage: float = 12.6
    roll_damping_post_stall: Optional[float] = None
    full_envelope_mode: bool = False
    cem_fp: Optional[float] = None
    area_override: Optional[float] = None
    wind_world_override: Optional[Tuple[float, float, float]] = None
    tilt_nacelle_angle_rad: Optional[float] = None
    attach_real_rotor_puller: bool = False
    real_time_factor: float = 0.0
    enable_status_topic: bool = False
    status_rate_hz: float = 0.0
    measure_step: Optional[int] = None
    check_joint_tol: bool = True
    suppress_topic_publish: bool = False


# ---------------------------------------------------------------------------
# SDF generation & validation
# ---------------------------------------------------------------------------

def _load_base_aero_plugin_xml() -> ET.Element:
    tree = ET.parse(str(MODEL_SDF_PATH))
    root = tree.getroot()
    for p in root.iter("plugin"):
        if p.attrib.get("filename") == UPSTREAM_PLUGIN_FILE:
            return copy.deepcopy(p)
    raise RuntimeError(f"Could not find {UPSTREAM_PLUGIN_FILE} in {MODEL_SDF_PATH}")


def _set_or_add(parent: ET.Element, tag: str, text: str) -> ET.Element:
    el = parent.find(tag)
    if el is None:
        el = ET.SubElement(parent, tag)
    el.text = text
    return el


def build_wind_tunnel_sdf(cfg: RunConfig) -> str:
    """Generate a clean 0g single-rigid-body wind-tunnel world SDF string."""
    if cfg.wind_world_override is not None:
        wind = np.asarray(cfg.wind_world_override, dtype=float)
    else:
        wind = ar.wind_from_airspeed_alpha_beta(cfg.v_inf, cfg.alpha_deg, cfg.beta_deg)

    plugin_elem = _load_base_aero_plugin_xml()

    if cfg.area_override is not None:
        _set_or_add(plugin_elem, "area", f"{cfg.area_override:.10g}")

    if cfg.use_propwash_plugin:
        plugin_elem.attrib["filename"] = PROPWASH_PLUGIN_FILE
        plugin_elem.attrib["name"] = PROPWASH_PLUGIN_NAME

        if cfg.enable_status_topic:
            _set_or_add(plugin_elem, "status_topic", WT_STATUS_TOPIC)
            _set_or_add(plugin_elem, "status_rate_hz", f"{cfg.status_rate_hz:.6g}")

        if cfg.full_envelope_mode:
            _set_or_add(plugin_elem, "full_envelope_mode", "true")
        if cfg.cem_fp is not None:
            _set_or_add(plugin_elem, "Cem_fp", f"{cfg.cem_fp:.6f}")

        if cfg.battery_voltage is not None or any(p.mode == "builtin" for p in cfg.propellers):
            batt_el = ET.SubElement(plugin_elem, "battery")
            ET.SubElement(batt_el, "nominal_voltage").text = f"{cfg.nominal_voltage:.6f}"
            if cfg.battery_voltage is not None:
                ET.SubElement(batt_el, "voltage_topic").text = WT_VOLTAGE_TOPIC

        if cfg.roll_damping_post_stall is not None:
            _set_or_add(plugin_elem, "roll_damping_post_stall", f"{cfg.roll_damping_post_stall:.6f}")

        for prop in cfg.propellers:
            pe = ET.SubElement(plugin_elem, "propeller")
            ET.SubElement(pe, "name").text = prop.name
            ET.SubElement(pe, "mode").text = prop.mode
            if prop.mode == "external_thrust":
                ET.SubElement(pe, "thrust_topic").text = prop.thrust_topic
                ET.SubElement(pe, "min_thrust").text = f"{prop.min_thrust:.6f}"
                ET.SubElement(pe, "max_thrust").text = f"{prop.max_thrust:.6f}"
            elif prop.mode == "builtin":
                ET.SubElement(pe, "cmd_topic").text = prop.cmd_topic
                ET.SubElement(pe, "cmd_timeout").text = f"{prop.cmd_timeout:.6f}"
                ET.SubElement(pe, "max_thrust").text = f"{prop.max_thrust:.6f}"
                ET.SubElement(pe, "max_rpm").text = f"{prop.max_rpm:.6f}"
                ET.SubElement(pe, "thrust_expo").text = f"{prop.thrust_expo:.6f}"
                ET.SubElement(pe, "slew_max").text = f"{prop.slew_max:.6f}"
                ET.SubElement(pe, "delay").text = f"{prop.delay:.6f}"
                ET.SubElement(pe, "time_constant_up").text = f"{prop.time_constant_up:.6f}"
                ET.SubElement(pe, "time_constant_down").text = f"{prop.time_constant_down:.6f}"
                ET.SubElement(pe, "torque_ratio").text = f"{prop.torque_ratio:.6f}"
                ET.SubElement(pe, "rotor_inertia").text = f"{prop.rotor_inertia:.9g}"
                ET.SubElement(pe, "pitch_speed").text = f"{prop.pitch_speed:.6f}"
                ET.SubElement(pe, "momentum_drag_coeff").text = f"{prop.momentum_drag_coeff:.6f}"
                ET.SubElement(pe, "nominal_voltage").text = f"{prop.nominal_voltage:.6f}"
                ET.SubElement(pe, "min_voltage_ratio").text = f"{prop.min_voltage_ratio:.6f}"
                if prop.visual_joint_name:
                    ET.SubElement(pe, "visual_joint_name").text = prop.visual_joint_name

            ET.SubElement(pe, "propeller_diameter").text = f"{prop.propeller_diameter:.6f}"
            ET.SubElement(pe, "position").text = (
                f"{prop.position[0]:.6f} {prop.position[1]:.6f} {prop.position[2]:.6f}"
            )
            ET.SubElement(pe, "axis").text = (
                f"{prop.axis[0]:.6f} {prop.axis[1]:.6f} {prop.axis[2]:.6f}"
            )
            if prop.axis_link:
                ET.SubElement(pe, "axis_link").text = prop.axis_link
                ET.SubElement(pe, "axis_in_link").text = (
                    f"{prop.axis_in_link[0]:.6f} {prop.axis_in_link[1]:.6f} {prop.axis_in_link[2]:.6f}"
                )
            ET.SubElement(pe, "immersed_cp").text = (
                f"{prop.immersed_cp[0]:.6f} {prop.immersed_cp[1]:.6f} {prop.immersed_cp[2]:.6f}"
            )
            ET.SubElement(pe, "wing_immersion").text = f"{prop.wing_immersion:.6f}"
            ET.SubElement(pe, "downstream_distance").text = f"{prop.downstream_distance:.6f}"
            ET.SubElement(pe, "wake_efficiency").text = f"{prop.wake_efficiency:.6f}"
            ET.SubElement(pe, "turning_direction").text = prop.turning_direction
            ET.SubElement(pe, "swirl_factor").text = f"{prop.swirl_factor:.6f}"

        for cs in plugin_elem.findall("control_surface"):
            sname = (cs.findtext("name") or "").strip()
            ov = cfg.surf_overrides.get(sname)
            if ov is None:
                continue
            if ov.propeller:
                ET.SubElement(cs, "propeller").text = ov.propeller
            ET.SubElement(cs, "propwash_factor").text = f"{ov.propwash_factor:.6f}"
            if ov.downstream_distance is not None:
                ET.SubElement(cs, "downstream_distance").text = f"{ov.downstream_distance:.6f}"
            if ov.post_stall_effectiveness is not None:
                ET.SubElement(cs, "post_stall_effectiveness").text = f"{ov.post_stall_effectiveness:.6f}"
            if ov.CD_ctrl_quad is not None:
                ET.SubElement(cs, "CD_ctrl_quad").text = f"{ov.CD_ctrl_quad:.6f}"
            if ov.Cen_ctrl_alpha is not None:
                ET.SubElement(cs, "Cen_ctrl_alpha").text = f"{ov.Cen_ctrl_alpha:.6f}"
            if ov.actuator is not None:
                act = ov.actuator
                ae = ET.SubElement(cs, "actuator")
                ET.SubElement(ae, "mode").text = act.mode
                ET.SubElement(ae, "cmd_topic").text = act.cmd_topic
                ET.SubElement(ae, "init_angle").text = f"{act.init_angle:.6f}"
                ET.SubElement(ae, "min_angle").text = f"{act.min_angle:.6f}"
                ET.SubElement(ae, "max_angle").text = f"{act.max_angle:.6f}"
                ET.SubElement(ae, "delay").text = f"{act.delay:.6f}"
                ET.SubElement(ae, "time_constant").text = f"{act.time_constant:.6f}"
                ET.SubElement(ae, "max_rate").text = f"{act.max_rate:.6f}"
                ET.SubElement(ae, "deadband").text = f"{act.deadband:.6f}"
                ET.SubElement(ae, "cmd_timeout").text = f"{act.cmd_timeout:.6f}"
                ET.SubElement(ae, "timeout_return_to_init").text = (
                    "true" if act.timeout_return_to_init else "false"
                )

    plugin_xml_str = ET.tostring(plugin_elem, encoding="unicode")

    servo_specs = [
        ("servo_0", "left_elevon", "0 1 0", cfg.deltas[0]),
        ("servo_1", "right_elevon", "0 1 0", cfg.deltas[1]),
        ("servo_2", "elevator", "0 1 0", cfg.deltas[2]),
        ("servo_3", "rudder", "0 0 1", cfg.deltas[3]),
    ]

    servo_links_xml = []
    servo_joints_xml = []
    for jname, lname, axis_str, delta_rad in servo_specs:
        ov = cfg.surf_overrides.get(jname)
        is_builtin_act = (
            cfg.use_propwash_plugin
            and ov is not None
            and ov.actuator is not None
            and ov.actuator.mode == "builtin_actuator"
        )
        servo_links_xml.append(
            f"""      <link name="{lname}">
        <pose>0 0 0 0 0 0</pose>
        <inertial>
          <mass>{SURF_TINY_MASS:.1e}</mass>
          <inertia>
            <ixx>{SURF_TINY_INERTIA:.1e}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{SURF_TINY_INERTIA:.1e}</iyy><iyz>0</iyz><izz>{SURF_TINY_INERTIA:.1e}</izz>
          </inertia>
        </inertial>
      </link>"""
        )
        if is_builtin_act:
            dyn_xml = """          <dynamics>
            <damping>0.0</damping>
          </dynamics>"""
        else:
            dyn_xml = f"""          <dynamics>
            <damping>{JOINT_HOLD_DAMPING:.6e}</damping>
            <spring_reference>{delta_rad:.10f}</spring_reference>
            <spring_stiffness>{JOINT_HOLD_STIFFNESS:.6f}</spring_stiffness>
          </dynamics>"""

        servo_joints_xml.append(
            f"""      <joint name="{jname}" type="revolute">
        <parent>base_link</parent>
        <child>{lname}</child>
        <axis>
          <xyz>{axis_str}</xyz>
          <limit>
            <lower>-0.53</lower>
            <upper>0.53</upper>
          </limit>
{dyn_xml}
        </axis>
      </joint>"""
        )

    if cfg.tilt_nacelle_angle_rad is not None:
        servo_links_xml.append(
            f"""      <link name="tilt_nacelle">
        <pose>0 0 0 0 {cfg.tilt_nacelle_angle_rad:.12f} 0</pose>
        <inertial>
          <mass>{SURF_TINY_MASS:.1e}</mass>
          <inertia>
            <ixx>{SURF_TINY_INERTIA:.1e}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{SURF_TINY_INERTIA:.1e}</iyy><iyz>0</iyz><izz>{SURF_TINY_INERTIA:.1e}</izz>
          </inertia>
        </inertial>
      </link>"""
        )
        servo_joints_xml.append(
            f"""      <joint name="tilt_joint" type="revolute">
        <parent>base_link</parent>
        <child>tilt_nacelle</child>
        <axis>
          <xyz>0 1 0</xyz>
          <limit>
            <lower>-3.1416</lower>
            <upper>3.1416</upper>
          </limit>
          <dynamics>
            <damping>{JOINT_HOLD_DAMPING:.6e}</damping>
            <spring_reference>0.0</spring_reference>
            <spring_stiffness>{JOINT_HOLD_STIFFNESS:.6f}</spring_stiffness>
          </dynamics>
        </axis>
      </joint>"""
        )

    if cfg.attach_real_rotor_puller:
        orig_model = ET.parse(str(MODEL_SDF_PATH)).find("model")
        if orig_model is None:
            raise RuntimeError(f"Could not find <model> in {MODEL_SDF_PATH}")
        r_link = copy.deepcopy(orig_model.find('link[@name="rotor_puller"]'))
        r_joint = copy.deepcopy(orig_model.find('joint[@name="rotor_puller_joint"]'))
        if r_link is None or r_joint is None:
            raise RuntimeError("Could not locate rotor_puller link/joint in model.sdf")
        for vis in list(r_link.findall("visual")):
            r_link.remove(vis)
        servo_links_xml.append("      " + ET.tostring(r_link, encoding="unicode"))
        servo_joints_xml.append("      " + ET.tostring(r_joint, encoding="unicode"))

    wind_str = f"{wind[0]:.12g} {wind[1]:.12g} {wind[2]:.12g}"

    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="wind_tunnel">
    <physics name="1ms" type="ignore">
      <max_step_size>{DT}</max_step_size>
      <real_time_factor>{cfg.real_time_factor:g}</real_time_factor>
    </physics>
    <gravity>0 0 0</gravity>
    <wind>
      <linear_velocity>{wind_str}</linear_velocity>
    </wind>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <model name="wt_plane">
      <pose>0 0 0 0 0 0</pose>
      <link name="base_link">
        <pose>0 0 0 0 0 0</pose>
        <inertial>
          <pose>0 0 0 0 0 0</pose>
          <mass>{BENCH_MASS:.6f}</mass>
          <inertia>
            <ixx>{BENCH_IXX:.6f}</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>{BENCH_IYY:.6f}</iyy><iyz>0</iyz><izz>{BENCH_IZZ:.6f}</izz>
          </inertia>
        </inertial>
        <sensor name="imu_sensor" type="imu">
          <pose degrees="true">0 0 0 180 0 0</pose>
          <always_on>1</always_on>
          <update_rate>1000.0</update_rate>
          <topic>/wt/imu</topic>
        </sensor>
      </link>
{chr(10).join(servo_links_xml)}
{chr(10).join(servo_joints_xml)}
      <plugin filename="gz-sim-joint-state-publisher-system"
              name="gz::sim::systems::JointStatePublisher">
        <topic>/wt/joint_state</topic>
      </plugin>
      {plugin_xml_str}
    </model>
  </world>
</sdf>
"""
    return sdf


def validate_sdf(sdf_path: Path) -> None:
    """Validate SDF using scripts/check_sdf.sh with the exact resolved Gazebo CLI."""
    gz_env.run_check_sdf(sdf_path, gz_bin=GZ_BIN)


# ---------------------------------------------------------------------------
# Headless Gazebo execution, synchronized stepping & stream parsing
# ---------------------------------------------------------------------------

def _parse_json_stream(text: str) -> List[Dict[str, Any]]:
    objs: List[Dict[str, Any]] = []
    dec = json.JSONDecoder()
    idx = 0
    n = len(text)
    while idx < n:
        while idx < n and text[idx].isspace():
            idx += 1
        if idx >= n:
            break
        try:
            obj, end = dec.raw_decode(text, idx)
            objs.append(obj)
            idx = end
        except json.JSONDecodeError:
            next_brace = text.find("{", idx + 1)
            if next_brace == -1:
                break
            idx = next_brace
    return objs


def _stamp_ns(msg: Dict[str, Any]) -> int:
    stamp = msg.get("header", {}).get("stamp", {})
    sec = int(stamp.get("sec", 0))
    nsec = int(stamp.get("nsec", 0))
    return sec * 1_000_000_000 + nsec


def _vec3_from_dict(d: Optional[Dict[str, Any]]) -> np.ndarray:
    if not d:
        return np.zeros(3, dtype=float)
    return np.array([
        float(d.get("x", 0.0)),
        float(d.get("y", 0.0)),
        float(d.get("z", 0.0)),
    ], dtype=float)


def _quat_wxyz_from_dict(d: Optional[Dict[str, Any]]) -> np.ndarray:
    if not d:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
    q = np.array([
        float(d.get("w", 1.0)),
        float(d.get("x", 0.0)),
        float(d.get("y", 0.0)),
        float(d.get("z", 0.0)),
    ], dtype=float)
    norm = float(np.linalg.norm(q))
    return q / norm if norm > 0.0 else np.array([1.0, 0.0, 0.0, 0.0], dtype=float)


def _kill_proc(proc: Optional[subprocess.Popen]) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
    except Exception:
        try:
            proc.terminate()
        except Exception:
            pass
    try:
        proc.wait(timeout=2.0)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
        try:
            proc.wait(timeout=1.0)
        except Exception:
            pass


def _gz_step(env: Dict[str, str], steps: int) -> None:
    """Execute explicit paused multi-step (`pause: true, multi_step: N`)."""
    res = subprocess.run(
        [
            GZ_BIN, "service",
            "-s", "/world/wind_tunnel/control",
            "--reqtype", "gz.msgs.WorldControl",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "10000",
            "--req", f"pause: true, multi_step: {steps}",
        ],
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
    )
    if res.returncode != 0 or "true" not in res.stdout.lower():
        raise RuntimeError(f"WorldControl(pause: true, multi_step: {steps}) failed: {res.stdout} {res.stderr}")


def _gz_reset(env: Dict[str, str]) -> None:
    """Trigger explicit paused full world reset (`pause: true, reset: {all: true}`)."""
    res = subprocess.run(
        [
            GZ_BIN, "service",
            "-s", "/world/wind_tunnel/control",
            "--reqtype", "gz.msgs.WorldControl",
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "10000",
            "--req", "pause: true, reset: {all: true}",
        ],
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
    )
    if res.returncode != 0 or "true" not in res.stdout.lower():
        raise RuntimeError(f"WorldControl reset failed: {res.stdout} {res.stderr}")


def _format_proto_double(value: float) -> str:
    if math.isnan(value):
        return "nan"
    if math.isinf(value):
        return "inf" if value > 0.0 else "-inf"
    return f"{value:.10f}"


def _gz_pub_double(env: Dict[str, str], topic: str, value: float, repeats: int = 3) -> None:
    payload = f"data: {_format_proto_double(value)}"
    for _ in range(repeats):
        subprocess.run(
            [
                GZ_BIN, "topic",
                "-t", topic,
                "-m", "gz.msgs.Double",
                "-p", payload,
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=5,
        )
        time.sleep(0.025)


def _wait_for_ready(
    env: Dict[str, str],
    topics: Sequence[str],
    timeout_s: float = 12.0,
    sim_proc: Optional[subprocess.Popen] = None,
) -> None:
    t0 = time.monotonic()
    last_lines: List[str] = []
    while time.monotonic() - t0 < timeout_s:
        if sim_proc is not None and sim_proc.poll() is not None:
            raise AcquisitionError(
                f"gz sim exited prematurely (rc={sim_proc.returncode}) while waiting "
                f"for topics {list(topics)}"
            )
        res = subprocess.run(
            [GZ_BIN, "topic", "-l"],
            env=env,
            capture_output=True,
            text=True,
            timeout=5,
        )
        lines = {ln.strip() for ln in res.stdout.splitlines() if ln.strip()}
        last_lines = sorted(lines)
        if all(t in lines for t in topics):
            return
        time.sleep(0.1)
    raise AcquisitionError(
        f"Timed out waiting for Gazebo topics {list(topics)} after {timeout_s:.1f}s; "
        f"available={last_lines}"
    )


_SUBSCRIBER_INTROSPECTION_SUPPORTED: Optional[bool] = None


def _topic_has_subscriber(env: Dict[str, str], topic: str) -> Tuple[Optional[bool], str]:
    """Query `gz topic -i -t <topic>` to check if >= 1 subscriber is registered.

    Returns `(True/False, raw_stdout)` when subscriber info is present, or
    `(None, raw_stdout)` if the CLI does not expose a Subscribers section.
    """
    global _SUBSCRIBER_INTROSPECTION_SUPPORTED
    if _SUBSCRIBER_INTROSPECTION_SUPPORTED is False:
        return None, ""
    try:
        res = subprocess.run(
            [GZ_BIN, "topic", "-i", "-t", topic],
            env=env,
            capture_output=True,
            text=True,
            timeout=5,
        )
    except Exception as exc:
        return None, str(exc)
    out = res.stdout or ""
    in_subs = False
    saw_subs_info = False
    sub_count = 0
    for raw_line in out.splitlines():
        s = raw_line.strip()
        low = s.lower()
        if low.startswith("no subscribers"):
            saw_subs_info = True
            in_subs = False
            continue
        if low.startswith("subscribers"):
            in_subs = True
            saw_subs_info = True
            continue
        if in_subs:
            if not s or low.startswith("publishers") or low.startswith("no publishers"):
                in_subs = False
                continue
            if low.startswith("no "):
                continue
            sub_count += 1
    if not saw_subs_info:
        if "publishers" in out.lower() or "no publishers" in out.lower():
            _SUBSCRIBER_INTROSPECTION_SUPPORTED = False
        return None, out
    _SUBSCRIBER_INTROSPECTION_SUPPORTED = True
    return (sub_count >= 1), out


def _wait_for_topic_streams(
    env: Dict[str, str],
    streams: Sequence["TopicStream"],
    timeout_s: float = 10.0,
    sim_proc: Optional[subprocess.Popen] = None,
    extra_sub_topics: Sequence[str] = (),
) -> None:
    """Wait until all TopicStream subprocesses are alive and subscribed before stepping."""
    t0 = time.monotonic()
    pending_topics: List[str] = [s.topic for s in streams] + [
        t for t in extra_sub_topics if t
    ]
    # Deduplicate while preserving order
    seen: set = set()
    unique_topics: List[str] = []
    for t in pending_topics:
        if t not in seen:
            seen.add(t)
            unique_topics.append(t)

    stream_by_topic = {s.topic: s for s in streams}
    while time.monotonic() - t0 < timeout_s:
        if sim_proc is not None and sim_proc.poll() is not None:
            raise AcquisitionError(
                f"gz sim exited prematurely (rc={sim_proc.returncode}) while waiting "
                f"for stream subscriptions {unique_topics}"
            )
        for st in streams:
            if not st.is_alive():
                raise AcquisitionError(
                    f"TopicStream for {st.topic!r} exited prematurely "
                    f"(rc={st.proc.returncode}): {st.stderr_snippet()}"
                )

        all_ready = True
        introspection_unsupported = False
        for st in streams:
            if st.msg_count > 0:
                continue
            has_sub, _ = _topic_has_subscriber(env, st.topic)
            if has_sub is None:
                introspection_unsupported = True
                break
            if not has_sub:
                all_ready = False
                break

        if not introspection_unsupported and all_ready:
            for topic in unique_topics:
                if topic in stream_by_topic:
                    continue
                has_sub, _ = _topic_has_subscriber(env, topic)
                if has_sub is False:
                    all_ready = False
                    break

        if introspection_unsupported:
            # Fallback if gz CLI does not report Subscribers section: bounded settle.
            rem = max(0.0, 1.15 - (time.monotonic() - t0))
            if rem > 0.0:
                time.sleep(rem)
            for st in streams:
                if not st.is_alive():
                    raise AcquisitionError(
                        f"TopicStream for {st.topic!r} exited during settle "
                        f"(rc={st.proc.returncode}): {st.stderr_snippet()}"
                    )
            return

        if all_ready:
            # Brief settle so ZeroMQ SUB socket handshake completes after discovery.
            time.sleep(0.15)
            return
        time.sleep(0.1)

    missing = []
    for topic in unique_topics:
        st = stream_by_topic.get(topic)
        if st is not None and st.msg_count > 0:
            continue
        has_sub, _ = _topic_has_subscriber(env, topic)
        if not has_sub:
            missing.append(topic)
    summaries = "; ".join(s.status_summary() for s in streams)
    raise AcquisitionError(
        f"Timed out waiting for subscriber readiness on {missing} after {timeout_s:.1f}s "
        f"({summaries})"
    )


class TopicStream:
    """Thread-safe line stream reader with live step tracking for synchronized stepping."""

    def __init__(
        self,
        env: Dict[str, str],
        topic: str,
        stop_step: Optional[int] = None,
        is_status_msg: bool = False,
    ) -> None:
        self.topic = topic
        self._stop_step = stop_step
        self._is_status_msg = is_status_msg
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._lines: List[str] = []
        self._max_step: int = 0
        self._msg_count: int = 0
        self._eof: bool = False
        self.done = threading.Event()
        self.proc = subprocess.Popen(
            [GZ_BIN, "topic", "-e", "--json-output", "-t", topic],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    @property
    def msg_count(self) -> int:
        with self._lock:
            return self._msg_count

    @property
    def max_step(self) -> int:
        with self._lock:
            return self._max_step

    def is_alive(self) -> bool:
        return self.proc.poll() is None

    def stderr_snippet(self) -> str:
        if self.proc.stderr is None or self.proc.poll() is None:
            return ""
        try:
            return self.proc.stderr.read().strip()[-500:]
        except Exception:
            return ""

    def status_summary(self) -> str:
        with self._lock:
            return (
                f"topic={self.topic!r} alive={self.proc.poll() is None} "
                f"eof={self._eof} msgs={self._msg_count} max_step={self._max_step}"
            )

    def _reader(self) -> None:
        assert self.proc.stdout is not None
        try:
            for line in self.proc.stdout:
                st_val = 0
                try:
                    obj = json.loads(line)
                    if self._is_status_msg:
                        inner = json.loads(obj.get("data", "{}"))
                        st_val = int(inner.get("sim_step", 0))
                    elif '"nsec"' in line or '"sec"' in line:
                        st_val = int(round(_stamp_ns(obj) / 1_000_000))
                except Exception:
                    st_val = 0

                with self._cond:
                    self._lines.append(line)
                    self._msg_count += 1
                    if st_val > self._max_step:
                        self._max_step = st_val
                    self._cond.notify_all()
                    if self._stop_step is not None and st_val >= self._stop_step:
                        self.done.set()
                        break
        finally:
            with self._cond:
                self._eof = True
                self._cond.notify_all()

    def wait_for_step(self, target_step: int, timeout_s: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while self._max_step < target_step:
                if self._eof:
                    return False
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    return False
                self._cond.wait(timeout=rem)
            return True

    def require_step(
        self,
        target_step: int,
        timeout_s: float = 10.0,
        context: str = "",
    ) -> None:
        if not self.wait_for_step(target_step, timeout_s=timeout_s):
            raise AcquisitionError(
                f"{context}Stream {self.topic!r} failed to deliver step {target_step} "
                f"within {timeout_s:.1f}s ({self.status_summary()})"
            )

    def reset_tracking(self) -> None:
        """Clear captured lines and step counter (e.g., right before a world reset)."""
        with self._cond:
            self._lines.clear()
            self._max_step = 0
            self._msg_count = 0

    def snapshot_text(self) -> str:
        with self._lock:
            return "".join(self._lines)

    def close(self) -> str:
        _kill_proc(self.proc)
        self._thread.join(timeout=1.5)
        return self.snapshot_text()


def _start_topic_stream(
    env: Dict[str, str],
    topic: str,
    stop_step: Optional[int] = None,
    is_status_msg: bool = False,
) -> Tuple[subprocess.Popen, List[str], threading.Event, threading.Thread]:
    """Backwards-compatible tuple helper wrapping TopicStream."""
    stream = TopicStream(env, topic, stop_step=stop_step, is_status_msg=is_status_msg)
    return stream.proc, stream._lines, stream.done, stream._thread


def extract_status_record_for_step(
    stream_text: str,
    target_step: int,
    context: str = "",
) -> Dict[str, Any]:
    """Parse status JSON stream text and return the exact record for `sim_step == target_step`.

    Raises `AcquisitionError` if the exact target step is absent — never falls
    back to the last or nearest record.
    """
    recs: List[Dict[str, Any]] = []
    for m in _parse_json_stream(stream_text):
        if "data" not in m:
            continue
        try:
            inner = json.loads(m["data"])
        except Exception:
            continue
        if isinstance(inner, dict):
            recs.append(inner)
    by_step = {int(r["sim_step"]): r for r in recs if "sim_step" in r}
    rec = by_step.get(target_step)
    if rec is None:
        steps = sorted(by_step)
        tail = steps[-10:] if len(steps) > 10 else steps
        raise AcquisitionError(
            f"{context}Missing exact status record for target step {target_step} "
            f"(msgs={len(recs)}, available_steps_tail={tail})"
        )
    return rec


def _is_empty_stream_acquisition_error(exc: AcquisitionError) -> bool:
    msg = str(exc)
    return (
        bool(re.search(r"\bmsgs=0\b", msg))
        or ("got 0." in msg)
        or ("Timed out waiting for Gazebo topics" in msg)
    )


def run_single_condition(
    cfg: RunConfig,
    validate: bool = True,
    max_acquisition_retries: int = 2,
) -> Dict[str, Any]:
    """Execute one headless 0g Gazebo wind-tunnel condition and compare against
    the analytical reference evaluated at the exact pre-step state.

    Only retries with a fresh GZ_PARTITION when a startup ZeroMQ slow-joiner
    produces an empty observation stream (`msgs=0`); never retries partial
    stream drops or numerical failures.
    """
    last_exc: Optional[AcquisitionError] = None
    failed_partitions: List[str] = []
    attempts = max(1, int(max_acquisition_retries) + 1)
    for attempt in range(1, attempts + 1):
        partition = f"wt-{os.getpid()}-{uuid.uuid4().hex[:8]}"
        try:
            res = _run_single_condition_once(
                cfg,
                validate=(validate and attempt == 1),
                partition=partition,
            )
            res["acquisition_attempts"] = attempt
            res["failed_partitions"] = list(failed_partitions)
            res["partition"] = partition
            return res
        except AcquisitionError as exc:
            last_exc = exc
            if attempt >= attempts or not _is_empty_stream_acquisition_error(exc):
                raise
            failed_partitions.append(partition)
    assert last_exc is not None
    raise last_exc


def _run_single_condition_once(
    cfg: RunConfig,
    validate: bool = True,
    partition: Optional[str] = None,
) -> Dict[str, Any]:
    """Single-attempt execution of one headless 0g Gazebo wind-tunnel condition."""
    if not partition:
        partition = f"wt-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    _, env = gz_env.resolve_plugin_env(
        plugin_filename=gz_env.DEFAULT_PROPWASH_PLUGIN,
        base_env=os.environ,
        required=cfg.use_propwash_plugin,
    )
    env["GZ_PARTITION"] = partition

    has_delta = any(abs(d) > 1e-12 for d in cfg.deltas) or (cfg.tilt_nacelle_angle_rad is not None)
    has_topic_input = bool(cfg.prop_thrusts) or bool(cfg.prop_cmds) or (cfg.battery_voltage is not None)

    if cfg.measure_step is not None:
        m_step = cfg.measure_step
    elif has_delta or has_topic_input:
        m_step = 8
    else:
        m_step = 1

    capture_n = max(m_step, 2)
    total_steps = capture_n + 2

    with tempfile.TemporaryDirectory(prefix="ap_wt_") as tmpdir:
        sdf_path = Path(tmpdir) / "wind_tunnel.sdf"
        sdf_text = build_wind_tunnel_sdf(cfg)
        sdf_path.write_text(sdf_text, encoding="utf-8")
        if validate:
            validate_sdf(sdf_path)

        params = ar.load_aero_params_from_sdf(sdf_text)
        inertial = ar.load_composite_inertial_from_sdf(sdf_text, model_name="wt_plane")
        wind_vec = (
            np.asarray(cfg.wind_world_override, dtype=float)
            if cfg.wind_world_override is not None
            else ar.wind_from_airspeed_alpha_beta(cfg.v_inf, cfg.alpha_deg, cfg.beta_deg)
        )

        sim_log = Path(tmpdir) / "sim.log"
        sim_proc = None
        imu_stream: Optional[TopicStream] = None
        js_stream: Optional[TopicStream] = None
        st_stream: Optional[TopicStream] = None
        imu_stdout = ""
        js_stdout = ""
        st_stdout = ""
        try:
            with open(sim_log, "w", encoding="utf-8") as f_sim:
                sim_proc = subprocess.Popen(
                    [GZ_BIN, "sim", "-s", str(sdf_path)],
                    env=env,
                    stdout=f_sim,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )

            wait_topics = ["/wt/imu", "/wt/joint_state"]
            if cfg.use_propwash_plugin and cfg.enable_status_topic:
                wait_topics.append(WT_STATUS_TOPIC)
            _wait_for_ready(env, wait_topics, timeout_s=12.0, sim_proc=sim_proc)

            imu_stream = TopicStream(env, "/wt/imu", stop_step=capture_n, is_status_msg=False)
            js_stream = TopicStream(env, "/wt/joint_state", stop_step=capture_n, is_status_msg=False)
            active_streams: List[TopicStream] = [imu_stream, js_stream]
            if cfg.use_propwash_plugin and cfg.enable_status_topic:
                st_stream = TopicStream(env, WT_STATUS_TOPIC, stop_step=capture_n, is_status_msg=True)
                active_streams.append(st_stream)

            extra_sub_topics: List[str] = []
            if has_topic_input and not cfg.suppress_topic_publish:
                if cfg.battery_voltage is not None:
                    extra_sub_topics.append(WT_VOLTAGE_TOPIC)
                prop_cfg_map = {p.name: p for p in cfg.propellers}
                for pname in cfg.prop_thrusts:
                    extra_sub_topics.append(prop_cfg_map[pname].thrust_topic)
                for pname in cfg.prop_cmds:
                    extra_sub_topics.append(prop_cfg_map[pname].cmd_topic)

            _wait_for_topic_streams(
                env,
                active_streams,
                timeout_s=10.0,
                sim_proc=sim_proc,
                extra_sub_topics=extra_sub_topics,
            )

            def _publish_inputs() -> None:
                if cfg.battery_voltage is not None:
                    _gz_pub_double(env, WT_VOLTAGE_TOPIC, cfg.battery_voltage, repeats=2)
                prop_map = {p.name: p for p in cfg.propellers}
                for pname, tval in cfg.prop_thrusts.items():
                    _gz_pub_double(env, prop_map[pname].thrust_topic, tval, repeats=2)
                for pname, uval in cfg.prop_cmds.items():
                    _gz_pub_double(env, prop_map[pname].cmd_topic, uval, repeats=2)

            ctx_prefix = f"[{cfg.label}] "
            if has_topic_input:
                if not cfg.suppress_topic_publish:
                    _publish_inputs()
                    time.sleep(0.05)
                _gz_step(env, 2)
                imu_stream.require_step(2, timeout_s=8.0, context=ctx_prefix)
                js_stream.require_step(2, timeout_s=8.0, context=ctx_prefix)
                if st_stream is not None:
                    st_stream.require_step(2, timeout_s=8.0, context=ctx_prefix)
                if not cfg.suppress_topic_publish:
                    _publish_inputs()
                    time.sleep(0.08)
                _gz_step(env, total_steps - 2)
            else:
                _gz_step(env, total_steps)

            imu_stream.require_step(capture_n, timeout_s=10.0, context=ctx_prefix)
            js_stream.require_step(capture_n, timeout_s=8.0, context=ctx_prefix)
            if st_stream is not None:
                st_stream.require_step(capture_n, timeout_s=8.0, context=ctx_prefix)
        finally:
            if imu_stream is not None:
                imu_stdout = imu_stream.close()
            if js_stream is not None:
                js_stdout = js_stream.close()
            if st_stream is not None:
                st_stdout = st_stream.close()
            _kill_proc(sim_proc)

        sim_log_text = sim_log.read_text(encoding="utf-8", errors="replace")
        imu_msgs = _parse_json_stream(imu_stdout)
        js_msgs = _parse_json_stream(js_stdout)
        status_msgs_raw = _parse_json_stream(st_stdout)

    if len(imu_msgs) < m_step:
        raise AcquisitionError(
            f"[{cfg.label}] Expected >= {m_step} IMU samples, got {len(imu_msgs)}.\n"
            f"Sim log tail:\n{sim_log_text[-1500:]}"
        )

    imu_by_step: Dict[int, Dict[str, Any]] = {}
    for m in imu_msgs:
        step = int(round(_stamp_ns(m) / 1_000_000))
        if step >= 1:
            imu_by_step[step] = m

    js_by_step: Dict[int, Dict[str, Any]] = {}
    for m in js_msgs:
        step = int(round(_stamp_ns(m) / 1_000_000))
        if step >= 1:
            js_by_step[step] = m

    status_by_step: Dict[int, Dict[str, Any]] = {}
    for m in status_msgs_raw:
        try:
            inner = json.loads(m.get("data", "{}"))
            st = int(inner.get("sim_step", 0))
            if st >= 1:
                status_by_step[st] = inner
        except Exception:
            pass

    missing_imu = [s for s in range(1, m_step + 1) if s not in imu_by_step]
    if missing_imu:
        raise AcquisitionError(
            f"[{cfg.label}] Missing IMU samples for steps {missing_imu[:10]} "
            f"(target={m_step}); have steps {sorted(imu_by_step)[:15]}"
        )
    if m_step > 1 and (m_step - 1) not in js_by_step:
        raise AcquisitionError(
            f"[{cfg.label}] Missing JointState sample for step {m_step - 1}; "
            f"have steps {sorted(js_by_step)[:15]}"
        )
    if cfg.use_propwash_plugin and cfg.enable_status_topic and m_step not in status_by_step:
        raise AcquisitionError(
            f"[{cfg.label}] Missing status sample for step {m_step}; "
            f"have steps {sorted(status_by_step)[:15]}"
        )

    R_flu_from_frd = np.diag([1.0, -1.0, -1.0])
    v_world_by_step: Dict[int, np.ndarray] = {0: np.zeros(3, dtype=float)}
    omega_frd_by_step: Dict[int, np.ndarray] = {0: np.zeros(3, dtype=float)}
    pose_q_by_step: Dict[int, np.ndarray] = {0: np.array([1.0, 0.0, 0.0, 0.0], dtype=float)}
    joints_by_step: Dict[int, Dict[str, float]] = {
        0: {f"servo_{i}": 0.0 for i in range(4)}
    }

    for s in range(1, max(imu_by_step.keys()) + 1):
        if s not in imu_by_step:
            break
        im = imu_by_step[s]
        a_frd = _vec3_from_dict(im.get("linearAcceleration"))
        w_frd = _vec3_from_dict(im.get("angularVelocity"))
        if s in js_by_step:
            q_wxyz = _quat_wxyz_from_dict(js_by_step[s].get("pose", {}).get("orientation"))
            jmap: Dict[str, float] = {}
            for j in js_by_step[s].get("joint", []):
                jmap[j.get("name", "")] = float(j.get("axis1", {}).get("position", 0.0))
        else:
            q_wxyz = pose_q_by_step[s - 1]
            jmap = joints_by_step[s - 1]

        R_w_flu = ar.rot_matrix_from_quat(q_wxyz)
        R_w_frd = R_w_flu @ R_flu_from_frd
        v_world_by_step[s] = v_world_by_step[s - 1] + (R_w_frd @ a_frd) * DT
        omega_frd_by_step[s] = w_frd
        pose_q_by_step[s] = q_wxyz
        joints_by_step[s] = jmap

    # Pre-advance stateful builtin propulsion step-by-step from step 1..max_step
    # so dynamic parameters (delay, time_constant_up/down, slew_max, cmd_timeout,
    # rotor_inertia) match the exact plugin step evolution (Review §2.3).
    R_frd_from_link = ar.frd_rotation_from_link(params.forward, params.upward)
    has_builtin_props = cfg.use_propwash_plugin and any(
        p.mode == "builtin" for p in params.propellers
    )
    builtin_prop_by_step: Dict[int, Dict[str, ar.PropulsionOutput]] = {}
    if has_builtin_props:
        max_prop_step = max(m_step, 2 if 2 in imu_by_step else 1)
        cp_frd = R_frd_from_link @ params.cp
        batt_v_default = (
            cfg.battery_voltage if cfg.battery_voltage is not None else cfg.nominal_voltage
        )
        prop_states: Dict[str, ar.PropulsionState] = {
            p.name: ar.PropulsionState() for p in params.propellers if p.mode == "builtin"
        }
        prev_rx: Dict[str, int] = {
            p.name: 0 for p in params.propellers if p.mode == "builtin"
        }
        for s in range(1, max_prop_step + 1):
            if s not in imu_by_step:
                break
            q_s = pose_q_by_step[s - 1]
            R_w_flu_s = ar.rot_matrix_from_quat(q_s)
            R_frd_from_world_s = R_frd_from_link @ R_w_flu_s.T
            w_world_s = R_frd_from_world_s.T @ omega_frd_by_step[s - 1]
            v_world_s = v_world_by_step[s - 1]
            j_s = joints_by_step[s - 1]
            cp_world_s = R_w_flu_s @ params.cp
            v_air_cp_frd_s = R_frd_from_world_s @ (
                v_world_s + np.cross(w_world_s, cp_world_s) - wind_vec
            )
            axes_ov_s: Dict[str, np.ndarray] = {}
            if cfg.tilt_nacelle_angle_rad is not None:
                ang_s = float(cfg.tilt_nacelle_angle_rad) + float(j_s.get("tilt_joint", 0.0))
                ca_s, sa_s = math.cos(ang_s), math.sin(ang_s)
                Ry_s = np.array(
                    [[ca_s, 0.0, sa_s], [0.0, 1.0, 0.0], [-sa_s, 0.0, ca_s]], dtype=float
                )
                for prop_cfg in cfg.propellers:
                    if prop_cfg.axis_link == "tilt_nacelle":
                        axes_ov_s[prop_cfg.name] = Ry_s @ np.asarray(
                            prop_cfg.axis_in_link, dtype=float
                        )

            st_s = status_by_step.get(s)
            st_props = st_s.get("propellers", []) if isinstance(st_s, dict) else []
            step_outs: Dict[str, ar.PropulsionOutput] = {}
            for prop_idx, prop in enumerate(params.propellers):
                if prop.mode != "builtin":
                    continue
                pstate = prop_states[prop.name]
                if st_s is not None and prop_idx < len(st_props):
                    p_st = st_props[prop_idx]
                    rx_val = int(p_st.get("rx_count", 0))
                    has_new = rx_val != prev_rx[prop.name]
                    prev_rx[prop.name] = rx_val
                    u_cmd = (
                        float(p_st.get("cmd_value", 0.0)) if has_new else pstate.active_cmd
                    )
                    batt_v_s = float(st_s.get("battery_voltage", batt_v_default))
                    sim_t_s = float(st_s.get("sim_time_s", s * DT))
                else:
                    has_cmd_cfg = (not cfg.suppress_topic_publish) and (
                        prop.name in cfg.prop_cmds
                    )
                    has_new = has_cmd_cfg and (s in (1, 3))
                    u_cmd = (
                        float(cfg.prop_cmds.get(prop.name, 0.0))
                        if has_new
                        else pstate.active_cmd
                    )
                    batt_v_s = batt_v_default
                    sim_t_s = s * DT

                pos_frd = R_frd_from_link @ prop.position
                ax_link = axes_ov_s.get(prop.name, prop.axis)
                ax_frd = R_frd_from_link @ ax_link
                v_disk_frd = v_air_cp_frd_s + np.cross(
                    omega_frd_by_step[s - 1], pos_frd - cp_frd
                )
                step_outs[prop.name] = ar.step_propulsion(
                    prop.propulsion_config,
                    pstate,
                    u_cmd,
                    has_new,
                    batt_v_s,
                    params.air_density,
                    v_disk_frd,
                    ax_frd,
                    pos_frd,
                    cp_frd,
                    sim_t_s,
                    DT,
                )
            builtin_prop_by_step[s] = step_outs

    def extract_step(k: int) -> Dict[str, Any]:
        im_k = imu_by_step[k]
        a_meas = _vec3_from_dict(im_k.get("linearAcceleration"))
        w_k = omega_frd_by_step[k]
        w_prev = omega_frd_by_step[k - 1]
        alpha_meas = (w_k - w_prev) / DT

        force_meas = inertial.mass * a_meas
        w_mid = 0.5 * (w_k + w_prev)
        torque_meas = inertial.inertia_frd @ alpha_meas + np.cross(
            w_mid, inertial.inertia_frd @ w_mid
        )

        q_in = pose_q_by_step[k - 1]
        R_w_flu_in = ar.rot_matrix_from_quat(q_in)
        w_world_in = (R_w_flu_in @ R_flu_from_frd) @ omega_frd_by_step[k - 1]
        v_world_in = v_world_by_step[k - 1]
        j_in = dict(joints_by_step[k - 1])

        R_frd_from_world_in = (R_w_flu_in @ R_flu_from_frd).T
        cp_world_in = R_w_flu_in @ params.cp
        v_air_cp_frd_in = R_frd_from_world_in @ (
            v_world_in + np.cross(w_world_in, cp_world_in) - wind_vec
        )

        axes_override: Dict[str, np.ndarray] = {}
        if cfg.tilt_nacelle_angle_rad is not None:
            ang = float(cfg.tilt_nacelle_angle_rad) + float(j_in.get("tilt_joint", 0.0))
            ca, sa = math.cos(ang), math.sin(ang)
            Ry = np.array([[ca, 0.0, sa], [0.0, 1.0, 0.0], [-sa, 0.0, ca]], dtype=float)
            for prop_cfg in cfg.propellers:
                if prop_cfg.axis_link == "tilt_nacelle":
                    axes_override[prop_cfg.name] = Ry @ np.asarray(prop_cfg.axis_in_link, dtype=float)

        eff_thrusts = dict(cfg.prop_thrusts)
        extra_f = np.zeros(3, dtype=float)
        extra_t = np.zeros(3, dtype=float)
        if has_builtin_props:
            step_outs = builtin_prop_by_step.get(k, {})
            for prop in params.propellers:
                if prop.mode != "builtin":
                    continue
                pout = step_outs[prop.name]
                eff_thrusts[prop.name] = pout.effective_thrust
                extra_f += pout.wrench_force_cp_frd
                extra_t += pout.wrench_torque_cp_frd

        st_in = ar.AeroState(
            pose_quat_wxyz=q_in,
            world_lin_vel=v_world_in,
            world_ang_vel=w_world_in,
            wind_world=wind_vec,
            joint_positions=j_in,
            prop_thrusts=eff_thrusts,
            prop_axes_flu_override=axes_override,
            extra_wrench_cp_frd=(extra_f, extra_t) if has_builtin_props else None,
        )
        ref_fixed = ar.compute_aero(
            params,
            inertial,
            st_in,
            upstream_alpha0_bug=False,
            enable_extensions=cfg.use_propwash_plugin,
        )
        ref_upstream = ar.compute_aero(
            params,
            inertial,
            st_in,
            upstream_alpha0_bug=not cfg.use_propwash_plugin,
            enable_extensions=cfg.use_propwash_plugin,
        )

        deltas_actual = [float(j_in.get(f"servo_{i}", 0.0)) for i in range(4)]
        joint_errs = [abs(deltas_actual[i] - float(cfg.deltas[i])) for i in range(4)]
        if cfg.tilt_nacelle_angle_rad is not None and "tilt_joint" in j_in:
            joint_errs.append(abs(float(j_in["tilt_joint"])))
        max_joint_err = max(joint_errs) if joint_errs else 0.0

        return {
            "step": k,
            "t_s": k * DT,
            "joint_positions_in": j_in,
            "deltas_actual_in": deltas_actual,
            "max_joint_err_rad": max_joint_err,
            "joint_hold_pass": (not cfg.check_joint_tol) or (max_joint_err <= JOINT_ANGLE_TOL_RAD),
            "v_world_in": v_world_in.tolist(),
            "v_air_cp_frd_in": v_air_cp_frd_in.tolist(),
            "omega_frd_in": omega_frd_by_step[k - 1].tolist(),
            "a_meas_frd": a_meas,
            "alpha_meas_frd": alpha_meas,
            "force_meas_frd": force_meas,
            "torque_meas_frd": torque_meas,
            "ref_fixed": ref_fixed,
            "ref_upstream": ref_upstream,
            "status": status_by_step.get(k),
        }

    step_data = extract_step(m_step)
    step1_data = extract_step(1) if 1 in imu_by_step else None
    step2_data = extract_step(2) if 2 in imu_by_step else None

    return {
        "label": cfg.label,
        "plugin": PROPWASH_PLUGIN_FILE if cfg.use_propwash_plugin else UPSTREAM_PLUGIN_FILE,
        "v_inf": cfg.v_inf,
        "alpha_deg": cfg.alpha_deg,
        "beta_deg": cfg.beta_deg,
        "wind_world": wind_vec.tolist(),
        "deltas_cmd": list(cfg.deltas),
        "deltas_actual_in": step_data["deltas_actual_in"],
        "max_joint_err_rad": step_data["max_joint_err_rad"],
        "joint_hold_pass": step_data["joint_hold_pass"],
        "measure_step": m_step,
        "prop_thrusts": dict(cfg.prop_thrusts),
        "prop_cmds": dict(cfg.prop_cmds),
        "mass": inertial.mass,
        "inertia_frd_diag": np.diag(inertial.inertia_frd).tolist(),
        "cp": params.cp.tolist(),
        "measured": step_data,
        "step1": step1_data,
        "step2": step2_data,
        "sim_log": sim_log_text,
    }


def run_transient_trace(
    cfg: RunConfig,
    schedule: List[Tuple[int, Dict[str, float]]],
    validate: bool = True,
    expect_status: bool = True,
    max_acquisition_retries: int = 2,
) -> Dict[str, Any]:
    """Run a synchronized multi-chunk paused transient simulation.

    Only retries with a fresh GZ_PARTITION when a startup ZeroMQ slow-joiner
    produces an empty observation stream (`msgs=0`); never retries partial
    stream drops or numerical failures.
    """
    last_exc: Optional[AcquisitionError] = None
    failed_partitions: List[str] = []
    attempts = max(1, int(max_acquisition_retries) + 1)
    for attempt in range(1, attempts + 1):
        partition = f"wt-tr-{os.getpid()}-{uuid.uuid4().hex[:8]}"
        try:
            res = _run_transient_trace_once(
                cfg,
                schedule,
                validate=(validate and attempt == 1),
                expect_status=expect_status,
                partition=partition,
            )
            res["acquisition_attempts"] = attempt
            res["failed_partitions"] = list(failed_partitions)
            res["partition"] = partition
            return res
        except AcquisitionError as exc:
            last_exc = exc
            if attempt >= attempts or not _is_empty_stream_acquisition_error(exc):
                raise
            failed_partitions.append(partition)
    assert last_exc is not None
    raise last_exc


def _run_transient_trace_once(
    cfg: RunConfig,
    schedule: List[Tuple[int, Dict[str, float]]],
    validate: bool = True,
    expect_status: bool = True,
    partition: Optional[str] = None,
) -> Dict[str, Any]:
    """Single-attempt execution of a synchronized multi-chunk paused transient simulation.

    Each `(num_steps, {topic: val})` chunk:
      1. Publishes all topics in the chunk dict while paused.
      2. Issues `pause: true, multi_step: num_steps`.
      3. Waits for BOTH IMU and status streams (when `expect_status=True`) to
         reach `target_step` BEFORE moving to the next chunk.

    Reports any `missing_steps` and scales `alpha_frd` by `(s - prev_s) * DT`
    (marking `alpha_valid=False` across gaps).
    """
    cfg = copy.deepcopy(cfg)
    cfg.enable_status_topic = True
    cfg.status_rate_hz = 0.0
    total_steps = sum(n for n, _ in schedule)
    if not partition:
        partition = f"wt-tr-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    _, env = gz_env.resolve_plugin_env(
        plugin_filename=gz_env.DEFAULT_PROPWASH_PLUGIN,
        base_env=os.environ,
        required=cfg.use_propwash_plugin,
    )
    env["GZ_PARTITION"] = partition

    with tempfile.TemporaryDirectory(prefix="ap_wt_tr_") as tmpdir:
        sdf_path = Path(tmpdir) / "wind_tunnel_transient.sdf"
        sdf_text = build_wind_tunnel_sdf(cfg)
        sdf_path.write_text(sdf_text, encoding="utf-8")
        if validate:
            validate_sdf(sdf_path)

        params = ar.load_aero_params_from_sdf(sdf_text)
        inertial = ar.load_composite_inertial_from_sdf(sdf_text, model_name="wt_plane")
        sim_log = Path(tmpdir) / "sim.log"

        sim_proc = None
        imu_stream: Optional[TopicStream] = None
        st_stream: Optional[TopicStream] = None
        imu_stdout = ""
        st_stdout = ""
        try:
            with open(sim_log, "w", encoding="utf-8") as f_sim:
                sim_proc = subprocess.Popen(
                    [GZ_BIN, "sim", "-s", str(sdf_path)],
                    env=env,
                    stdout=f_sim,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )

            wait_topics = ["/wt/imu"]
            if expect_status:
                wait_topics.append(WT_STATUS_TOPIC)
            _wait_for_ready(env, wait_topics, timeout_s=12.0, sim_proc=sim_proc)

            imu_stream = TopicStream(env, "/wt/imu", stop_step=total_steps, is_status_msg=False)
            active_streams_tr: List[TopicStream] = [imu_stream]
            if expect_status:
                st_stream = TopicStream(env, WT_STATUS_TOPIC, stop_step=total_steps, is_status_msg=True)
                active_streams_tr.append(st_stream)
            sched_topics: List[str] = []
            for _, pubs in schedule:
                for topic in pubs:
                    if topic not in sched_topics:
                        sched_topics.append(topic)
            _wait_for_topic_streams(
                env,
                active_streams_tr,
                timeout_s=10.0,
                sim_proc=sim_proc,
                extra_sub_topics=sched_topics if expect_status else (),
            )

            ctx_prefix = f"[{cfg.label}] "
            target_step = 0
            for n_steps, pubs in schedule:
                for topic, val in pubs.items():
                    _gz_pub_double(env, topic, val, repeats=3)
                if pubs:
                    time.sleep(0.08)
                if n_steps > 0:
                    target_step += n_steps
                    _gz_step(env, n_steps)
                    imu_stream.require_step(target_step, timeout_s=15.0, context=ctx_prefix)
                    if st_stream is not None:
                        st_stream.require_step(target_step, timeout_s=15.0, context=ctx_prefix)
        finally:
            if imu_stream is not None:
                imu_stdout = imu_stream.close()
            if st_stream is not None:
                st_stdout = st_stream.close()
            _kill_proc(sim_proc)

        sim_log_text = sim_log.read_text(encoding="utf-8", errors="replace")
        imu_msgs = _parse_json_stream(imu_stdout)
        st_msgs_raw = _parse_json_stream(st_stdout)

    imu_by_step: Dict[int, Dict[str, Any]] = {}
    for m in imu_msgs:
        s = int(round(_stamp_ns(m) / 1_000_000))
        if s >= 1:
            imu_by_step[s] = m

    status_by_step: Dict[int, Dict[str, Any]] = {}
    for m in st_msgs_raw:
        try:
            inner = json.loads(m.get("data", "{}"))
            s = int(inner.get("sim_step", 0))
            if s >= 1:
                status_by_step[s] = inner
        except Exception:
            pass

    missing_steps: List[int] = []
    omega_prev = np.zeros(3, dtype=float)
    prev_step = 0
    trace: List[Dict[str, Any]] = []
    for s in range(1, total_steps + 1):
        im = imu_by_step.get(s)
        st = status_by_step.get(s) if expect_status else {}
        if im is None or (expect_status and st is None):
            missing_steps.append(s)
            continue
        a_frd = _vec3_from_dict(im.get("linearAcceleration"))
        w_frd = _vec3_from_dict(im.get("angularVelocity"))
        step_delta = s - prev_step
        dt_eff = max(1, step_delta) * DT
        alpha_frd = (w_frd - omega_prev) / dt_eff
        alpha_valid = (step_delta == 1)
        omega_prev = w_frd
        prev_step = s
        trace.append({
            "step": s,
            "sim_time_s": float(st.get("sim_time_s", s * DT)) if isinstance(st, dict) else s * DT,
            "a_frd": a_frd,
            "omega_frd": w_frd,
            "alpha_frd": alpha_frd,
            "alpha_valid": alpha_valid,
            "status": st,
        })

    return {
        "label": cfg.label,
        "params": params,
        "inertial": inertial,
        "trace": trace,
        "total_steps": total_steps,
        "missing_steps": missing_steps,
        "sim_log": sim_log_text,
    }


def _check_propwash_plugin_built(base_env: Optional[Dict[str, str]] = None) -> Path:
    """Precheck AdvancedLiftDragPropwashPlugin on the exact same
    `GZ_SIM_SYSTEM_PLUGIN_PATH` used by runtime `gz sim`.

    Raises FileNotFoundError listing searched directories if missing.
    """
    found, _ = gz_env.resolve_plugin_env(
        plugin_filename=gz_env.DEFAULT_PROPWASH_PLUGIN,
        base_env=base_env,
        required=True,
    )
    assert found is not None
    return found
