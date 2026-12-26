#!/usr/bin/env python3
"""Automated ArduPlane SITL + Gazebo A/B/C & M2 (D100/D85) comparison flight runner.

Generates isolated temporary model & world variants from
`models/advanced_plane_with_ardupilot/model.sdf` and
`worlds/advanced_plane_runway.sdf` (leaving originals untouched), validates
each generated SDF with `scripts/check_sdf.sh`, runs Gazebo headless +
ArduPlane SITL (`--model JSON`) serially with unique `GZ_PARTITION` and
`SITL_WORKDIR`, subscribes to `<status_topic>` for closed-loop propwash,
propulsion, and battery voltage observability, executes:
  EKF ready -> TAKEOFF -> arm -> liftoff -> climb to 40 m -> LOITER settle
and records independent `flight_pass`, `propwash_pass`, and `voltage_pass` verdicts.

Supported groups:
  - A:    Upstream `gz-sim-advanced-lift-drag-system` + `Thruster` + `JointPositionController`
  - B:    `AdvancedLiftDragPropwashPlugin` (extensions off) + `<status_topic>`
  - C:    Group B + minimal axial propwash (`external_thrust`) + `<status_topic>`
          (supports `--disconnect-propwash` negative control)
  - D100: M2 full `builtin` propulsion (12.60 V = 100%, no visual_joint double-inertia)
          + `builtin_actuator` (no Thruster/JPC)
  - D85:  M2 full `builtin` propulsion (10.71 V = 85%, no visual_joint double-inertia)
          + `builtin_actuator` (no Thruster/JPC; supports `--disable-voltage-pub`)

Usage:
  python3 tests/aero/run_sitl_abc.py --groups A B C --json-out /tmp/sitl_abc.json
  python3 tests/aero/run_sitl_abc.py --groups C --disconnect-propwash --json-out /tmp/sitl_c_neg.json
  python3 tests/aero/run_sitl_abc.py --groups D100 D85 --json-out /tmp/sitl_m2.json
  python3 tests/aero/run_sitl_abc.py --groups D85 --disable-voltage-pub --json-out /tmp/sitl_d85_novolt.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from pymavlink import mavutil

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import gz_env  # noqa: E402

ARDUPILOT_ROOT = Path(os.environ.get("ARDUPILOT_HOME", str(REPO_ROOT.parent / "ardupilot")))

resolve_gz_bin = gz_env.resolve_gz_bin
resolve_arduplane_bin = gz_env.resolve_arduplane_bin

GZ_BIN = gz_env.resolve_gz_bin()
GZ_JETTY_BIN = GZ_BIN  # Compatibility alias
ARDUPLANE_BIN = gz_env.resolve_arduplane_bin()

PLANE_PARM = ARDUPILOT_ROOT / "Tools" / "autotest" / "models" / "plane.parm"
ADV_PARM = REPO_ROOT / "config" / "gazebo-advanced-plane.parm"
ORIG_MODEL_DIR = REPO_ROOT / "models" / "advanced_plane_with_ardupilot"
ORIG_MODEL_SDF = ORIG_MODEL_DIR / "model.sdf"
ORIG_MODEL_CFG = ORIG_MODEL_DIR / "model.config"
ORIG_WORLD_SDF = REPO_ROOT / "worlds" / "advanced_plane_runway.sdf"
CHECK_SDF_SH = gz_env.CHECK_SDF_SH

UPSTREAM_PLUGIN_FILE = "gz-sim-advanced-lift-drag-system"
PROPWASH_PLUGIN_FILE = "AdvancedLiftDragPropwashPlugin"
PROPWASH_PLUGIN_NAME = "gz::sim::systems::AdvancedLiftDragPropwash"

STATUS_TOPIC = "/model/advanced_plane/aero_propwash/status"
BATTERY_VOLTAGE_TOPIC = "/model/advanced_plane/battery/voltage"
DISCONNECTED_THRUST_TOPIC = "/review_no_publisher/slipstream"
THRESHOLD_DEF = "rel_alt >= 0.5 m and airspeed >= 5.0 m/s"

HOME_LAT = -35.363262
HOME_LON = 149.165237
HOME_ALT = 584.0
HOME_HDG = 0.0
CRUISE_AIRSPEED = 16.0

VALID_GROUPS = ("A", "B", "C", "D100", "D85")


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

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
        proc.wait(timeout=3.0)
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


def _haversine_m(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    r = 6371000.0
    p1 = math.radians(lat1_deg)
    p2 = math.radians(lat2_deg)
    dp = math.radians(lat2_deg - lat1_deg)
    dl = math.radians(lon2_deg - lon1_deg)
    a = math.sin(0.5 * dp) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(0.5 * dl) ** 2
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def _wait_for_tcp_port(host: str, port: int, timeout_s: float = 20.0) -> None:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            with socket.create_connection((host, port), timeout=0.5):
                return
        except OSError:
            time.sleep(0.15)
    raise TimeoutError(f"Timed out waiting for TCP {host}:{port}")


def _validate_sdf(sdf_path: Path, extra_resource_dirs: List[Path]) -> None:
    gz_env.run_check_sdf(
        sdf_path,
        gz_bin=GZ_BIN,
        extra_resource_dirs=extra_resource_dirs,
    )


def _set_or_add(parent: ET.Element, tag: str, text: str) -> ET.Element:
    el = parent.find(tag)
    if el is None:
        el = ET.SubElement(parent, tag)
    el.text = text
    return el


# ---------------------------------------------------------------------------
# Temporary A / B / C / D100 / D85 variant generator
# ---------------------------------------------------------------------------

def generate_variant(
    group: str,
    staging_dir: Path,
    c_wing_immersion: float = 0.0,
    c_swirl_factor: float = 0.0,
    disconnect_propwash: bool = False,
    speedup_rtf: float = 1.0,
) -> Tuple[Path, Path, Path]:
    """Generate isolated model + world SDFs under staging_dir (originals untouched)."""
    group = group.upper()
    if group not in VALID_GROUPS:
        raise ValueError(f"Unknown group {group!r}; expected one of {VALID_GROUPS}")

    variant_model_name = f"advanced_plane_variant_{group.lower()}"
    models_root = staging_dir / "models"
    worlds_root = staging_dir / "worlds"
    model_dir = models_root / variant_model_name
    model_dir.mkdir(parents=True, exist_ok=True)
    worlds_root.mkdir(parents=True, exist_ok=True)

    cfg_tree = ET.parse(str(ORIG_MODEL_CFG))
    cfg_root = cfg_tree.getroot()
    name_el = cfg_root.find("name")
    if name_el is not None:
        name_el.text = variant_model_name
    cfg_tree.write(str(model_dir / "model.config"), encoding="utf-8", xml_declaration=True)

    tree = ET.parse(str(ORIG_MODEL_SDF))
    root = tree.getroot()
    model_el = root.find("model")
    if model_el is None:
        raise RuntimeError(f"No <model> element in {ORIG_MODEL_SDF}")
    model_el.attrib["name"] = variant_model_name

    aero_plugin = None
    for p in model_el.findall("plugin"):
        if p.attrib.get("filename") == UPSTREAM_PLUGIN_FILE:
            aero_plugin = p
            break
    if aero_plugin is None:
        raise RuntimeError(f"Could not find {UPSTREAM_PLUGIN_FILE} in {ORIG_MODEL_SDF}")

    if group in ("B", "C", "D100", "D85"):
        aero_plugin.attrib["filename"] = PROPWASH_PLUGIN_FILE
        aero_plugin.attrib["name"] = PROPWASH_PLUGIN_NAME
        _set_or_add(aero_plugin, "status_topic", STATUS_TOPIC)
        _set_or_add(aero_plugin, "status_rate_hz", "20.0")

    if group == "C":
        thrust_topic = (
            DISCONNECTED_THRUST_TOPIC
            if disconnect_propwash
            else "/model/advanced_plane/joint/rotor_puller_joint/cmd_thrust"
        )
        pe = ET.SubElement(aero_plugin, "propeller")
        ET.SubElement(pe, "name").text = "puller_prop"
        ET.SubElement(pe, "mode").text = "external_thrust"
        ET.SubElement(pe, "thrust_topic").text = thrust_topic
        ET.SubElement(pe, "min_thrust").text = "0.0"
        ET.SubElement(pe, "max_thrust").text = "20.0"
        ET.SubElement(pe, "propeller_diameter").text = "0.22"
        ET.SubElement(pe, "position").text = "0.22 0 0"
        ET.SubElement(pe, "axis").text = "1 0 0"
        ET.SubElement(pe, "immersed_cp").text = "-0.12 0 0"
        ET.SubElement(pe, "wing_immersion").text = f"{c_wing_immersion:.6f}"
        ET.SubElement(pe, "downstream_distance").text = "0.50"
        ET.SubElement(pe, "wake_efficiency").text = "0.85"
        ET.SubElement(pe, "turning_direction").text = "ccw"
        ET.SubElement(pe, "swirl_factor").text = f"{c_swirl_factor:.6f}"

        for cs in aero_plugin.findall("control_surface"):
            sname = (cs.findtext("name") or "").strip()
            if sname in ("servo_2", "servo_3"):
                ET.SubElement(cs, "propeller").text = "puller_prop"
                ET.SubElement(cs, "propwash_factor").text = "0.85"
                ET.SubElement(cs, "downstream_distance").text = "0.72"
            elif sname in ("servo_0", "servo_1"):
                ET.SubElement(cs, "propwash_factor").text = "0.0"

    elif group in ("D100", "D85"):
        # Remove gz-sim-thruster-system and the 4 JointPositionController plugins
        for p in list(model_el.findall("plugin")):
            fn = p.attrib.get("filename", "")
            if fn in ("gz-sim-thruster-system", "gz-sim-joint-position-controller-system"):
                model_el.remove(p)

        # Update ArduPilotPlugin channel 2 (throttle) to normalized 0..1 on /advanced_plane/cmd_throttle
        for p in model_el.findall("plugin"):
            if p.attrib.get("filename") == "ArduPilotPlugin":
                for ctrl in p.findall("control"):
                    ch = ctrl.attrib.get("channel", "")
                    jname = (ctrl.findtext("jointName") or "").strip()
                    if ch == "2" or jname == "rotor_puller_joint":
                        _set_or_add(ctrl, "cmd_topic", "/advanced_plane/cmd_throttle")
                        _set_or_add(ctrl, "multiplier", "1.0")
                        _set_or_add(ctrl, "offset", "0.0")

        # Configure <battery>
        batt = ET.SubElement(aero_plugin, "battery")
        ET.SubElement(batt, "nominal_voltage").text = "12.6"
        ET.SubElement(batt, "voltage_topic").text = BATTERY_VOLTAGE_TOPIC

        # Configure calibrated builtin <propeller> WITHOUT <visual_joint_name>
        # so inertial reaction torque is applied solely by PropulsionRotorModel
        # (eliminates double inertial torque from spinning physical rotor_puller_joint).
        pe = ET.SubElement(aero_plugin, "propeller")
        ET.SubElement(pe, "name").text = "puller_prop"
        ET.SubElement(pe, "mode").text = "builtin"
        ET.SubElement(pe, "cmd_topic").text = "/advanced_plane/cmd_throttle"
        ET.SubElement(pe, "cmd_timeout").text = "0.5"
        ET.SubElement(pe, "max_thrust").text = "10.0"
        ET.SubElement(pe, "max_rpm").text = "12000.0"
        ET.SubElement(pe, "thrust_expo").text = "0.30"
        ET.SubElement(pe, "slew_max").text = "12.0"
        ET.SubElement(pe, "delay").text = "0.010"
        ET.SubElement(pe, "time_constant_up").text = "0.04"
        ET.SubElement(pe, "time_constant_down").text = "0.10"
        ET.SubElement(pe, "turning_direction").text = "ccw"
        ET.SubElement(pe, "torque_ratio").text = "0.018"
        ET.SubElement(pe, "rotor_inertia").text = "3.0e-5"
        ET.SubElement(pe, "pitch_speed").text = "40.0"
        ET.SubElement(pe, "momentum_drag_coeff").text = "0.20"
        ET.SubElement(pe, "propeller_diameter").text = "0.22"
        ET.SubElement(pe, "position").text = "0.22 0 0"
        ET.SubElement(pe, "axis").text = "1 0 0"
        ET.SubElement(pe, "immersed_cp").text = "-0.12 0 0"
        ET.SubElement(pe, "wing_immersion").text = "0.18"
        ET.SubElement(pe, "downstream_distance").text = "0.45"
        ET.SubElement(pe, "wake_efficiency").text = "0.85"
        ET.SubElement(pe, "swirl_factor").text = "0.0"

        servo_topic_map = {
            "servo_0": "/advanced_plane/cmd_servo_0",
            "servo_1": "/advanced_plane/cmd_servo_1",
            "servo_2": "/advanced_plane/cmd_servo_2",
            "servo_3": "/advanced_plane/cmd_servo_3",
        }
        for cs in aero_plugin.findall("control_surface"):
            sname = (cs.findtext("name") or "").strip()
            if sname in ("servo_2", "servo_3"):
                ET.SubElement(cs, "propeller").text = "puller_prop"
                ET.SubElement(cs, "propwash_factor").text = "0.85"
                ET.SubElement(cs, "downstream_distance").text = "0.72"
            elif sname in ("servo_0", "servo_1"):
                ET.SubElement(cs, "propwash_factor").text = "0.0"

            if sname in servo_topic_map:
                ae = ET.SubElement(cs, "actuator")
                ET.SubElement(ae, "mode").text = "builtin_actuator"
                ET.SubElement(ae, "cmd_topic").text = servo_topic_map[sname]
                ET.SubElement(ae, "init_angle").text = "0.0"
                ET.SubElement(ae, "min_angle").text = "-0.53"
                ET.SubElement(ae, "max_angle").text = "0.53"
                ET.SubElement(ae, "delay").text = "0.015"
                ET.SubElement(ae, "time_constant").text = "0.030"
                ET.SubElement(ae, "max_rate").text = "8.0"
                ET.SubElement(ae, "deadband").text = "0.0"
                ET.SubElement(ae, "cmd_timeout").text = "0.0"

    model_sdf_path = model_dir / "model.sdf"
    tree.write(str(model_sdf_path), encoding="utf-8", xml_declaration=True)

    wtree = ET.parse(str(ORIG_WORLD_SDF))
    wroot = wtree.getroot()
    world_el = wroot.find("world")
    if world_el is None:
        raise RuntimeError(f"No <world> element in {ORIG_WORLD_SDF}")
    if speedup_rtf >= 0.0:
        phys = world_el.find("physics")
        if phys is not None:
            rtf_el = phys.find("real_time_factor")
            if rtf_el is not None:
                rtf_el.text = f"{speedup_rtf:g}"

    replaced = False
    for inc in world_el.findall("include"):
        uri = inc.find("uri")
        if uri is not None and (uri.text or "").strip() == "model://advanced_plane_with_ardupilot":
            uri.text = f"model://{variant_model_name}"
            replaced = True
            break
    if not replaced:
        raise RuntimeError("Could not locate advanced_plane_with_ardupilot <include> in world SDF")

    world_sdf_path = worlds_root / f"advanced_plane_runway_{group.lower()}.sdf"
    wtree.write(str(world_sdf_path), encoding="utf-8", xml_declaration=True)

    _validate_sdf(model_sdf_path, [models_root, worlds_root])
    _validate_sdf(world_sdf_path, [models_root, worlds_root])
    return model_sdf_path, world_sdf_path, models_root


# ---------------------------------------------------------------------------
# Background Gazebo status monitor & battery voltage publisher
# ---------------------------------------------------------------------------

class StatusMonitor:
    """Subscribes to `<status_topic>` via `gz topic -e --json-output` in a
    background thread and aggregates propwash, propulsion, and per-phase
    battery voltage telemetry."""

    def __init__(self, env: Dict[str, str], topic: str = STATUS_TOPIC) -> None:
        self._env = env
        self._topic = topic
        self._proc: Optional[subprocess.Popen] = None
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._in_loiter_sample = False
        self._flight_phase = "pre_arm"

        self.status_msg_count: int = 0
        self.last_status_sim_time_s: float = 0.0
        self.prop_rx_count: int = 0
        self.last_cmd_sim_time_s: float = 0.0
        self.max_effective_thrust_N: float = 0.0
        self.max_ctrl_slip_torque_norm_Nm: float = 0.0
        self.loiter_thrusts: List[float] = []
        self.loiter_voltages: List[float] = []

        self.battery_rx_count: int = 0
        self.battery_has_msg: bool = False
        self.battery_last_sim_time_s: float = 0.0
        self.last_valid_pre_arm_V: Optional[float] = None
        self.phase_voltages: Dict[str, List[float]] = {
            "pre_arm": [],
            "takeoff_climb": [],
            "loiter": [],
        }
        self._phase_rx_start: Dict[str, Optional[int]] = {
            "pre_arm": 0,
            "takeoff_climb": None,
            "loiter": None,
        }
        self._phase_rx_end: Dict[str, Optional[int]] = {
            "pre_arm": 0,
            "takeoff_climb": None,
            "loiter": None,
        }
        self._phase_max_msg_age_s: Dict[str, Optional[float]] = {
            "pre_arm": None,
            "takeoff_climb": None,
            "loiter": None,
        }

    def start(self) -> None:
        self._proc = subprocess.Popen(
            [GZ_BIN, "topic", "-e", "--json-output", "-t", self._topic],
            env=self._env,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def set_loiter_sampling(self, active: bool) -> None:
        with self._lock:
            self._in_loiter_sample = active

    def set_flight_phase(self, phase: str) -> None:
        with self._lock:
            if phase in self.phase_voltages:
                self._flight_phase = phase
                if self._phase_rx_start[phase] is None:
                    self._phase_rx_start[phase] = self.battery_rx_count
                    self._phase_rx_end[phase] = self.battery_rx_count

    def _run(self) -> None:
        assert self._proc is not None and self._proc.stdout is not None
        for line in self._proc.stdout:
            line = line.strip()
            if not line or not line.startswith("{"):
                continue
            try:
                outer = json.loads(line)
                raw = outer.get("data", "")
                if not raw:
                    continue
                st = json.loads(raw)
            except Exception:
                continue

            with self._lock:
                self.status_msg_count += 1
                sim_t = float(st.get("sim_time_s", self.last_status_sim_time_s))
                self.last_status_sim_time_s = sim_t

                brx = int(st.get("battery_rx_count", 0))
                if brx > self.battery_rx_count:
                    self.battery_rx_count = brx
                bhas = bool(st.get("battery_has_msg", False))
                if bhas:
                    self.battery_has_msg = True
                blt = float(st.get("battery_last_sim_time_s", 0.0))
                if blt > self.battery_last_sim_time_s:
                    self.battery_last_sim_time_s = blt
                bv = float(st.get("battery_voltage", 12.6))

                ph = self._flight_phase
                self.phase_voltages[ph].append(bv)
                if self._phase_rx_start[ph] is None:
                    self._phase_rx_start[ph] = brx
                self._phase_rx_end[ph] = brx
                if bhas:
                    age_s = max(0.0, sim_t - blt)
                    prev_max = self._phase_max_msg_age_s[ph]
                    self._phase_max_msg_age_s[ph] = age_s if prev_max is None else max(prev_max, age_s)
                    if ph == "pre_arm":
                        self.last_valid_pre_arm_V = bv

                props = st.get("propellers", [])
                sum_t = 0.0
                for p in props:
                    rx = int(p.get("rx_count", 0))
                    if rx > self.prop_rx_count:
                        self.prop_rx_count = rx
                    lct = float(p.get("last_cmd_sim_time_s", 0.0))
                    if lct > self.last_cmd_sim_time_s:
                        self.last_cmd_sim_time_s = lct
                    t_eff = float(p.get("effective_thrust_N", 0.0))
                    if t_eff > self.max_effective_thrust_N:
                        self.max_effective_thrust_N = t_eff
                    sum_t += t_eff

                c_tau = st.get("ctrl_slip_torque_frd", [0.0, 0.0, 0.0])
                tau_norm = math.sqrt(sum(float(x) ** 2 for x in c_tau))
                if tau_norm > self.max_ctrl_slip_torque_norm_Nm:
                    self.max_ctrl_slip_torque_norm_Nm = tau_norm

                if self._in_loiter_sample:
                    self.loiter_thrusts.append(sum_t)
                    self.loiter_voltages.append(bv)

    def stop(self) -> Dict[str, Any]:
        _kill_proc(self._proc)
        if self._thread is not None:
            self._thread.join(timeout=1.5)
        with self._lock:
            mean_t = float(np.mean(self.loiter_thrusts)) if self.loiter_thrusts else 0.0
            mean_v = float(np.mean(self.loiter_voltages)) if self.loiter_voltages else 0.0
            last_pre_v = (
                round(float(self.last_valid_pre_arm_V), 3)
                if self.last_valid_pre_arm_V is not None
                else None
            )
            phase_stats: Dict[str, Dict[str, Any]] = {}
            for pname, vals in self.phase_voltages.items():
                rx_s = self._phase_rx_start[pname]
                rx_e = self._phase_rx_end[pname]
                rx_d = (rx_e - rx_s) if (rx_s is not None and rx_e is not None) else 0
                max_age = self._phase_max_msg_age_s[pname]
                entry: Dict[str, Any] = {
                    "samples": len(vals),
                    "min_V": round(float(min(vals)), 3) if vals else None,
                    "max_V": round(float(max(vals)), 3) if vals else None,
                    "mean_V": round(float(np.mean(vals)), 3) if vals else None,
                    "rx_start": rx_s,
                    "rx_end": rx_e,
                    "rx_delta": rx_d,
                    "max_msg_age_s": round(float(max_age), 3) if max_age is not None else None,
                }
                if pname == "pre_arm":
                    entry["last_valid_pre_arm_V"] = last_pre_v
                phase_stats[pname] = entry

            return {
                "status_msg_count": self.status_msg_count,
                "last_status_sim_time_s": round(self.last_status_sim_time_s, 3),
                "prop_rx_count": self.prop_rx_count,
                "last_cmd_sim_time_s": round(self.last_cmd_sim_time_s, 3),
                "max_effective_thrust_N": round(self.max_effective_thrust_N, 4),
                "mean_loiter_thrust_N": round(mean_t, 4),
                "max_ctrl_slip_torque_norm_Nm": round(self.max_ctrl_slip_torque_norm_Nm, 6),
                "mean_loiter_battery_V": round(mean_v, 3),
                "battery_rx_count": self.battery_rx_count,
                "battery_has_msg": self.battery_has_msg,
                "battery_last_sim_time_s": round(self.battery_last_sim_time_s, 3),
                "last_valid_pre_arm_V": last_pre_v,
                "battery_phase_stats": phase_stats,
            }


class BatteryVoltagePublisher:
    """Publishes constant battery voltage periodically during D100 / D85 runs.
    Supports clean stop/start toggling for per-phase voltage-gap negative controls."""

    def __init__(self, env: Dict[str, str], voltage: float, topic: str = BATTERY_VOLTAGE_TOPIC) -> None:
        self._env = env
        self._voltage = voltage
        self._topic = topic
        self._stop_ev: Optional[threading.Event] = None
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_ev = threading.Event()
        self._thread = threading.Thread(target=self._run, args=(self._stop_ev,), daemon=True)
        self._thread.start()

    def _run(self, stop_ev: threading.Event) -> None:
        while not stop_ev.is_set():
            try:
                subprocess.run(
                    [
                        GZ_BIN, "topic",
                        "-t", self._topic,
                        "-m", "gz.msgs.Double",
                        "-p", f"data: {self._voltage:.4f}",
                    ],
                    env=self._env,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=3.0,
                )
            except Exception:
                pass
            stop_ev.wait(0.5)

    def stop(self) -> None:
        if self._stop_ev is not None:
            self._stop_ev.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._stop_ev = None
        self._thread = None


# ---------------------------------------------------------------------------
# MAVLink automated takeoff + climb + loiter runner
# ---------------------------------------------------------------------------

def _request_data_streams(mav: mavutil.mavfile) -> None:
    mav.mav.request_data_stream_send(
        mav.target_system,
        mav.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        20,
        1,
    )
    msg_rates = [
        (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50_000),
        (mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 50_000),
        (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 50_000),
        (mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 50_000),
        (mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 200_000),
        (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 200_000),
    ]
    for msg_id, interval_us in msg_rates:
        mav.mav.command_long_send(
            mav.target_system,
            mav.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            msg_id,
            interval_us,
            0, 0, 0, 0, 0,
        )


def _set_mode(mav: mavutil.mavfile, mode_name: str) -> None:
    mapping = mav.mode_mapping()
    if mode_name not in mapping:
        raise RuntimeError(f"Mode {mode_name!r} not in ArduPlane mode mapping: {list(mapping)}")
    mode_id = mapping[mode_name]
    mav.mav.set_mode_send(
        mav.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id,
    )


def run_group_flight(
    group: str,
    timeout_s: float = 180.0,
    loiter_settle_s: float = 12.0,
    loiter_sample_s: float = 15.0,
    target_alt_m: float = 40.0,
    c_wing_immersion: float = 0.0,
    c_swirl_factor: float = 0.0,
    disconnect_propwash: bool = False,
    disable_voltage_pub: bool = False,
    voltage_gap_phase: str = "none",
    speedup: float = 1.0,
    extra_parm: Optional[Path] = None,
) -> Dict[str, Any]:
    """Run one complete isolated SITL flight for Group A, B, C, D100, or D85."""
    group = group.upper()
    _, resolved_gz_env = gz_env.resolve_plugin_env(
        plugin_filename=gz_env.DEFAULT_ARDUPILOT_PLUGIN,
        base_env=os.environ,
        required=True,
    )
    if group in ("B", "C", "D100", "D85"):
        _, resolved_gz_env = gz_env.resolve_plugin_env(
            plugin_filename=gz_env.DEFAULT_PROPWASH_PLUGIN,
            base_env=resolved_gz_env,
            required=True,
        )
    if not ARDUPLANE_BIN.is_file():
        raise RuntimeError(f"ArduPlane SITL binary not found at {ARDUPLANE_BIN}")

    partition = f"sitl-{group.lower()}-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    tags = []
    if group == "C" and disconnect_propwash:
        tags.append("DISCONNECTED PROPWASH")
    if group in ("D100", "D85") and disable_voltage_pub:
        tags.append("VOLTAGE PUB DISABLED")
    if group in ("D100", "D85") and voltage_gap_phase != "none":
        tags.append(f"VOLTAGE GAP={voltage_gap_phase}")
    tag_str = f" [{' | '.join(tags)}]" if tags else ""
    print(f"\n=== [SITL Group {group}{tag_str}] partition={partition} ===")

    with tempfile.TemporaryDirectory(prefix=f"ap_sitl_{group.lower()}_") as tmpdir:
        tmp_path = Path(tmpdir)
        staging_dir = tmp_path / "staging"
        sitl_workdir = tmp_path / "sitl_work"
        sitl_workdir.mkdir(parents=True, exist_ok=True)

        gz_rtf = 1.0 if abs(speedup - 1.0) < 1e-6 else speedup
        _, world_sdf, models_root = generate_variant(
            group,
            staging_dir,
            c_wing_immersion=c_wing_immersion,
            c_swirl_factor=c_swirl_factor,
            disconnect_propwash=disconnect_propwash,
            speedup_rtf=gz_rtf,
        )
        print(f"  Generated & validated SDFs for Group {group}: {world_sdf.name}")

        gz_env_dict = dict(resolved_gz_env)
        gz_env_dict["GZ_PARTITION"] = partition
        res_dirs = (
            f"{models_root}:{staging_dir / 'worlds'}:"
            f"{REPO_ROOT / 'models'}:{REPO_ROOT / 'worlds'}"
        )
        existing_res = gz_env_dict.get("GZ_SIM_RESOURCE_PATH", "").strip()
        gz_env_dict["GZ_SIM_RESOURCE_PATH"] = f"{res_dirs}:{existing_res}" if existing_res else res_dirs

        defaults_list = [str(PLANE_PARM), str(ADV_PARM)]
        if extra_parm is not None:
            defaults_list.append(str(extra_parm))
        elif group in ("D100", "D85"):
            m2_parm = tmp_path / "m2_builtin_overlay.parm"
            m2_parm.write_text(
                "TRIM_THROTTLE 48\n"
                "TKOFF_THR_MAX 80\n",
                encoding="utf-8",
            )
            defaults_list.append(str(m2_parm))

        gz_log = tmp_path / "gazebo.log"
        ap_log = tmp_path / "arduplane.log"
        gz_proc = None
        ap_proc = None
        mav = None
        status_mon: Optional[StatusMonitor] = None
        batt_pub: Optional[BatteryVoltagePublisher] = None

        target_voltage_v: Optional[float] = (
            12.60 if group == "D100" else (10.71 if group == "D85" else None)
        )

        try:
            with open(gz_log, "w", encoding="utf-8") as f_gz, open(
                ap_log, "w", encoding="utf-8"
            ) as f_ap:
                gz_proc = subprocess.Popen(
                    [GZ_BIN, "sim", "-s", "-r", str(world_sdf)],
                    env=gz_env_dict,
                    stdout=f_gz,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
                time.sleep(2.0)
                if gz_proc.poll() is not None:
                    raise RuntimeError(
                        f"Gazebo exited early ({gz_proc.returncode}). Log:\n"
                        f"{gz_log.read_text(errors='replace')[-2000:]}"
                    )

                if group in ("B", "C", "D100", "D85"):
                    status_mon = StatusMonitor(gz_env_dict, STATUS_TOPIC)
                    status_mon.start()

                if target_voltage_v is not None and not disable_voltage_pub:
                    batt_pub = BatteryVoltagePublisher(gz_env_dict, target_voltage_v, BATTERY_VOLTAGE_TOPIC)
                    batt_pub.start()

                ap_cmd = [
                    str(ARDUPLANE_BIN),
                    "--model", "JSON",
                    "--speedup", f"{speedup:g}",
                    "--defaults", ",".join(defaults_list),
                    "--home", f"{HOME_LAT},{HOME_LON},{HOME_ALT},{HOME_HDG}",
                    "--serial0", "tcp:0",
                    "--wipe",
                ]
                ap_proc = subprocess.Popen(
                    ap_cmd,
                    cwd=str(sitl_workdir),
                    stdout=f_ap,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )

            _wait_for_tcp_port("127.0.0.1", 5760, timeout_s=25.0)
            mav = mavutil.mavlink_connection("tcp:127.0.0.1:5760")
            hb = mav.wait_heartbeat(timeout=20.0)
            if hb is None:
                raise RuntimeError("No MAVLink heartbeat received from ArduPlane SITL")
            print(f"  Connected MAVLink (sysid={mav.target_system}, compid={mav.target_component})")
            _request_data_streams(mav)

            wall_start = time.monotonic()
            sim_t0: Optional[float] = None
            sim_t_now: float = 0.0
            last_servo_t: Optional[float] = None

            armed = False
            custom_mode = -1
            ekf_flags = 0
            prearm_healthy = False
            ekf_ready_seen = False

            lat_deg = HOME_LAT
            lon_deg = HOME_LON
            rel_alt_m = 0.0
            airspeed_mps = 0.0
            groundspeed_mps = 0.0
            throttle_pct = 0.0
            roll_deg = 0.0
            pitch_deg = 0.0

            phase = "WAIT_EKF"
            last_cmd_wall = 0.0
            t_arm_sim: Optional[float] = None
            arm_lat: Optional[float] = None
            arm_lon: Optional[float] = None

            liftoff_recorded = False
            liftoff_airspeed: Optional[float] = None
            liftoff_pitch_deg: Optional[float] = None
            takeoff_roll_dist_m: Optional[float] = None
            liftoff_time_s: Optional[float] = None

            reached_40m_time_s: Optional[float] = None
            loiter_enter_sim: Optional[float] = None
            loiter_sample_start: float = 0.0

            loiter_samples: List[Dict[str, float]] = []
            sat_time_s = {"aileron": 0.0, "elevator": 0.0, "rudder": 0.0, "any_surface": 0.0}
            msg_counts = {
                "VFR_HUD": 0,
                "ATTITUDE": 0,
                "GLOBAL_POSITION_INT": 0,
                "SERVO_OUTPUT_RAW": 0,
            }

            mode_map = mav.mode_mapping()
            takeoff_mode_id = mode_map["TAKEOFF"]
            loiter_mode_id = mode_map["LOITER"]
            prearm_bit = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
            ekf_req_mask = 0x01 | 0x02 | 0x04 | 0x10

            wall_phase_start = time.monotonic()
            sim_rtf_start_wall: Optional[float] = None
            sim_rtf_start_sim: Optional[float] = None

            while True:
                wall_now = time.monotonic()
                if wall_now - wall_start > timeout_s:
                    raise TimeoutError(
                        f"Group {group} flight timed out in phase={phase} "
                        f"(sim_t={sim_t_now:.1f}s, alt={rel_alt_m:.1f}m, aspd={airspeed_mps:.1f}m/s)"
                    )

                if gz_proc.poll() is not None:
                    raise RuntimeError(f"Gazebo exited unexpectedly with code {gz_proc.returncode}")
                if ap_proc.poll() is not None:
                    raise RuntimeError(f"ArduPlane exited unexpectedly with code {ap_proc.returncode}")

                msg = mav.recv_match(blocking=True, timeout=0.05)
                mtype = msg.get_type() if msg is not None else None
                if msg is not None:
                    if mtype == "HEARTBEAT":
                        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                        custom_mode = int(msg.custom_mode)
                    elif mtype == "STATUSTEXT":
                        txt = str(msg.text).strip()
                        if "is using GPS" in txt or "EKF3 IMU0 is using GPS" in txt:
                            ekf_ready_seen = True
                    elif mtype == "SYS_STATUS":
                        prearm_healthy = bool(msg.onboard_control_sensors_health & prearm_bit)
                    elif mtype == "EKF_STATUS_REPORT":
                        ekf_flags = int(msg.flags)
                        if (ekf_flags & ekf_req_mask) == ekf_req_mask:
                            ekf_ready_seen = True
                    elif mtype == "ATTITUDE":
                        msg_counts["ATTITUDE"] += 1
                        sim_t_now = float(msg.time_boot_ms) * 1e-3
                        if sim_t0 is None:
                            sim_t0 = sim_t_now
                        roll_deg = math.degrees(float(msg.roll))
                        pitch_deg = math.degrees(float(msg.pitch))
                    elif mtype == "VFR_HUD":
                        msg_counts["VFR_HUD"] += 1
                        airspeed_mps = float(msg.airspeed)
                        groundspeed_mps = float(msg.groundspeed)
                        throttle_pct = float(msg.throttle)
                    elif mtype == "GLOBAL_POSITION_INT":
                        msg_counts["GLOBAL_POSITION_INT"] += 1
                        sim_t_now = float(msg.time_boot_ms) * 1e-3
                        if sim_t0 is None:
                            sim_t0 = sim_t_now
                        lat_deg = float(msg.lat) * 1e-7
                        lon_deg = float(msg.lon) * 1e-7
                        rel_alt_m = float(msg.relative_alt) * 1e-3
                    elif mtype == "SERVO_OUTPUT_RAW":
                        msg_counts["SERVO_OUTPUT_RAW"] += 1
                        t_s = float(msg.time_usec) * 1e-6
                        if t_arm_sim is not None and last_servo_t is not None:
                            dt_s = max(0.0, min(0.5, t_s - last_servo_t))
                            s1 = int(msg.servo1_raw)
                            s2 = int(msg.servo2_raw)
                            s4 = int(msg.servo4_raw)
                            sat1 = (s1 <= 1020) or (s1 >= 1980)
                            sat2 = (s2 <= 1020) or (s2 >= 1980)
                            sat4 = (s4 <= 1020) or (s4 >= 1980)
                            if sat1:
                                sat_time_s["aileron"] += dt_s
                            if sat2:
                                sat_time_s["elevator"] += dt_s
                            if sat4:
                                sat_time_s["rudder"] += dt_s
                            if sat1 or sat2 or sat4:
                                sat_time_s["any_surface"] += dt_s
                        last_servo_t = t_s

                if phase == "WAIT_EKF":
                    if (ekf_ready_seen and prearm_healthy and sim_t_now >= 3.0) or (
                        ekf_ready_seen and sim_t_now >= 12.0
                    ):
                        print(f"  EKF ready at sim_t={sim_t_now:.2f}s (flags=0x{ekf_flags:x}, prearm={prearm_healthy})")
                        phase = "SET_TAKEOFF"
                        last_cmd_wall = 0.0

                elif phase == "SET_TAKEOFF":
                    if custom_mode == takeoff_mode_id:
                        print(f"  Mode=TAKEOFF confirmed at sim_t={sim_t_now:.2f}s")
                        phase = "ARM"
                        last_cmd_wall = 0.0
                    elif wall_now - last_cmd_wall >= 0.5:
                        _set_mode(mav, "TAKEOFF")
                        last_cmd_wall = wall_now

                elif phase == "ARM":
                    if armed:
                        t_arm_sim = sim_t_now
                        arm_lat = lat_deg
                        arm_lon = lon_deg
                        sim_rtf_start_wall = wall_now
                        sim_rtf_start_sim = sim_t_now
                        if status_mon is not None:
                            status_mon.set_flight_phase("takeoff_climb")
                        if voltage_gap_phase == "takeoff_climb" and batt_pub is not None:
                            batt_pub.stop()
                            print(f"  [VoltageGap] Stopped BatteryVoltagePublisher at TAKEOFF_CLIMB entry (sim_t={t_arm_sim:.2f}s)")
                        print(f"  Armed in TAKEOFF at sim_t={t_arm_sim:.2f}s")
                        phase = "TAKEOFF_CLIMB"
                    elif wall_now - last_cmd_wall >= 0.8:
                        mav.mav.command_long_send(
                            mav.target_system,
                            mav.target_component,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                            0,
                            1, 0, 0, 0, 0, 0, 0,
                        )
                        last_cmd_wall = wall_now

                elif phase == "TAKEOFF_CLIMB":
                    assert t_arm_sim is not None and arm_lat is not None and arm_lon is not None
                    if not liftoff_recorded and rel_alt_m >= 0.5 and airspeed_mps >= 5.0:
                        liftoff_recorded = True
                        liftoff_airspeed = airspeed_mps
                        liftoff_pitch_deg = pitch_deg
                        takeoff_roll_dist_m = _haversine_m(arm_lat, arm_lon, lat_deg, lon_deg)
                        liftoff_time_s = sim_t_now - t_arm_sim
                        print(
                            f"  Liftoff at dt={liftoff_time_s:.2f}s: "
                            f"V_liftoff={liftoff_airspeed:.2f} m/s, "
                            f"roll_dist={takeoff_roll_dist_m:.2f} m, pitch={liftoff_pitch_deg:.1f} deg"
                        )
                    if reached_40m_time_s is None and rel_alt_m >= target_alt_m:
                        reached_40m_time_s = sim_t_now - t_arm_sim
                        print(
                            f"  Reached {target_alt_m:.0f} m at dt={reached_40m_time_s:.2f}s "
                            f"(alt={rel_alt_m:.1f} m, aspd={airspeed_mps:.1f} m/s)"
                        )
                        phase = "ENTER_LOITER"
                        last_cmd_wall = 0.0

                elif phase == "ENTER_LOITER":
                    if custom_mode == loiter_mode_id:
                        loiter_enter_sim = sim_t_now
                        if status_mon is not None:
                            status_mon.set_flight_phase("loiter")
                        if voltage_gap_phase == "takeoff_climb" and batt_pub is not None:
                            batt_pub.start()
                            print(f"  [VoltageGap] Restarted BatteryVoltagePublisher at LOITER entry (sim_t={loiter_enter_sim:.2f}s)")
                        elif voltage_gap_phase == "loiter" and batt_pub is not None:
                            batt_pub.stop()
                            print(f"  [VoltageGap] Stopped BatteryVoltagePublisher at LOITER entry (sim_t={loiter_enter_sim:.2f}s)")
                        print(f"  Entered LOITER at sim_t={loiter_enter_sim:.2f}s")
                        phase = "LOITER_SETTLE"
                    elif wall_now - last_cmd_wall >= 0.5:
                        _set_mode(mav, "LOITER")
                        last_cmd_wall = wall_now

                elif phase == "LOITER_SETTLE":
                    assert loiter_enter_sim is not None
                    if sim_t_now - loiter_enter_sim >= loiter_settle_s:
                        print(
                            f"  Loiter settled ({loiter_settle_s:.0f}s); sampling for {loiter_sample_s:.0f}s..."
                        )
                        phase = "LOITER_SAMPLE"
                        loiter_sample_start = sim_t_now
                        if status_mon is not None:
                            status_mon.set_loiter_sampling(True)

                elif phase == "LOITER_SAMPLE":
                    if mtype == "VFR_HUD":
                        loiter_samples.append({
                            "t": sim_t_now,
                            "alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "groundspeed_mps": groundspeed_mps,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                            "throttle_pct": throttle_pct,
                        })
                    if sim_t_now - loiter_sample_start >= loiter_sample_s:
                        if status_mon is not None:
                            status_mon.set_loiter_sampling(False)
                        break

            wall_end = time.monotonic()
            status_stats = status_mon.stop() if status_mon is not None else {
                "status_msg_count": 0,
                "last_status_sim_time_s": 0.0,
                "prop_rx_count": 0,
                "last_cmd_sim_time_s": 0.0,
                "max_effective_thrust_N": 0.0,
                "mean_loiter_thrust_N": 0.0,
                "max_ctrl_slip_torque_norm_Nm": 0.0,
                "mean_loiter_battery_V": 0.0,
                "battery_rx_count": 0,
                "battery_has_msg": False,
                "battery_last_sim_time_s": 0.0,
                "last_valid_pre_arm_V": None,
                "battery_phase_stats": {},
            }
            status_mon = None

            rtf = (
                (sim_t_now - sim_rtf_start_sim) / max(1e-6, wall_end - sim_rtf_start_wall)
                if (sim_rtf_start_sim is not None and sim_rtf_start_wall is not None)
                else 0.0
            )

            alts = np.array([s["alt_m"] for s in loiter_samples], dtype=float)
            aspds = np.array([s["airspeed_mps"] for s in loiter_samples], dtype=float)
            rolls = np.array([s["roll_deg"] for s in loiter_samples], dtype=float)
            pitches = np.array([s["pitch_deg"] for s in loiter_samples], dtype=float)
            thrs = np.array([s["throttle_pct"] for s in loiter_samples], dtype=float)

            flight_pass = bool(
                liftoff_recorded
                and reached_40m_time_s is not None
                and len(loiter_samples) >= 20
                and abs(float(np.mean(aspds)) - CRUISE_AIRSPEED) < 3.0
                and float(np.mean(alts)) > 30.0
            )

            propwash_expected = group in ("C", "D100", "D85")
            if group == "A":
                propwash_pass = True
            elif group == "B":
                propwash_pass = bool(
                    status_stats["status_msg_count"] >= 10
                    and status_stats["max_ctrl_slip_torque_norm_Nm"] == 0.0
                )
            else:
                propwash_pass = bool(
                    status_stats["status_msg_count"] >= 10
                    and status_stats["prop_rx_count"] > 0
                    and status_stats["max_effective_thrust_N"] > 1.0
                    and status_stats["max_ctrl_slip_torque_norm_Nm"] > 1e-3
                    and status_stats["last_cmd_sim_time_s"] > 0.5
                )

            voltage_expected = group in ("D100", "D85")
            if not voltage_expected:
                voltage_value_pass = True
                voltage_link_pass = True
                voltage_pass = True
            else:
                assert target_voltage_v is not None
                pstats = status_stats.get("battery_phase_stats", {})
                tk = pstats.get("takeoff_climb", {})
                lo = pstats.get("loiter", {})
                last_pre_v = status_stats.get("last_valid_pre_arm_V")
                pre_val_ok = (
                    last_pre_v is not None
                    and abs(float(last_pre_v) - target_voltage_v) <= 0.15
                )
                tk_val_ok = (
                    int(tk.get("samples", 0)) >= 5
                    and tk.get("min_V") is not None
                    and tk.get("max_V") is not None
                    and abs(float(tk["min_V"]) - target_voltage_v) <= 0.15
                    and abs(float(tk["max_V"]) - target_voltage_v) <= 0.15
                )
                lo_val_ok = (
                    int(lo.get("samples", 0)) >= 5
                    and lo.get("min_V") is not None
                    and lo.get("max_V") is not None
                    and abs(float(lo["min_V"]) - target_voltage_v) <= 0.15
                    and abs(float(lo["max_V"]) - target_voltage_v) <= 0.15
                )
                voltage_value_pass = bool(pre_val_ok and tk_val_ok and lo_val_ok)

                tk_link_ok = (
                    int(tk.get("rx_delta", 0)) >= 1
                    and tk.get("max_msg_age_s") is not None
                    and float(tk["max_msg_age_s"]) <= 5.0
                )
                lo_link_ok = (
                    int(lo.get("rx_delta", 0)) >= 1
                    and lo.get("max_msg_age_s") is not None
                    and float(lo["max_msg_age_s"]) <= 5.0
                )
                voltage_link_pass = bool(tk_link_ok and lo_link_ok)
                voltage_pass = bool(voltage_value_pass and voltage_link_pass)

            overall_pass = flight_pass and propwash_pass and voltage_pass

            metrics = {
                "group": group,
                "gz_bin": GZ_BIN,
                "disconnect_propwash": bool(disconnect_propwash and group == "C"),
                "disable_voltage_pub": bool(disable_voltage_pub and voltage_expected),
                "voltage_gap_phase": voltage_gap_phase if voltage_expected else "none",
                "propwash_expected": propwash_expected,
                "voltage_expected": voltage_expected,
                "target_voltage_V": target_voltage_v,
                "flight_pass": flight_pass,
                "propwash_pass": propwash_pass,
                "voltage_value_pass": voltage_value_pass,
                "voltage_link_pass": voltage_link_pass,
                "voltage_pass": voltage_pass,
                "pass": overall_pass,
                "threshold_definition": THRESHOLD_DEF,
                "liftoff_airspeed_mps": round(float(liftoff_airspeed or 0.0), 3),
                "liftoff_pitch_deg": round(float(liftoff_pitch_deg or 0.0), 2),
                "takeoff_roll_distance_m": round(float(takeoff_roll_dist_m or 0.0), 2),
                "liftoff_time_s": round(float(liftoff_time_s or 0.0), 2),
                "time_to_40m_s": round(float(reached_40m_time_s or 0.0), 2),
                "loiter_alt_mean_m": round(float(np.mean(alts)), 2),
                "loiter_alt_std_m": round(float(np.std(alts)), 2),
                "loiter_airspeed_mean_mps": round(float(np.mean(aspds)), 2),
                "loiter_airspeed_err_mps": round(float(np.mean(aspds) - CRUISE_AIRSPEED), 2),
                "loiter_roll_mean_deg": round(float(np.mean(rolls)), 2),
                "loiter_roll_std_deg": round(float(np.std(rolls)), 2),
                "loiter_pitch_mean_deg": round(float(np.mean(pitches)), 2),
                "loiter_pitch_std_deg": round(float(np.std(pitches)), 2),
                "loiter_throttle_mean_pct": round(float(np.mean(thrs)), 2),
                "surface_saturation_time_s": {k: round(v, 3) for k, v in sat_time_s.items()},
                "msg_counts": msg_counts,
                "loiter_sample_count": len(loiter_samples),
                "status_telemetry": status_stats,
                "sim_realtime_factor": round(rtf, 3),
                "flight_sim_duration_s": round(sim_t_now - (t_arm_sim or 0.0), 2),
                "wall_duration_s": round(wall_end - wall_phase_start, 2),
                "c_wing_immersion": c_wing_immersion if group == "C" else None,
                "c_swirl_factor": c_swirl_factor if group == "C" else None,
            }
            print(
                f"  [RESULT Group {group}{tag_str}] PASS={overall_pass} "
                f"(flight={flight_pass}, propwash={propwash_pass}, "
                f"voltage={voltage_pass}[val={voltage_value_pass}, link={voltage_link_pass}]) | "
                f"V_lo={metrics['liftoff_airspeed_mps']} m/s (pitch={metrics['liftoff_pitch_deg']} deg), "
                f"dist={metrics['takeoff_roll_distance_m']} m, t_40m={metrics['time_to_40m_s']} s | "
                f"LOITER alt={metrics['loiter_alt_mean_m']}±{metrics['loiter_alt_std_m']} m, "
                f"aspd={metrics['loiter_airspeed_mean_mps']} m/s, "
                f"roll={metrics['loiter_roll_mean_deg']}±{metrics['loiter_roll_std_deg']} deg, "
                f"pitch={metrics['loiter_pitch_mean_deg']}±{metrics['loiter_pitch_std_deg']} deg, "
                f"thr={metrics['loiter_throttle_mean_pct']}% | "
                f"batt(has={status_stats['battery_has_msg']}, rx={status_stats['battery_rx_count']}, "
                f"pre_V={status_stats['last_valid_pre_arm_V']}, loiter_V={status_stats['mean_loiter_battery_V']}) | "
                f"RTF={metrics['sim_realtime_factor']}"
            )
            return metrics

        finally:
            if batt_pub is not None:
                batt_pub.stop()
            if status_mon is not None:
                status_mon.stop()
            if mav is not None:
                try:
                    mav.close()
                except Exception:
                    pass
            _kill_proc(ap_proc)
            _kill_proc(gz_proc)


def main() -> int:
    parser = argparse.ArgumentParser(description="Automated ArduPlane SITL A/B/C & M2 comparison runner")
    parser.add_argument(
        "--groups",
        nargs="+",
        choices=list(VALID_GROUPS),
        default=["A"],
        help="Groups to execute serially (A, B, C, D100, D85)",
    )
    parser.add_argument("--timeout-s", type=float, default=180.0, help="Per-group wall timeout [s]")
    parser.add_argument("--loiter-settle-s", type=float, default=12.0, help="Sim settle time in LOITER [s]")
    parser.add_argument("--loiter-sample-s", type=float, default=15.0, help="Sim sampling window in LOITER [s]")
    parser.add_argument("--speedup", type=float, default=1.0, help="SITL speedup / Gazebo RTF")
    parser.add_argument("--c-wing-immersion", type=float, default=0.0, help="Group C wing_immersion override")
    parser.add_argument("--c-swirl-factor", type=float, default=0.0, help="Group C swirl_factor override")
    parser.add_argument(
        "--disconnect-propwash",
        action="store_true",
        help="Group C negative control: rewire propwash thrust_topic to /review_no_publisher/slipstream",
    )
    parser.add_argument(
        "--disable-voltage-pub",
        action="store_true",
        help="M2 negative control: disable BatteryVoltagePublisher for D100/D85",
    )
    parser.add_argument(
        "--voltage-gap-phase",
        choices=["none", "takeoff_climb", "loiter"],
        default="none",
        help="M2 negative control: stop BatteryVoltagePublisher during the chosen phase",
    )
    parser.add_argument("--extra-parm", type=Path, default=None, help="Optional extra .parm overlay")
    parser.add_argument("--json-out", type=Path, default=None, help="Optional JSON report path")
    args = parser.parse_args()

    report: Dict[str, Any] = {"groups": {}, "overall_pass": True}
    for g in args.groups:
        res = run_group_flight(
            group=g,
            timeout_s=args.timeout_s,
            loiter_settle_s=args.loiter_settle_s,
            loiter_sample_s=args.loiter_sample_s,
            c_wing_immersion=args.c_wing_immersion,
            c_swirl_factor=args.c_swirl_factor,
            disconnect_propwash=args.disconnect_propwash,
            disable_voltage_pub=args.disable_voltage_pub,
            voltage_gap_phase=args.voltage_gap_phase,
            speedup=args.speedup,
            extra_parm=args.extra_parm,
        )
        report["groups"][g] = res
        report["overall_pass"] = report["overall_pass"] and bool(res["pass"])

    def _json_default(obj: Any) -> Any:
        if isinstance(obj, np.bool_):
            return bool(obj)
        if isinstance(obj, np.integer):
            return int(obj)
        if isinstance(obj, np.floating):
            return float(obj)
        if isinstance(obj, np.ndarray):
            return obj.tolist()
        raise TypeError(f"Object of type {obj.__class__.__name__} is not JSON serializable")

    print(f"\n=== SITL Summary: {'PASS' if report['overall_pass'] else 'FAIL'} ===")
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2, default=_json_default), encoding="utf-8")
        print(f"Wrote JSON report to {args.json_out}")

    return 0 if report["overall_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
