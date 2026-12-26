#!/usr/bin/env python3
"""Static 0g wind-tunnel & ArduPlane SITL verification for vtail_advanced_with_ardupilot.

Modes:
  --mode static
      Runs isolated-partition 0g headless Gazebo Jetty checks on the exact
      `models/vtail_advanced_with_ardupilot/model.sdf` (NO SITL required):
        1. Composite Inertial & CG==cp Parity: verifies mass (~1.80 kg),
           |cg - cp| < 1e-4 m, and positive-definite inertia tensor via
           `aero_reference.load_composite_inertial_from_sdf`.
        2. Symmetric V-Tail (+0.20, +0.20 rad) at V=16 m/s: pure pitch UP
           (My > 0, |Mz| < 1e-5 N*m, |Mx| < 1e-5 N*m), exact match to
           `aero_reference`, plus native `/joint_state` alignment (< 1e-4 rad).
        3. Differential V-Tail (+0.20, -0.20 rad) at V=16 m/s: pure yaw RIGHT
           (Mz > 0, |dMy| < 1e-5 N*m, |Mx| < 1e-5 N*m), exact match to
           `aero_reference`.
        4. Static Propwash (V=0, throttle=0.70): blown V-tail (propwash_factor=0.55)
           produces strong symmetric pitch (My > 0, |Mz| < 1e-5) and differential
           yaw (Mz > 0, |dMy| < 1e-5) matching `aero_reference`, while unblown
           ailerons (propwash_factor=0.0) produce zero aerodynamic roll moment
           (|dMx| < 1e-5 N*m, |aero_Mx| < 1e-5 N*m).
        5. Longitudinal & Directional Static Stability: dMy/dalpha < 0 and
           dMz/dbeta > 0 at V=16 m/s, matching `aero_reference`.

  --mode sitl
      Launches `worlds/vtail_advanced_runway.sdf` + ArduPlane SITL (`--model JSON`)
      with `config/gazebo-vtail-advanced.parm`:
        EKF ready -> TAKEOFF -> climb to 40 m -> LOITER (15 s) -> CRUISE (10 s)
        -> FBWA pitch-up + yaw-right response & recovery.
      Evaluates 3-way verdict separation (`observability_pass`,
      `control_input_pass`, `flight_performance_pass`, `all_pass`) via
      `PhaseObservabilityTracker`, checking cadence (`max_gap_s <= 0.50 s`,
      edge gaps `<= 1.0 s`), `nose_prop` and all 4 surface freshness,
      synchronized `alpha_deg`/`beta_deg` telemetry, and zero surface saturation.

Usage:
  python3 tests/aero/run_vtail_advanced_test.py --mode static --json-out /tmp/p5_vtail_static.json
  python3 tests/aero/run_vtail_advanced_test.py --mode sitl --json-out /tmp/p5_vtail_sitl.json
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
import subprocess
import sys
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import aero_reference as ar  # noqa: E402
import gz_env  # noqa: E402
from sitl_bench_utils import (  # noqa: E402
    PhaseObservabilityTracker,
    all_finite as _all_finite,
    gz_pub_double as _gz_pub_double,
    gz_step as _gz_step,
    kill_proc as _kill_proc,
    set_or_add as _set_or_add,
    surface_by_name as _surface_by_name,
    wait_for_tcp_port as _wait_for_tcp_port,
    wait_for_topics as _wait_for_topics,
)

MODEL_SDF = REPO_ROOT / "models" / "vtail_advanced_with_ardupilot" / "model.sdf"
WORLD_SDF = REPO_ROOT / "worlds" / "vtail_advanced_runway.sdf"
VTAIL_PARM = REPO_ROOT / "config" / "gazebo-vtail-advanced.parm"

STATUS_TOPIC = "/model/vtail_advanced/aero_propwash/status"
CMD_AIL_LEFT_TOPIC = "/vtail_advanced/cmd_aileron_left"
CMD_AIL_RIGHT_TOPIC = "/vtail_advanced/cmd_aileron_right"
CMD_VTAIL_LEFT_TOPIC = "/vtail_advanced/cmd_vtail_left"
CMD_VTAIL_RIGHT_TOPIC = "/vtail_advanced/cmd_vtail_right"
CMD_THROTTLE_TOPIC = "/vtail_advanced/cmd_throttle"

STATIC_WORLD_NAME = "vtail_static_bench"
MODEL_NAME = "vtail_advanced_with_ardupilot"
JOINT_STATE_TOPIC = f"/world/{STATIC_WORLD_NAME}/model/{MODEL_NAME}/joint_state"
DT = 0.001

CTRL_JOINTS = (
    "aileron_left_joint",
    "aileron_right_joint",
    "vtail_left_joint",
    "vtail_right_joint",
)
VTAIL_JOINTS = ("vtail_left_joint", "vtail_right_joint")
EXPECTED_PROPELLERS = ("nose_prop",)
ACTIVE_SITL_PHASES = (
    "takeoff_climb",
    "loiter",
    "cruise",
    "fbwa_pitch",
    "fbwa_yaw",
    "fbwa_recover",
)
STATUS_RATE_HZ = 20.0
SURFACE_SAT_THRESHOLD_RAD = 0.44
MAX_SAT_DURATION_S = 0.50

HOME_LAT = -35.363262
HOME_LON = 149.165237
HOME_ALT = 584.0
HOME_HDG = 0.0


# ---------------------------------------------------------------------------
# Gazebo stream subscribers (shared low-level helpers live in sitl_bench_utils)
# ---------------------------------------------------------------------------

class StatusStream:
    """Thread-safe JSON status subscriber synced by `sim_step`."""

    def __init__(self, gz_bin: str, env: Dict[str, str], topic: str) -> None:
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._by_step: Dict[int, Dict[str, Any]] = {}
        self._max_step: int = 0
        self._latest: Optional[Dict[str, Any]] = None
        self.proc = subprocess.Popen(
            [gz_bin, "topic", "-e", "--json-output", "-t", topic],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self) -> None:
        assert self.proc.stdout is not None
        for line in self.proc.stdout:
            line = line.strip()
            if not line or not line.startswith("{"):
                continue
            try:
                outer = json.loads(line)
                raw = outer.get("data", "")
                if not raw:
                    continue
                inner = json.loads(raw)
                step = int(inner.get("sim_step", 0))
            except Exception:
                continue
            with self._cond:
                self._by_step[step] = inner
                self._latest = inner
                if step > self._max_step:
                    self._max_step = step
                self._cond.notify_all()

    def wait_for_step(self, target_step: int, timeout_s: float = 10.0) -> Dict[str, Any]:
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while self._max_step < target_step:
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    raise TimeoutError(
                        f"Timed out waiting for status sim_step>={target_step} "
                        f"(max_step={self._max_step})"
                    )
                self._cond.wait(timeout=rem)
            if target_step in self._by_step:
                return copy.deepcopy(self._by_step[target_step])
            assert self._latest is not None
            return copy.deepcopy(self._latest)

    def close(self) -> None:
        _kill_proc(self.proc)
        self._thread.join(timeout=1.5)


class JointStateStream:
    """Thread-safe subscriber for native Gazebo `/joint_state` (`gz.msgs.Model`)."""

    def __init__(self, gz_bin: str, env: Dict[str, str], topic: str) -> None:
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._positions: Dict[str, float] = {}
        self._msg_count: int = 0
        self.proc = subprocess.Popen(
            [gz_bin, "topic", "-e", "--json-output", "-t", topic],
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self) -> None:
        assert self.proc.stdout is not None
        for line in self.proc.stdout:
            line = line.strip()
            if not line or not line.startswith("{"):
                continue
            try:
                msg = json.loads(line)
                joints = msg.get("joint", [])
                parsed: Dict[str, float] = {}
                for j in joints:
                    name = str(j.get("name", ""))
                    if not name:
                        continue
                    axis1 = j.get("axis1")
                    if isinstance(axis1, dict):
                        parsed[name] = float(axis1.get("position", 0.0))
                    elif "position" in j:
                        pos = j["position"]
                        parsed[name] = float(pos[0] if isinstance(pos, list) else pos)
                    else:
                        parsed[name] = 0.0
                if not parsed:
                    continue
            except Exception:
                continue
            with self._cond:
                self._positions.update(parsed)
                self._msg_count += 1
                self._cond.notify_all()

    def count(self) -> int:
        with self._lock:
            return self._msg_count

    def wait_for_update(self, prev_count: int, timeout_s: float = 5.0) -> Dict[str, float]:
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while self._msg_count <= prev_count:
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    raise TimeoutError(
                        f"Timed out waiting for /joint_state update (count={self._msg_count})"
                    )
                self._cond.wait(timeout=rem)
            return dict(self._positions)

    def close(self) -> None:
        _kill_proc(self.proc)
        self._thread.join(timeout=1.5)


# ---------------------------------------------------------------------------
# Static 0g wind-tunnel bench (NO SITL)
# ---------------------------------------------------------------------------

def _build_static_bench_sdf(v_inf: float, alpha_deg: float, beta_deg: float = 0.0) -> str:
    tree = ET.parse(str(MODEL_SDF))
    root = tree.getroot()
    model_el = root.find("model")
    if model_el is None:
        raise RuntimeError(f"No <model> element found in {MODEL_SDF}")
    model_copy = copy.deepcopy(model_el)

    # Strip ArduPilotPlugin (no SITL in static bench) and publish every step
    for plugin in list(model_copy.findall("plugin")):
        fname = plugin.attrib.get("filename", "")
        if fname == "ArduPilotPlugin":
            model_copy.remove(plugin)
        elif fname == "AdvancedLiftDragPropwashPlugin":
            _set_or_add(plugin, "status_rate_hz", "0.0")

    # Lock base_link to world for 0g wind-tunnel testing while keeping all 4 control
    # surface revolute joints free for JointPositionReset & /joint_state verification.
    lock_joint = ET.SubElement(model_copy, "joint", {"name": "world_lock", "type": "fixed"})
    ET.SubElement(lock_joint, "parent").text = "world"
    ET.SubElement(lock_joint, "child").text = "base_link"

    model_xml = ET.tostring(model_copy, encoding="unicode")
    wx, wy, wz = ar.wind_from_airspeed_alpha_beta(v_inf, alpha_deg, beta_deg)

    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{STATIC_WORLD_NAME}">
    <physics name="1ms" type="ignore">
      <max_step_size>{DT}</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <gravity>0 0 0</gravity>
    <wind>
      <linear_velocity>{wx:.12g} {wy:.12g} {wz:.12g}</linear_velocity>
    </wind>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    {model_xml}
  </world>
</sdf>
"""


class StaticBenchSession:
    """Context-managed 0g fixed wind-tunnel session on an isolated GZ_PARTITION."""

    def __init__(
        self,
        gz_bin: str,
        base_env: Dict[str, str],
        v_inf: float,
        alpha_deg: float = 0.0,
        beta_deg: float = 0.0,
        watch_joint_state: bool = False,
    ) -> None:
        self.gz_bin = gz_bin
        self.v_inf = v_inf
        self.alpha_deg = alpha_deg
        self.beta_deg = beta_deg
        self.watch_joint_state = watch_joint_state
        self.partition = f"vtail-static-{os.getpid()}-{uuid.uuid4().hex[:8]}"
        self.env = dict(base_env)
        self.env["GZ_PARTITION"] = self.partition
        res_prefix = f"{REPO_ROOT / 'models'}:{REPO_ROOT / 'worlds'}"
        existing_res = self.env.get("GZ_SIM_RESOURCE_PATH", "").strip()
        self.env["GZ_SIM_RESOURCE_PATH"] = (
            f"{res_prefix}:{existing_res}" if existing_res else res_prefix
        )
        self._tmpdir: Optional[tempfile.TemporaryDirectory] = None
        self._sim_proc: Optional[subprocess.Popen] = None
        self._stream: Optional[StatusStream] = None
        self._js_stream: Optional[JointStateStream] = None
        self._step_count: int = 0

    def __enter__(self) -> "StaticBenchSession":
        self._tmpdir = tempfile.TemporaryDirectory(prefix="ap_vtail_static_")
        tmp = Path(self._tmpdir.name)
        sdf_path = tmp / "vtail_static.sdf"
        sdf_path.write_text(
            _build_static_bench_sdf(self.v_inf, self.alpha_deg, self.beta_deg),
            encoding="utf-8",
        )
        gz_env.run_check_sdf(
            sdf_path,
            gz_bin=self.gz_bin,
            base_env=self.env,
            extra_resource_dirs=[REPO_ROOT / "models", REPO_ROOT / "worlds"],
        )

        sim_log = tmp / "sim.log"
        with open(sim_log, "w", encoding="utf-8") as f_log:
            self._sim_proc = subprocess.Popen(
                [self.gz_bin, "sim", "-s", str(sdf_path)],
                env=self.env,
                stdout=f_log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )

        t0 = time.monotonic()
        while True:
            if self._sim_proc.poll() is not None:
                raise RuntimeError(
                    f"Gazebo exited early ({self._sim_proc.returncode}). Log:\n"
                    f"{sim_log.read_text(errors='replace')[-2000:]}"
                )
            try:
                _gz_step(self.gz_bin, self.env, STATIC_WORLD_NAME, 1)
                self._step_count += 1
                break
            except Exception:
                if time.monotonic() - t0 > 15.0:
                    raise
                time.sleep(0.15)

        req_topics = [STATUS_TOPIC]
        if self.watch_joint_state:
            req_topics.append(JOINT_STATE_TOPIC)
        _wait_for_topics(self.gz_bin, self.env, req_topics, timeout_s=12.0)

        self._stream = StatusStream(self.gz_bin, self.env, STATUS_TOPIC)
        if self.watch_joint_state:
            self._js_stream = JointStateStream(self.gz_bin, self.env, JOINT_STATE_TOPIC)

        time.sleep(0.4)
        _gz_step(self.gz_bin, self.env, STATIC_WORLD_NAME, 1)
        st_init = self._stream.wait_for_step(1, timeout_s=10.0)
        self._step_count = int(st_init["sim_step"])
        return self

    def _publish_all(
        self,
        ail_left_rad: float,
        ail_right_rad: float,
        vtail_left_rad: float,
        vtail_right_rad: float,
        throttle: Optional[float],
        repeats: int = 2,
    ) -> None:
        _gz_pub_double(self.gz_bin, self.env, CMD_AIL_LEFT_TOPIC, ail_left_rad, repeats=repeats)
        _gz_pub_double(self.gz_bin, self.env, CMD_AIL_RIGHT_TOPIC, ail_right_rad, repeats=repeats)
        _gz_pub_double(self.gz_bin, self.env, CMD_VTAIL_LEFT_TOPIC, vtail_left_rad, repeats=repeats)
        _gz_pub_double(self.gz_bin, self.env, CMD_VTAIL_RIGHT_TOPIC, vtail_right_rad, repeats=repeats)
        if throttle is not None:
            _gz_pub_double(self.gz_bin, self.env, CMD_THROTTLE_TOPIC, throttle, repeats=repeats)

    def command_and_settle(
        self,
        ail_left_rad: float = 0.0,
        ail_right_rad: float = 0.0,
        vtail_left_rad: float = 0.0,
        vtail_right_rad: float = 0.0,
        throttle: Optional[float] = 0.0,
        settle_steps: int = 450,
        chunk_steps: int = 200,
    ) -> Tuple[Dict[str, Any], Dict[str, float]]:
        """Publish surface & throttle commands and step in <=200 ms chunks so
        500 ms cmd_timeout is never triggered during static settling."""
        assert self._stream is not None
        remaining = settle_steps
        target_step = self._step_count + settle_steps

        while remaining > 0:
            step_n = min(chunk_steps, remaining)
            self._publish_all(
                ail_left_rad,
                ail_right_rad,
                vtail_left_rad,
                vtail_right_rad,
                throttle,
                repeats=2,
            )
            time.sleep(0.03)
            _gz_step(self.gz_bin, self.env, STATIC_WORLD_NAME, step_n)
            remaining -= step_n

        st = self._stream.wait_for_step(target_step, timeout_s=10.0)
        self._step_count = int(st["sim_step"])

        js_pos: Dict[str, float] = {}
        if self._js_stream is not None:
            prev_js = self._js_stream.count()
            _gz_step(self.gz_bin, self.env, STATIC_WORLD_NAME, 1)
            st = self._stream.wait_for_step(self._step_count + 1, timeout_s=10.0)
            self._step_count = int(st["sim_step"])
            js_pos = self._js_stream.wait_for_update(prev_js, timeout_s=5.0)
        return st, js_pos

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._js_stream is not None:
            self._js_stream.close()
        if self._stream is not None:
            self._stream.close()
        _kill_proc(self._sim_proc)
        if self._tmpdir is not None:
            self._tmpdir.cleanup()


def _eval_aero_ref_from_status(
    params: ar.AeroParams,
    inertial: ar.InertialParams,
    st: Dict[str, Any],
    v_inf: float,
    alpha_deg: float = 0.0,
    beta_deg: float = 0.0,
) -> ar.AeroResult:
    """Evaluate exact analytical `aero_reference.compute_aero` using the live
    settled joint angles and propulsion wrench reported in Gazebo status."""
    joint_pos = {
        str(cs["name"]): float(cs["actual_rad"])
        for cs in st.get("control_surfaces", [])
        if isinstance(cs, dict) and cs.get("name")
    }
    prop_thrusts = {
        str(p["name"]): float(p.get("effective_thrust_N", 0.0))
        for p in st.get("propellers", [])
        if isinstance(p, dict) and p.get("name")
    }
    prop_f = np.asarray(st.get("propulsion_force_frd", [0.0, 0.0, 0.0]), dtype=float)
    prop_t = np.asarray(st.get("propulsion_torque_frd", [0.0, 0.0, 0.0]), dtype=float)
    state = ar.AeroState(
        wind_world=ar.wind_from_airspeed_alpha_beta(v_inf, alpha_deg, beta_deg),
        joint_positions=joint_pos,
        prop_thrusts=prop_thrusts,
        extra_wrench_cp_frd=(prop_f, prop_t),
    )
    return ar.compute_aero(params, inertial, state, enable_extensions=True)


def _steady_propulsion_ref(
    params: ar.AeroParams,
    throttle: float,
    v_inf: float,
    alpha_deg: float = 0.0,
    beta_deg: float = 0.0,
) -> ar.PropulsionOutput:
    """Advance `aero_reference.step_propulsion` to steady state for nose_prop."""
    prop = params.propellers[0]
    R_frd_from_link = ar.frd_rotation_from_link(params.forward, params.upward)
    wind_w = ar.wind_from_airspeed_alpha_beta(v_inf, alpha_deg, beta_deg)
    v_disk_frd = R_frd_from_link @ (-wind_w)
    axis_frd = R_frd_from_link @ prop.axis
    disk_pos_frd = R_frd_from_link @ prop.position
    cp_frd = R_frd_from_link @ params.cp
    pstate = ar.PropulsionState()
    out = ar.PropulsionOutput()
    for step_idx in range(1, 1501):
        out = ar.step_propulsion(
            cfg=prop.propulsion_config,
            state=pstate,
            cmd_throttle=throttle,
            has_new_cmd=True,
            battery_voltage=params.nominal_voltage,
            rho=params.air_density,
            v_disk_frd=v_disk_frd,
            axis_frd=axis_frd,
            disk_pos_frd=disk_pos_frd,
            cp_frd=cp_frd,
            sim_time_s=step_idx * DT,
            dt_s=DT,
        )
    return out


def run_static_checks() -> Dict[str, Any]:
    gz_bin = gz_env.resolve_gz_bin()
    plugin_path, base_env = gz_env.resolve_plugin_env(
        gz_env.DEFAULT_PROPWASH_PLUGIN, required=True
    )

    # Validate production model and world SDFs first.
    gz_env.run_check_sdf(
        MODEL_SDF,
        gz_bin=gz_bin,
        base_env=base_env,
        extra_resource_dirs=[REPO_ROOT / "models", REPO_ROOT / "worlds"],
    )
    gz_env.run_check_sdf(
        WORLD_SDF,
        gz_bin=gz_bin,
        base_env=base_env,
        extra_resource_dirs=[REPO_ROOT / "models", REPO_ROOT / "worlds"],
    )

    aero_params = ar.load_aero_params_from_sdf(MODEL_SDF)
    inertial = ar.load_composite_inertial_from_sdf(MODEL_SDF)

    checks: Dict[str, Dict[str, Any]] = {}

    # ------------------------------------------------------------------
    # Check 1: Composite Inertial & CG==cp Parity
    # ------------------------------------------------------------------
    cg_norm = float(np.linalg.norm(inertial.cg_flu))
    cg_cp_err = float(np.linalg.norm(inertial.cg_flu - aero_params.cp))
    eigvals = np.linalg.eigvalsh(inertial.inertia_frd)
    pass_1 = (
        abs(inertial.mass - 1.80) < 1e-3
        and cg_norm < 1e-4
        and cg_cp_err < 1e-4
        and bool(np.all(eigvals > 0.0))
    )
    checks["1_composite_inertial_and_cg_cp_parity"] = {
        "pass": pass_1,
        "composite_mass_kg": round(inertial.mass, 6),
        "cg_flu_m": [round(float(x), 8) for x in inertial.cg_flu],
        "cp_flu_m": [round(float(x), 8) for x in aero_params.cp],
        "cg_norm_m": round(cg_norm, 9),
        "cg_cp_offset_m": round(cg_cp_err, 9),
        "inertia_frd_diag_kgm2": [round(float(x), 6) for x in np.diag(inertial.inertia_frd)],
        "inertia_min_eigenvalue": round(float(np.min(eigvals)), 6),
    }

    # ------------------------------------------------------------------
    # Check 2 & Check 3: Symmetric & Differential V-Tail at V=16 m/s (alpha=0)
    # ------------------------------------------------------------------
    with StaticBenchSession(
        gz_bin, base_env, v_inf=16.0, alpha_deg=0.0, beta_deg=0.0, watch_joint_state=True
    ) as bench:
        st_0, _ = bench.command_and_settle(
            ail_left_rad=0.0, ail_right_rad=0.0,
            vtail_left_rad=0.0, vtail_right_rad=0.0,
            throttle=0.0, settle_steps=100,
        )
        f_0 = np.asarray(st_0["total_force_frd"], dtype=float)
        m_0 = np.asarray(st_0["total_torque_frd"], dtype=float)

        # Check 2: Symmetric V-tail (+0.20, +0.20 rad) -> pure pitch UP
        st_sym, js_sym = bench.command_and_settle(
            ail_left_rad=0.0, ail_right_rad=0.0,
            vtail_left_rad=0.20, vtail_right_rad=0.20,
            throttle=0.0, settle_steps=450,
        )
        f_sym = np.asarray(st_sym["total_force_frd"], dtype=float)
        m_sym = np.asarray(st_sym["total_torque_frd"], dtype=float)
        ref_sym = _eval_aero_ref_from_status(aero_params, inertial, st_sym, 16.0, 0.0, 0.0)

        # Check 3: Differential V-tail (+0.20, -0.20 rad) -> pure yaw RIGHT
        st_diff, js_diff = bench.command_and_settle(
            ail_left_rad=0.0, ail_right_rad=0.0,
            vtail_left_rad=0.20, vtail_right_rad=-0.20,
            throttle=0.0, settle_steps=500,
        )
        f_diff = np.asarray(st_diff["total_force_frd"], dtype=float)
        m_diff = np.asarray(st_diff["total_torque_frd"], dtype=float)
        ref_diff = _eval_aero_ref_from_status(aero_params, inertial, st_diff, 16.0, 0.0, 0.0)

    sym_f_err = float(np.max(np.abs(f_sym - ref_sym.force_frd)))
    sym_m_err = float(np.max(np.abs(m_sym - ref_sym.torque_cg_frd)))
    vtl_sym_act = float(_surface_by_name(st_sym, "vtail_left_joint")["actual_rad"])
    vtr_sym_act = float(_surface_by_name(st_sym, "vtail_right_joint")["actual_rad"])
    vtl_sym_js = float(js_sym.get("vtail_left_joint", float("nan")))
    vtr_sym_js = float(js_sym.get("vtail_right_joint", float("nan")))
    sym_js_err = max(abs(vtl_sym_act - vtl_sym_js), abs(vtr_sym_act - vtr_sym_js))

    pass_2 = (
        _all_finite(st_sym)
        and float(m_sym[1]) > 0.0
        and float(m_sym[1] - m_0[1]) > 1.0
        and abs(float(m_sym[0])) < 1e-5
        and abs(float(m_sym[2])) < 1e-5
        and abs(float(f_sym[1])) < 1e-5
        and sym_f_err < 1e-3
        and sym_m_err < 1e-3
        and abs(vtl_sym_act - 0.20) < 1e-3
        and abs(vtr_sym_act - 0.20) < 1e-3
        and sym_js_err < 1e-4
    )
    checks["2_symmetric_vtail_pitch_16mps"] = {
        "pass": pass_2,
        "v_inf_mps": 16.0,
        "cmd_rad": {"vtail_left_joint": 0.20, "vtail_right_joint": 0.20},
        "actual_rad": {
            "vtail_left_joint": round(vtl_sym_act, 6),
            "vtail_right_joint": round(vtr_sym_act, 6),
        },
        "joint_state_max_err_rad": round(sym_js_err, 8),
        "sim_torque_frd_Nm": [round(float(x), 6) for x in m_sym],
        "ref_torque_frd_Nm": [round(float(x), 6) for x in ref_sym.torque_cg_frd],
        "dMy_from_neutral_Nm": round(float(m_sym[1] - m_0[1]), 6),
        "max_force_err_N": round(sym_f_err, 6),
        "max_torque_err_Nm": round(sym_m_err, 6),
    }

    diff_f_err = float(np.max(np.abs(f_diff - ref_diff.force_frd)))
    diff_m_err = float(np.max(np.abs(m_diff - ref_diff.torque_cg_frd)))
    dmy_diff = float(m_diff[1] - m_0[1])
    vtl_diff_act = float(_surface_by_name(st_diff, "vtail_left_joint")["actual_rad"])
    vtr_diff_act = float(_surface_by_name(st_diff, "vtail_right_joint")["actual_rad"])
    vtl_diff_js = float(js_diff.get("vtail_left_joint", float("nan")))
    vtr_diff_js = float(js_diff.get("vtail_right_joint", float("nan")))
    diff_js_err = max(abs(vtl_diff_act - vtl_diff_js), abs(vtr_diff_act - vtr_diff_js))

    pass_3 = (
        _all_finite(st_diff)
        and float(m_diff[2]) > 1.0
        and abs(dmy_diff) < 1e-5
        and abs(float(m_diff[0])) < 1e-5
        and float(f_diff[1]) < 0.0
        and diff_f_err < 1e-3
        and diff_m_err < 1e-3
        and abs(vtl_diff_act - 0.20) < 1e-3
        and abs(vtr_diff_act - (-0.20)) < 1e-3
        and diff_js_err < 1e-4
    )
    checks["3_differential_vtail_yaw_16mps"] = {
        "pass": pass_3,
        "v_inf_mps": 16.0,
        "cmd_rad": {"vtail_left_joint": 0.20, "vtail_right_joint": -0.20},
        "actual_rad": {
            "vtail_left_joint": round(vtl_diff_act, 6),
            "vtail_right_joint": round(vtr_diff_act, 6),
        },
        "joint_state_max_err_rad": round(diff_js_err, 8),
        "sim_force_frd_N": [round(float(x), 6) for x in f_diff],
        "ref_force_frd_N": [round(float(x), 6) for x in ref_diff.force_frd],
        "sim_torque_frd_Nm": [round(float(x), 6) for x in m_diff],
        "ref_torque_frd_Nm": [round(float(x), 6) for x in ref_diff.torque_cg_frd],
        "neutral_My_Nm": round(float(m_0[1]), 6),
        "dMy_from_neutral_Nm": round(dmy_diff, 8),
        "max_force_err_N": round(diff_f_err, 6),
        "max_torque_err_Nm": round(diff_m_err, 6),
    }

    # ------------------------------------------------------------------
    # Check 4: Static Propwash (V=0, throttle=0.70)
    #   - Blown V-tail symmetric (+0.20, +0.20) -> strong My > 0, |Mz| < 1e-5
    #   - Blown V-tail differential (+0.20, -0.20) -> strong Mz > 0, |dMy| < 1e-5
    #   - Unblown ailerons (+0.25, -0.25) -> zero roll moment (|dMx| < 1e-5)
    # ------------------------------------------------------------------
    prop_ref_70 = _steady_propulsion_ref(aero_params, throttle=0.70, v_inf=0.0)
    with StaticBenchSession(gz_bin, base_env, v_inf=0.0, alpha_deg=0.0, beta_deg=0.0) as bench:
        st_pw0, _ = bench.command_and_settle(
            ail_left_rad=0.0, ail_right_rad=0.0,
            vtail_left_rad=0.0, vtail_right_rad=0.0,
            throttle=0.70, settle_steps=800,
        )
        m_pw0 = np.asarray(st_pw0["total_torque_frd"], dtype=float)
        t_pw0 = float(st_pw0["propellers"][0]["effective_thrust_N"])

        st_pw_sym, _ = bench.command_and_settle(
            ail_left_rad=0.0, ail_right_rad=0.0,
            vtail_left_rad=0.20, vtail_right_rad=0.20,
            throttle=0.70, settle_steps=450,
        )
        m_pw_sym = np.asarray(st_pw_sym["total_torque_frd"], dtype=float)
        ref_pw_sym = _eval_aero_ref_from_status(aero_params, inertial, st_pw_sym, 0.0, 0.0, 0.0)

        st_pw_diff, _ = bench.command_and_settle(
            ail_left_rad=0.0, ail_right_rad=0.0,
            vtail_left_rad=0.20, vtail_right_rad=-0.20,
            throttle=0.70, settle_steps=450,
        )
        m_pw_diff = np.asarray(st_pw_diff["total_torque_frd"], dtype=float)
        ref_pw_diff = _eval_aero_ref_from_status(aero_params, inertial, st_pw_diff, 0.0, 0.0, 0.0)

        st_pw_ail, _ = bench.command_and_settle(
            ail_left_rad=0.25, ail_right_rad=-0.25,
            vtail_left_rad=0.0, vtail_right_rad=0.0,
            throttle=0.70, settle_steps=450,
        )
        m_pw_ail = np.asarray(st_pw_ail["total_torque_frd"], dtype=float)
        aero_m_pw_ail = (
            np.asarray(st_pw_ail["aero_base_torque_frd"], dtype=float)
            + np.asarray(st_pw_ail["ctrl_slip_torque_frd"], dtype=float)
            + np.asarray(st_pw_ail["wing_slip_torque_frd"], dtype=float)
        )
        ref_pw_ail = _eval_aero_ref_from_status(aero_params, inertial, st_pw_ail, 0.0, 0.0, 0.0)

    pw_sym_err = float(np.max(np.abs(m_pw_sym - ref_pw_sym.torque_cg_frd)))
    pw_diff_err = float(np.max(np.abs(m_pw_diff - ref_pw_diff.torque_cg_frd)))
    pw_ail_err = float(np.max(np.abs(m_pw_ail - ref_pw_ail.torque_cg_frd)))
    dmy_pw_sym = float(m_pw_sym[1] - m_pw0[1])
    dmy_pw_diff = float(m_pw_diff[1] - m_pw0[1])
    dmx_pw_ail = float(m_pw_ail[0] - m_pw0[0])
    thrust_err_n = abs(t_pw0 - prop_ref_70.effective_thrust)

    pass_4 = (
        _all_finite(st_pw_sym)
        and _all_finite(st_pw_diff)
        and _all_finite(st_pw_ail)
        and thrust_err_n < 0.05
        and float(m_pw_sym[1]) > 1.0
        and dmy_pw_sym > 1.0
        and abs(float(m_pw_sym[2])) < 1e-5
        and float(m_pw_diff[2]) > 1.0
        and abs(dmy_pw_diff) < 1e-5
        and abs(dmx_pw_ail) < 1e-5
        and abs(float(aero_m_pw_ail[0])) < 1e-5
        and pw_sym_err < 1e-3
        and pw_diff_err < 1e-3
        and pw_ail_err < 1e-3
    )
    checks["4_static_propwash_v0_thr0p70"] = {
        "pass": pass_4,
        "throttle": 0.70,
        "sim_thrust_N": round(t_pw0, 5),
        "ref_steady_thrust_N": round(prop_ref_70.effective_thrust, 5),
        "symmetric_vtail": {
            "My_Nm": round(float(m_pw_sym[1]), 6),
            "dMy_from_neutral_Nm": round(dmy_pw_sym, 6),
            "Mz_Nm": round(float(m_pw_sym[2]), 8),
            "ref_My_Nm": round(float(ref_pw_sym.torque_cg_frd[1]), 6),
            "max_torque_err_Nm": round(pw_sym_err, 6),
        },
        "differential_vtail": {
            "Mz_Nm": round(float(m_pw_diff[2]), 6),
            "dMy_from_neutral_Nm": round(dmy_pw_diff, 8),
            "ref_Mz_Nm": round(float(ref_pw_diff.torque_cg_frd[2]), 6),
            "max_torque_err_Nm": round(pw_diff_err, 6),
        },
        "unblown_ailerons": {
            "dMx_total_Nm": round(dmx_pw_ail, 8),
            "aero_Mx_Nm": round(float(aero_m_pw_ail[0]), 8),
            "max_torque_err_Nm": round(pw_ail_err, 6),
        },
    }

    # ------------------------------------------------------------------
    # Check 5: Longitudinal (dMy/dalpha < 0) & Directional (dMz/dbeta > 0) Stability
    # ------------------------------------------------------------------
    alpha_pts: Dict[str, float] = {}
    alpha_ref_pts: Dict[str, float] = {}
    for label, a_deg in (("a_0deg", 0.0), ("a_1deg", 1.0), ("a_2deg", 2.0)):
        with StaticBenchSession(gz_bin, base_env, v_inf=16.0, alpha_deg=a_deg, beta_deg=0.0) as bench:
            st_a, _ = bench.command_and_settle(throttle=0.0, settle_steps=50)
        ref_a = _eval_aero_ref_from_status(aero_params, inertial, st_a, 16.0, a_deg, 0.0)
        alpha_pts[label] = float(st_a["total_torque_frd"][1])
        alpha_ref_pts[label] = float(ref_a.torque_cg_frd[1])

    dalpha_rad = math.radians(2.0)
    dmy_da_sim = (alpha_pts["a_2deg"] - alpha_pts["a_0deg"]) / dalpha_rad
    dmy_da_ref = (alpha_ref_pts["a_2deg"] - alpha_ref_pts["a_0deg"]) / dalpha_rad
    alpha_slope_err_pct = abs(dmy_da_sim - dmy_da_ref) / abs(dmy_da_ref) * 100.0

    beta_pts: Dict[str, float] = {}
    beta_ref_pts: Dict[str, float] = {}
    beta_fy_pos: float = 0.0
    beta_mx_pos: float = 0.0
    for label, b_deg in (("b_m4deg", -4.0), ("b_0deg", 0.0), ("b_p4deg", 4.0)):
        with StaticBenchSession(gz_bin, base_env, v_inf=16.0, alpha_deg=0.0, beta_deg=b_deg) as bench:
            st_b, _ = bench.command_and_settle(throttle=0.0, settle_steps=50)
        ref_b = _eval_aero_ref_from_status(aero_params, inertial, st_b, 16.0, 0.0, b_deg)
        beta_pts[label] = float(st_b["total_torque_frd"][2])
        beta_ref_pts[label] = float(ref_b.torque_cg_frd[2])
        if b_deg > 0.0:
            beta_fy_pos = float(st_b["total_force_frd"][1])
            beta_mx_pos = float(st_b["total_torque_frd"][0])

    dbeta_rad = math.radians(8.0)
    dmz_db_sim = (beta_pts["b_p4deg"] - beta_pts["b_m4deg"]) / dbeta_rad
    dmz_db_ref = (beta_ref_pts["b_p4deg"] - beta_ref_pts["b_m4deg"]) / dbeta_rad
    beta_slope_err_pct = abs(dmz_db_sim - dmz_db_ref) / abs(dmz_db_ref) * 100.0

    pass_5 = (
        alpha_pts["a_2deg"] < alpha_pts["a_1deg"] < alpha_pts["a_0deg"]
        and dmy_da_sim < 0.0
        and alpha_slope_err_pct < 1.0
        and abs(alpha_pts["a_1deg"]) < 0.05
        and beta_pts["b_p4deg"] > beta_pts["b_0deg"] > beta_pts["b_m4deg"]
        and dmz_db_sim > 0.0
        and beta_slope_err_pct < 1.0
        and beta_fy_pos < 0.0
        and beta_mx_pos < 0.0
    )
    checks["5_longitudinal_and_directional_stability"] = {
        "pass": pass_5,
        "v_inf_mps": 16.0,
        "longitudinal": {
            "My_0deg_Nm": round(alpha_pts["a_0deg"], 6),
            "My_1deg_Nm": round(alpha_pts["a_1deg"], 6),
            "My_2deg_Nm": round(alpha_pts["a_2deg"], 6),
            "dMy_dalpha_sim_Nm_per_rad": round(dmy_da_sim, 6),
            "dMy_dalpha_ref_Nm_per_rad": round(dmy_da_ref, 6),
            "slope_rel_err_pct": round(alpha_slope_err_pct, 6),
        },
        "directional": {
            "Mz_m4deg_Nm": round(beta_pts["b_m4deg"], 6),
            "Mz_0deg_Nm": round(beta_pts["b_0deg"], 6),
            "Mz_p4deg_Nm": round(beta_pts["b_p4deg"], 6),
            "dMz_dbeta_sim_Nm_per_rad": round(dmz_db_sim, 6),
            "dMz_dbeta_ref_Nm_per_rad": round(dmz_db_ref, 6),
            "slope_rel_err_pct": round(beta_slope_err_pct, 6),
            "Fy_p4deg_N": round(beta_fy_pos, 6),
            "Mx_p4deg_Nm": round(beta_mx_pos, 6),
        },
    }

    all_pass = all(c["pass"] for c in checks.values())
    return {
        "mode": "static",
        "model_sdf": str(MODEL_SDF),
        "world_sdf": str(WORLD_SDF),
        "gz_bin": gz_bin,
        "plugin_path": str(plugin_path),
        "all_pass": all_pass,
        "checks": checks,
    }


# ---------------------------------------------------------------------------
# SITL closed-loop flight verification
# ---------------------------------------------------------------------------

def _send_rc_override(
    mav: Any,
    ch1: int = 1500,
    ch2: int = 1500,
    ch3: int = 1500,
    ch4: int = 1500,
) -> None:
    mav.mav.rc_channels_override_send(
        mav.target_system,
        mav.target_component,
        ch1, ch2, ch3, ch4,
        0, 0, 0, 0,
    )


def _wrap_deg_diff(target_deg: float, start_deg: float) -> float:
    return ((target_deg - start_deg + 180.0) % 360.0) - 180.0


class VTailSitlStatusMonitor:
    """Monitors `<status_topic>` across ArduPlane SITL phases with
    `PhaseObservabilityTracker`, surface saturation tracking, V-tail symmetric
    & differential deflection decomposition, and synchronized alpha/beta capture."""

    def __init__(self, gz_bin: str, env: Dict[str, str], topic: str = STATUS_TOPIC) -> None:
        self._gz_bin = gz_bin
        self._env = env
        self._topic = topic
        self._proc: Optional[subprocess.Popen] = None
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._phase: str = "pre_arm"
        self._obs = PhaseObservabilityTracker(
            expected_propellers=EXPECTED_PROPELLERS,
            expected_surfaces=CTRL_JOINTS,
            initial_phase="pre_arm",
        )

        self.status_msg_count: int = 0
        self.last_status_sim_time_s: float = 0.0
        self.prop_rx_count: int = 0
        self.max_effective_thrust_N: float = 0.0
        self.phase_thrust: Dict[str, List[float]] = {}
        self.phase_aero: Dict[str, Dict[str, List[float]]] = {}
        self.phase_vtail_sum: Dict[str, List[float]] = {}
        self.phase_vtail_diff: Dict[str, List[float]] = {}
        self.loiter_status_samples: List[Dict[str, Any]] = []

        self.surfaces: Dict[str, Dict[str, Any]] = {
            name: {
                "rx_count": 0,
                "max_abs_cmd_rad": 0.0,
                "max_abs_actual_rad": 0.0,
                "min_actual_rad": 0.0,
                "max_actual_rad": 0.0,
                "sat_start_sim_s": None,
                "max_sat_duration_s": 0.0,
            }
            for name in CTRL_JOINTS
        }

    def start(self) -> None:
        self._proc = subprocess.Popen(
            [self._gz_bin, "topic", "-e", "--json-output", "-t", self._topic],
            env=self._env,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def set_phase(self, phase_name: str, mav_sim_t: Optional[float] = None) -> None:
        with self._lock:
            self._phase = phase_name
            self._obs.set_phase(phase_name, mav_sim_t=mav_sim_t)

    def close_phase(self, mav_sim_t: Optional[float] = None) -> None:
        with self._lock:
            self._obs.close_phase(mav_sim_t=mav_sim_t)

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
                with self._lock:
                    self._obs.record_parse_error(self._phase)
                continue

            with self._lock:
                self.status_msg_count += 1
                ph = self._phase
                obs_frame = self._obs.record_frame(ph, st)
                sim_t = obs_frame.sim_time_s
                if sim_t is not None:
                    self.last_status_sim_time_s = sim_t

                for p in st.get("propellers", []):
                    if not isinstance(p, dict):
                        continue
                    rx = p.get("rx_count", 0)
                    if isinstance(rx, int) and not isinstance(rx, bool) and rx > self.prop_rx_count:
                        self.prop_rx_count = rx

                if obs_frame.prop_valid and obs_frame.prop_thrust_sum_N is not None:
                    t_sum = obs_frame.prop_thrust_sum_N
                    self.max_effective_thrust_N = max(self.max_effective_thrust_N, t_sum)
                    self.phase_thrust.setdefault(ph, []).append(t_sum)

                pa = self.phase_aero.setdefault(ph, {"alpha_deg": [], "beta_deg": []})
                if obs_frame.alpha_rad is not None:
                    pa["alpha_deg"].append(math.degrees(obs_frame.alpha_rad))
                if obs_frame.beta_rad is not None:
                    pa["beta_deg"].append(math.degrees(obs_frame.beta_rad))

                vtl_act: Optional[float] = None
                vtr_act: Optional[float] = None
                for cs in st.get("control_surfaces", []):
                    if not isinstance(cs, dict):
                        continue
                    cname = str(cs.get("name", ""))
                    if cname not in self.surfaces:
                        continue
                    rec = self.surfaces[cname]
                    rx = cs.get("rx_count", 0)
                    if isinstance(rx, int) and not isinstance(rx, bool) and rx > rec["rx_count"]:
                        rec["rx_count"] = rx
                    cmd_raw = cs.get("cmd_rad")
                    act_raw = cs.get("actual_rad")
                    if isinstance(cmd_raw, (int, float)) and not isinstance(cmd_raw, bool) and math.isfinite(float(cmd_raw)):
                        rec["max_abs_cmd_rad"] = max(rec["max_abs_cmd_rad"], abs(float(cmd_raw)))
                    if isinstance(act_raw, (int, float)) and not isinstance(act_raw, bool) and math.isfinite(float(act_raw)):
                        act = float(act_raw)
                        rec["max_abs_actual_rad"] = max(rec["max_abs_actual_rad"], abs(act))
                        rec["min_actual_rad"] = min(rec["min_actual_rad"], act)
                        rec["max_actual_rad"] = max(rec["max_actual_rad"], act)

                        if cname == "vtail_left_joint":
                            vtl_act = act
                        elif cname == "vtail_right_joint":
                            vtr_act = act

                        if sim_t is not None and ph in ACTIVE_SITL_PHASES:
                            if abs(act) >= SURFACE_SAT_THRESHOLD_RAD:
                                if rec["sat_start_sim_s"] is None:
                                    rec["sat_start_sim_s"] = sim_t
                                else:
                                    rec["max_sat_duration_s"] = max(
                                        rec["max_sat_duration_s"],
                                        sim_t - float(rec["sat_start_sim_s"]),
                                    )
                            else:
                                rec["sat_start_sim_s"] = None

                if vtl_act is not None and vtr_act is not None:
                    # Symmetric component (pitch UP > 0) and differential component (yaw RIGHT > 0)
                    self.phase_vtail_sum.setdefault(ph, []).append(0.5 * (vtl_act + vtr_act))
                    self.phase_vtail_diff.setdefault(ph, []).append(0.5 * (vtl_act - vtr_act))

                if ph == "loiter" and sim_t is not None:
                    self.loiter_status_samples.append({
                        "sim_time_s": sim_t,
                        "alpha_deg": (
                            math.degrees(obs_frame.alpha_rad)
                            if obs_frame.alpha_rad is not None
                            else None
                        ),
                        "beta_deg": (
                            math.degrees(obs_frame.beta_rad)
                            if obs_frame.beta_rad is not None
                            else None
                        ),
                        "vtail_left_rad": vtl_act,
                        "vtail_right_rad": vtr_act,
                        "vtail_diff_rad": (
                            0.5 * (vtl_act - vtr_act)
                            if (vtl_act is not None and vtr_act is not None)
                            else None
                        ),
                    })

    def stop(self) -> Dict[str, Any]:
        _kill_proc(self._proc)
        if self._thread is not None:
            self._thread.join(timeout=1.5)
        with self._lock:
            obs_eval = self._obs.evaluate(
                ACTIVE_SITL_PHASES,
                status_rate_hz=STATUS_RATE_HZ,
                max_gap_limit_s=0.50,
                max_edge_gap_s=1.0,
                min_frames=5,
                max_cmd_age_s=1.0,
            )
            surf_summary = {
                k: {
                    "rx_count": v["rx_count"],
                    "max_abs_cmd_rad": round(v["max_abs_cmd_rad"], 5),
                    "max_abs_actual_rad": round(v["max_abs_actual_rad"], 5),
                    "min_actual_rad": round(v["min_actual_rad"], 5),
                    "max_actual_rad": round(v["max_actual_rad"], 5),
                    "max_sat_duration_s": round(v["max_sat_duration_s"], 4),
                }
                for k, v in self.surfaces.items()
            }
            phase_aero_summary: Dict[str, Dict[str, Any]] = {}
            for ph in ACTIVE_SITL_PHASES:
                a_vals = self.phase_aero.get(ph, {}).get("alpha_deg", [])
                b_vals = self.phase_aero.get(ph, {}).get("beta_deg", [])
                s_vals = self.phase_vtail_sum.get(ph, [])
                d_vals = self.phase_vtail_diff.get(ph, [])
                t_vals = self.phase_thrust.get(ph, [])
                phase_aero_summary[ph] = {
                    "mean_alpha_deg": round(sum(a_vals) / len(a_vals), 3) if a_vals else None,
                    "peak_alpha_deg": round(max(a_vals), 3) if a_vals else None,
                    "mean_abs_beta_deg": (
                        round(sum(abs(x) for x in b_vals) / len(b_vals), 3) if b_vals else None
                    ),
                    "max_abs_beta_deg": (
                        round(max(abs(x) for x in b_vals), 3) if b_vals else None
                    ),
                    "mean_vtail_sym_rad": round(sum(s_vals) / len(s_vals), 5) if s_vals else None,
                    "max_vtail_sym_rad": round(max(s_vals), 5) if s_vals else None,
                    "mean_vtail_diff_rad": round(sum(d_vals) / len(d_vals), 5) if d_vals else None,
                    "max_abs_vtail_diff_rad": (
                        round(max(abs(x) for x in d_vals), 5) if d_vals else None
                    ),
                    "mean_thrust_N": round(sum(t_vals) / len(t_vals), 4) if t_vals else None,
                }
            return {
                "status_msg_count": self.status_msg_count,
                "last_status_sim_time_s": round(self.last_status_sim_time_s, 3),
                "prop_rx_count": self.prop_rx_count,
                "max_effective_thrust_N": round(self.max_effective_thrust_N, 4),
                "control_surfaces": surf_summary,
                "phase_aero": phase_aero_summary,
                "observability": obs_eval,
            }


def _compute_synchronized_loiter_metrics(
    loiter_status_samples: Sequence[Dict[str, Any]],
    loiter_mav_samples: Sequence[Dict[str, Any]],
    bank_threshold_deg: float = 20.0,
    max_sync_dt_s: float = 0.15,
) -> Dict[str, Any]:
    """Align same-timestamp Gazebo status frames (alpha, beta, V-tail diff)
    with MAVLink roll during LOITER."""
    if not loiter_status_samples or not loiter_mav_samples:
        return {
            "total_loiter_status_samples": len(loiter_status_samples),
            "synchronized_samples": 0,
            "banked_samples": 0,
            "banked_beta_samples": 0,
            "banked_beta_coverage": 0.0,
            "banked_mean_abs_beta_deg": None,
            "banked_max_abs_beta_deg": None,
            "banked_rms_beta_deg": None,
            "banked_mean_alpha_deg": None,
            "banked_max_abs_vtail_diff_rad": None,
        }

    gz_t0 = float(loiter_status_samples[0]["sim_time_s"])
    synced: List[Dict[str, Any]] = []
    mav_idx = 0
    n_mav = len(loiter_mav_samples)

    for s in loiter_status_samples:
        rel_t = float(s["sim_time_s"]) - gz_t0
        while (
            mav_idx + 1 < n_mav
            and abs(float(loiter_mav_samples[mav_idx + 1]["rel_t_s"]) - rel_t)
            <= abs(float(loiter_mav_samples[mav_idx]["rel_t_s"]) - rel_t)
        ):
            mav_idx += 1
        m = loiter_mav_samples[mav_idx]
        if abs(float(m["rel_t_s"]) - rel_t) <= max_sync_dt_s:
            synced.append({
                "roll_deg": float(m["roll_deg"]),
                "alpha_deg": s.get("alpha_deg"),
                "beta_deg": s.get("beta_deg"),
                "vtail_diff_rad": s.get("vtail_diff_rad"),
            })

    banked = [r for r in synced if abs(float(r["roll_deg"])) >= bank_threshold_deg]
    beta_vals = [
        float(r["beta_deg"])
        for r in banked
        if r["beta_deg"] is not None and math.isfinite(float(r["beta_deg"]))
    ]
    alpha_vals = [
        float(r["alpha_deg"])
        for r in banked
        if r["alpha_deg"] is not None and math.isfinite(float(r["alpha_deg"]))
    ]
    diff_vals = [
        float(r["vtail_diff_rad"])
        for r in banked
        if r["vtail_diff_rad"] is not None and math.isfinite(float(r["vtail_diff_rad"]))
    ]
    beta_cov = (len(beta_vals) / len(banked)) if banked else 0.0

    return {
        "total_loiter_status_samples": len(loiter_status_samples),
        "synchronized_samples": len(synced),
        "banked_samples": len(banked),
        "banked_beta_samples": len(beta_vals),
        "banked_beta_coverage": round(beta_cov, 4),
        "banked_mean_abs_beta_deg": (
            round(sum(abs(v) for v in beta_vals) / len(beta_vals), 3) if beta_vals else None
        ),
        "banked_max_abs_beta_deg": (
            round(max(abs(v) for v in beta_vals), 3) if beta_vals else None
        ),
        "banked_rms_beta_deg": (
            round(math.sqrt(sum(v * v for v in beta_vals) / len(beta_vals)), 3)
            if beta_vals
            else None
        ),
        "banked_mean_alpha_deg": (
            round(sum(alpha_vals) / len(alpha_vals), 3) if alpha_vals else None
        ),
        "banked_max_abs_vtail_diff_rad": (
            round(max(abs(v) for v in diff_vals), 5) if diff_vals else None
        ),
    }


def run_sitl_flight(
    timeout_s: float = 240.0,
    target_alt_m: float = 40.0,
    loiter_settle_s: float = 5.0,
    loiter_sample_s: float = 15.0,
    cruise_settle_s: float = 2.0,
    cruise_sample_s: float = 10.0,
    fbwa_pitch_s: float = 2.0,
    fbwa_yaw_s: float = 2.0,
    fbwa_recover_s: float = 3.0,
    speedup: float = 1.0,
) -> Dict[str, Any]:
    from pymavlink import mavutil

    gz_bin = gz_env.resolve_gz_bin()
    prop_plugin, env = gz_env.resolve_plugin_env(
        gz_env.DEFAULT_PROPWASH_PLUGIN, required=True
    )
    ap_plugin, env = gz_env.resolve_plugin_env(
        gz_env.DEFAULT_ARDUPILOT_PLUGIN, base_env=env, required=True
    )
    arduplane_bin = gz_env.resolve_arduplane_bin(env)
    if not arduplane_bin.is_file():
        raise FileNotFoundError(f"ArduPlane SITL binary not found at {arduplane_bin}")

    ap_root = Path(
        env.get("ARDUPILOT_HOME", str(REPO_ROOT.parent / "ardupilot"))
    )
    plane_parm = ap_root / "Tools" / "autotest" / "models" / "plane.parm"
    if not plane_parm.is_file():
        raise FileNotFoundError(f"Base plane.parm not found at {plane_parm}")

    gz_env.run_check_sdf(
        MODEL_SDF,
        gz_bin=gz_bin,
        base_env=env,
        extra_resource_dirs=[REPO_ROOT / "models", REPO_ROOT / "worlds"],
    )
    gz_env.run_check_sdf(
        WORLD_SDF,
        gz_bin=gz_bin,
        base_env=env,
        extra_resource_dirs=[REPO_ROOT / "models", REPO_ROOT / "worlds"],
    )

    partition = f"sitl-vtail-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    env["GZ_PARTITION"] = partition
    res_prefix = f"{REPO_ROOT / 'models'}:{REPO_ROOT / 'worlds'}"
    existing_res = env.get("GZ_SIM_RESOURCE_PATH", "").strip()
    env["GZ_SIM_RESOURCE_PATH"] = (
        f"{res_prefix}:{existing_res}" if existing_res else res_prefix
    )

    with tempfile.TemporaryDirectory(prefix="ap_sitl_vtail_") as tmpdir:
        tmp = Path(tmpdir)
        sitl_workdir = tmp / "sitl_work"
        sitl_workdir.mkdir(parents=True, exist_ok=True)

        world_to_run = WORLD_SDF
        if abs(speedup - 1.0) > 1e-6:
            wtree = ET.parse(str(WORLD_SDF))
            phys = wtree.getroot().find("./world/physics")
            if phys is not None:
                rtf_el = phys.find("real_time_factor")
                if rtf_el is not None:
                    rtf_el.text = f"{speedup:g}"
            world_to_run = tmp / "vtail_advanced_runway_speedup.sdf"
            wtree.write(str(world_to_run), encoding="utf-8", xml_declaration=True)
            gz_env.run_check_sdf(
                world_to_run,
                gz_bin=gz_bin,
                base_env=env,
                extra_resource_dirs=[REPO_ROOT / "models", REPO_ROOT / "worlds"],
            )

        gz_log = tmp / "gazebo.log"
        ap_log = tmp / "arduplane.log"
        gz_proc = None
        ap_proc = None
        mav = None
        status_mon = VTailSitlStatusMonitor(gz_bin, env, STATUS_TOPIC)

        try:
            with open(gz_log, "w", encoding="utf-8") as f_gz, open(
                ap_log, "w", encoding="utf-8"
            ) as f_ap:
                gz_proc = subprocess.Popen(
                    [gz_bin, "sim", "-s", "-r", str(world_to_run)],
                    env=env,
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

                status_mon.start()

                ap_cmd = [
                    str(arduplane_bin),
                    "--model", "JSON",
                    "--speedup", f"{speedup:g}",
                    "--defaults", f"{plane_parm},{VTAIL_PARM}",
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

            mav.mav.request_data_stream_send(
                mav.target_system,
                mav.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                20,
                1,
            )
            for msg_id, interval_us in (
                (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 50_000),
                (mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 50_000),
                (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 50_000),
                (mavutil.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 50_000),
                (mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 200_000),
                (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 200_000),
            ):
                mav.mav.command_long_send(
                    mav.target_system,
                    mav.target_component,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    msg_id,
                    interval_us,
                    0, 0, 0, 0, 0,
                )

            mode_map = mav.mode_mapping()
            takeoff_mode_id = mode_map["TAKEOFF"]
            loiter_mode_id = mode_map["LOITER"]
            cruise_mode_id = mode_map["CRUISE"]
            fbwa_mode_id = mode_map["FBWA"]
            prearm_bit = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
            ekf_req_mask = 0x01 | 0x02 | 0x04 | 0x10

            wall_start = time.monotonic()
            sim_t0: Optional[float] = None
            sim_t_now = 0.0
            phase = "WAIT_EKF"
            last_cmd_wall = 0.0
            last_rc_wall = 0.0

            armed = False
            custom_mode = -1
            ekf_flags = 0
            prearm_healthy = False

            rel_alt_m = 0.0
            airspeed_mps = 0.0
            throttle_pct = 0.0
            roll_deg = 0.0
            pitch_deg = 0.0
            yaw_deg = 0.0
            yawspeed_dps = 0.0

            t_arm_sim: Optional[float] = None
            reached_target_alt_s: Optional[float] = None
            loiter_start_sim = 0.0
            loiter_sample_start = 0.0
            cruise_sample_start = 0.0
            fbwa_pitch_start = 0.0
            fbwa_mid_recover_start = 0.0
            fbwa_yaw_start = 0.0
            fbwa_recover_start = 0.0

            fbwa_pitch_entry_deg = 0.0
            fbwa_pitch_entry_alt_m = 0.0
            fbwa_yaw_entry_deg = 0.0

            loiter_samples: List[Dict[str, float]] = []
            cruise_samples: List[Dict[str, float]] = []
            fbwa_pitch_samples: List[Dict[str, float]] = []
            fbwa_yaw_samples: List[Dict[str, float]] = []
            fbwa_recover_samples: List[Dict[str, float]] = []
            max_alt_m = 0.0
            last_dbg_sim = -10.0

            while True:
                wall_elapsed = time.monotonic() - wall_start
                if wall_elapsed > timeout_s:
                    break
                if gz_proc.poll() is not None or ap_proc.poll() is not None:
                    break

                msg = mav.recv_match(blocking=True, timeout=0.05)
                if msg is not None:
                    mtype = msg.get_type()
                    if hasattr(msg, "time_boot_ms"):
                        t_s = float(msg.time_boot_ms) * 1e-3
                        if sim_t0 is None:
                            sim_t0 = t_s
                        sim_t_now = t_s - sim_t0

                    if mtype == "HEARTBEAT":
                        armed = bool(
                            msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                        )
                        custom_mode = int(msg.custom_mode)
                    elif mtype == "EKF_STATUS_REPORT":
                        ekf_flags = int(msg.flags)
                    elif mtype == "SYS_STATUS":
                        prearm_healthy = bool(msg.onboard_control_sensors_health & prearm_bit)
                    elif mtype == "GLOBAL_POSITION_INT":
                        rel_alt_m = float(msg.relative_alt) * 1e-3
                        max_alt_m = max(max_alt_m, rel_alt_m)
                    elif mtype == "VFR_HUD":
                        airspeed_mps = float(msg.airspeed)
                        throttle_pct = float(msg.throttle)
                    elif mtype == "ATTITUDE":
                        roll_deg = math.degrees(float(msg.roll))
                        pitch_deg = math.degrees(float(msg.pitch))
                        yaw_deg = math.degrees(float(msg.yaw))
                        yawspeed_dps = math.degrees(float(msg.yawspeed))

                now_wall = time.monotonic()
                if phase == "WAIT_EKF":
                    if (ekf_flags & ekf_req_mask) == ekf_req_mask and prearm_healthy:
                        phase = "SET_TAKEOFF"
                        last_cmd_wall = 0.0
                elif phase == "SET_TAKEOFF":
                    if custom_mode == takeoff_mode_id:
                        phase = "ARM"
                        last_cmd_wall = 0.0
                    elif now_wall - last_cmd_wall > 1.0:
                        mav.mav.set_mode_send(
                            mav.target_system,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            takeoff_mode_id,
                        )
                        last_cmd_wall = now_wall
                elif phase == "ARM":
                    if armed:
                        t_arm_sim = sim_t_now
                        status_mon.set_phase("takeoff_climb", mav_sim_t=sim_t_now)
                        phase = "CLIMB"
                    elif now_wall - last_cmd_wall > 1.0:
                        mav.mav.command_long_send(
                            mav.target_system,
                            mav.target_component,
                            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                            0,
                            1, 0, 0, 0, 0, 0, 0,
                        )
                        last_cmd_wall = now_wall
                elif phase == "CLIMB":
                    if sim_t_now - last_dbg_sim >= 2.0:
                        last_dbg_sim = sim_t_now
                        print(
                            f"  [vtail CLIMB t={sim_t_now:.1f}s] alt={rel_alt_m:.2f}m "
                            f"aspd={airspeed_mps:.2f}m/s pitch={pitch_deg:+.1f}deg "
                            f"roll={roll_deg:+.1f}deg thr={throttle_pct:.0f}%",
                            file=sys.stderr,
                            flush=True,
                        )
                    if rel_alt_m >= target_alt_m:
                        reached_target_alt_s = (
                            sim_t_now - t_arm_sim if t_arm_sim is not None else sim_t_now
                        )
                        phase = "SWITCH_LOITER"
                        last_cmd_wall = 0.0
                elif phase == "SWITCH_LOITER":
                    if custom_mode == loiter_mode_id:
                        status_mon.set_phase("loiter", mav_sim_t=sim_t_now)
                        loiter_start_sim = sim_t_now
                        loiter_sample_start = sim_t_now + loiter_settle_s
                        phase = "LOITER_SETTLE"
                    elif now_wall - last_cmd_wall > 1.0:
                        mav.mav.set_mode_send(
                            mav.target_system,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            loiter_mode_id,
                        )
                        last_cmd_wall = now_wall
                elif phase == "LOITER_SETTLE":
                    if sim_t_now >= loiter_sample_start:
                        phase = "LOITER_SAMPLE"
                elif phase == "LOITER_SAMPLE":
                    if msg is not None and msg.get_type() == "VFR_HUD":
                        loiter_samples.append({
                            "sim_t_s": sim_t_now,
                            "rel_t_s": sim_t_now - loiter_start_sim,
                            "rel_alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "throttle_pct": throttle_pct,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                        })
                    if sim_t_now >= loiter_sample_start + loiter_sample_s:
                        phase = "SWITCH_CRUISE"
                        last_cmd_wall = 0.0
                        last_rc_wall = 0.0
                elif phase == "SWITCH_CRUISE":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1500, ch4=1500)
                        last_rc_wall = now_wall
                    if custom_mode == cruise_mode_id:
                        status_mon.set_phase("cruise", mav_sim_t=sim_t_now)
                        cruise_sample_start = sim_t_now + cruise_settle_s
                        phase = "CRUISE_SETTLE"
                    elif now_wall - last_cmd_wall > 1.0:
                        mav.mav.set_mode_send(
                            mav.target_system,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            cruise_mode_id,
                        )
                        last_cmd_wall = now_wall
                elif phase == "CRUISE_SETTLE":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1500, ch4=1500)
                        last_rc_wall = now_wall
                    if sim_t_now >= cruise_sample_start:
                        phase = "CRUISE_SAMPLE"
                elif phase == "CRUISE_SAMPLE":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1500, ch4=1500)
                        last_rc_wall = now_wall
                    if msg is not None and msg.get_type() == "VFR_HUD":
                        cruise_samples.append({
                            "sim_t_s": sim_t_now,
                            "rel_alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "throttle_pct": throttle_pct,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                        })
                    if sim_t_now >= cruise_sample_start + cruise_sample_s:
                        phase = "SWITCH_FBWA"
                        last_cmd_wall = 0.0
                        last_rc_wall = 0.0
                elif phase == "SWITCH_FBWA":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1550, ch4=1500)
                        last_rc_wall = now_wall
                    if custom_mode == fbwa_mode_id:
                        status_mon.set_phase("fbwa_pitch", mav_sim_t=sim_t_now)
                        fbwa_pitch_start = sim_t_now
                        fbwa_pitch_entry_deg = pitch_deg
                        fbwa_pitch_entry_alt_m = rel_alt_m
                        _send_rc_override(mav, ch1=1500, ch2=1750, ch3=1650, ch4=1500)
                        last_rc_wall = now_wall
                        phase = "FBWA_PITCH"
                    elif now_wall - last_cmd_wall > 1.0:
                        mav.mav.set_mode_send(
                            mav.target_system,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            fbwa_mode_id,
                        )
                        last_cmd_wall = now_wall
                elif phase == "FBWA_PITCH":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1750, ch3=1650, ch4=1500)
                        last_rc_wall = now_wall
                    if msg is not None and msg.get_type() == "VFR_HUD":
                        fbwa_pitch_samples.append({
                            "sim_t_s": sim_t_now,
                            "rel_alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "throttle_pct": throttle_pct,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                        })
                    if sim_t_now >= fbwa_pitch_start + fbwa_pitch_s:
                        fbwa_mid_recover_start = sim_t_now
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1550, ch4=1500)
                        last_rc_wall = now_wall
                        phase = "FBWA_MID_LEVEL"
                elif phase == "FBWA_MID_LEVEL":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1550, ch4=1500)
                        last_rc_wall = now_wall
                    if sim_t_now >= fbwa_mid_recover_start + 2.0:
                        status_mon.set_phase("fbwa_yaw", mav_sim_t=sim_t_now)
                        fbwa_yaw_start = sim_t_now
                        fbwa_yaw_entry_deg = yaw_deg
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1600, ch4=1750)
                        last_rc_wall = now_wall
                        phase = "FBWA_YAW"
                elif phase == "FBWA_YAW":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1600, ch4=1750)
                        last_rc_wall = now_wall
                    if msg is not None and msg.get_type() == "VFR_HUD":
                        fbwa_yaw_samples.append({
                            "sim_t_s": sim_t_now,
                            "rel_alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "throttle_pct": throttle_pct,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                            "yaw_deg": yaw_deg,
                            "yawspeed_dps": yawspeed_dps,
                        })
                    if sim_t_now >= fbwa_yaw_start + fbwa_yaw_s:
                        status_mon.set_phase("fbwa_recover", mav_sim_t=sim_t_now)
                        fbwa_recover_start = sim_t_now
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1550, ch4=1500)
                        last_rc_wall = now_wall
                        phase = "FBWA_RECOVER"
                elif phase == "FBWA_RECOVER":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1550, ch4=1500)
                        last_rc_wall = now_wall
                    if msg is not None and msg.get_type() == "VFR_HUD":
                        fbwa_recover_samples.append({
                            "sim_t_s": sim_t_now,
                            "rel_alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "throttle_pct": throttle_pct,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                        })
                    if sim_t_now >= fbwa_recover_start + fbwa_recover_s:
                        status_mon.close_phase(mav_sim_t=sim_t_now)
                        _send_rc_override(mav, 0, 0, 0, 0)
                        phase = "DONE"
                        break

            status_summary = status_mon.stop()
        finally:
            if mav is not None:
                try:
                    mav.close()
                except Exception:
                    pass
            _kill_proc(ap_proc)
            _kill_proc(gz_proc)

    def _agg(samples: List[Dict[str, float]]) -> Dict[str, Any]:
        if not samples:
            return {
                "samples": 0,
                "mean_alt_m": 0.0,
                "min_alt_m": 0.0,
                "max_alt_m": 0.0,
                "mean_airspeed_mps": 0.0,
                "min_airspeed_mps": 0.0,
                "mean_throttle_pct": 0.0,
                "mean_pitch_deg": 0.0,
                "max_pitch_deg": 0.0,
                "max_abs_pitch_deg": 0.0,
                "mean_roll_deg": 0.0,
                "max_abs_roll_deg": 0.0,
            }
        n = len(samples)
        return {
            "samples": n,
            "mean_alt_m": round(sum(s["rel_alt_m"] for s in samples) / n, 3),
            "min_alt_m": round(min(s["rel_alt_m"] for s in samples), 3),
            "max_alt_m": round(max(s["rel_alt_m"] for s in samples), 3),
            "mean_airspeed_mps": round(sum(s["airspeed_mps"] for s in samples) / n, 3),
            "min_airspeed_mps": round(min(s["airspeed_mps"] for s in samples), 3),
            "mean_throttle_pct": round(sum(s["throttle_pct"] for s in samples) / n, 2),
            "mean_pitch_deg": round(sum(s["pitch_deg"] for s in samples) / n, 2),
            "max_pitch_deg": round(max(s["pitch_deg"] for s in samples), 2),
            "max_abs_pitch_deg": round(max(abs(s["pitch_deg"]) for s in samples), 2),
            "mean_roll_deg": round(sum(s["roll_deg"] for s in samples) / n, 2),
            "max_abs_roll_deg": round(max(abs(s["roll_deg"]) for s in samples), 2),
        }

    loiter_m = _agg(loiter_samples)
    cruise_m = _agg(cruise_samples)
    pitch_m = _agg(fbwa_pitch_samples)
    yaw_m = _agg(fbwa_yaw_samples)
    recover_m = _agg(fbwa_recover_samples)

    pitch_delta_deg = round(pitch_m["max_pitch_deg"] - fbwa_pitch_entry_deg, 2)
    pitch_alt_gain_m = round(pitch_m["max_alt_m"] - fbwa_pitch_entry_alt_m, 3)

    if fbwa_yaw_samples:
        yaw_heading_deltas = [
            _wrap_deg_diff(s["yaw_deg"], fbwa_yaw_entry_deg) for s in fbwa_yaw_samples
        ]
        yaw_max_right_deg = round(max(yaw_heading_deltas), 2)
        yaw_max_rate_dps = round(max(s["yawspeed_dps"] for s in fbwa_yaw_samples), 2)
    else:
        yaw_max_right_deg = 0.0
        yaw_max_rate_dps = 0.0

    recover_final_pitch = (
        round(fbwa_recover_samples[-1]["pitch_deg"], 2) if fbwa_recover_samples else 0.0
    )
    recover_final_roll = (
        round(fbwa_recover_samples[-1]["roll_deg"], 2) if fbwa_recover_samples else 0.0
    )

    sync_loiter = _compute_synchronized_loiter_metrics(
        status_mon.loiter_status_samples, loiter_samples, bank_threshold_deg=20.0
    )

    # ---- 1. Observability checks ----
    observability_checks = status_summary["observability"]
    observability_pass = bool(observability_checks["observability_pass"])

    # ---- 2. Control input checks (gated on observability) ----
    ctrl_failure_reasons: List[str] = []
    if not observability_pass:
        ctrl_failure_reasons.append("evidence_insufficient:observability_failed")

    surfs = status_summary["control_surfaces"]
    phase_aero = status_summary["phase_aero"]

    prop_active_pass = (
        observability_pass
        and status_summary["prop_rx_count"] > 0
        and status_summary["max_effective_thrust_N"] > 2.0
    )
    if not prop_active_pass and observability_pass:
        ctrl_failure_reasons.append("propulsion_inactive_or_low_thrust")

    surfaces_active_pass = observability_pass and all(
        surfs[name]["rx_count"] > 0 and surfs[name]["max_abs_actual_rad"] > 0.005
        for name in CTRL_JOINTS
    )
    if not surfaces_active_pass and observability_pass:
        ctrl_failure_reasons.append("surfaces_inactive")

    no_surface_saturation_pass = observability_pass and all(
        surfs[name]["max_sat_duration_s"] < MAX_SAT_DURATION_S
        for name in CTRL_JOINTS
    )
    if not no_surface_saturation_pass and observability_pass:
        ctrl_failure_reasons.append("surface_saturation_exceeded")

    cruise_vtail_sym = phase_aero["cruise"]["mean_vtail_sym_rad"]
    fbwa_pitch_vtail_sym = phase_aero["fbwa_pitch"]["max_vtail_sym_rad"]
    fbwa_pitch_vtail_diff = phase_aero["fbwa_pitch"]["max_abs_vtail_diff_rad"]
    fbwa_pitch_vtail_sym_delta = (
        round(fbwa_pitch_vtail_sym - cruise_vtail_sym, 5)
        if fbwa_pitch_vtail_sym is not None and cruise_vtail_sym is not None
        else None
    )
    fbwa_yaw_vtail_diff = phase_aero["fbwa_yaw"]["mean_vtail_diff_rad"]
    fbwa_yaw_vtail_sym = phase_aero["fbwa_yaw"]["mean_vtail_sym_rad"]
    vtail_mixing_pass = (
        observability_pass
        and fbwa_pitch_vtail_sym is not None
        and fbwa_pitch_vtail_sym_delta is not None
        and fbwa_pitch_vtail_diff is not None
        and fbwa_pitch_vtail_sym > 0.004
        and fbwa_pitch_vtail_sym_delta > 0.008
        and fbwa_pitch_vtail_diff < abs(fbwa_pitch_vtail_sym_delta)
        and fbwa_yaw_vtail_diff is not None
        and fbwa_yaw_vtail_sym is not None
        and fbwa_yaw_vtail_diff > 0.02
        and abs(fbwa_yaw_vtail_sym) < 0.25 * abs(fbwa_yaw_vtail_diff)
    )
    if not vtail_mixing_pass and observability_pass:
        ctrl_failure_reasons.append(
            f"vtail_mixing_polarity_failed(sym={fbwa_pitch_vtail_sym},"
            f"sym_delta={fbwa_pitch_vtail_sym_delta},diff={fbwa_yaw_vtail_diff})"
        )

    # ---- Banked sideslip observability gate (same strict standard as glider) ----
    loiter_beta_observed = (
        sync_loiter["banked_samples"] >= 10
        and sync_loiter["banked_beta_samples"] >= 10
        and sync_loiter["banked_beta_coverage"] >= 0.80
        and sync_loiter["banked_rms_beta_deg"] is not None
        and sync_loiter["banked_max_abs_beta_deg"] is not None
    )
    if not loiter_beta_observed:
        observability_pass = False
        observability_checks["observability_pass"] = False
        if "evidence_insufficient:missing_banked_sideslip" not in observability_checks["failure_reasons"]:
            observability_checks["failure_reasons"].append(
                "evidence_insufficient:missing_banked_sideslip"
            )

    control_input_pass = (
        observability_pass
        and prop_active_pass
        and surfaces_active_pass
        and no_surface_saturation_pass
        and vtail_mixing_pass
    )
    control_input_checks = {
        "control_input_pass": control_input_pass,
        "prop_active_pass": prop_active_pass,
        "surfaces_active_pass": surfaces_active_pass,
        "no_surface_saturation_pass": no_surface_saturation_pass,
        "vtail_mixing_pass": vtail_mixing_pass,
        "fbwa_pitch_vtail_sym_delta_rad": fbwa_pitch_vtail_sym_delta,
        "fbwa_yaw_vtail_diff_rad": fbwa_yaw_vtail_diff,
        "failure_reasons": ctrl_failure_reasons,
    }

    # ---- 3. Flight performance checks ----
    climb_pass = phase == "DONE" and reached_target_alt_s is not None
    loiter_beta_ok = (
        loiter_beta_observed
        and sync_loiter["banked_rms_beta_deg"] < 8.0
        and sync_loiter["banked_max_abs_beta_deg"] < 15.0
    )

    loiter_pass = (
        climb_pass
        and loiter_m["samples"] >= 20
        and abs(loiter_m["mean_alt_m"] - target_alt_m) < 12.0
        and loiter_m["min_alt_m"] > 15.0
        and 11.0 <= loiter_m["mean_airspeed_mps"] <= 23.0
        and loiter_m["min_airspeed_mps"] >= 9.0
        and loiter_m["max_abs_roll_deg"] > 10.0
        and loiter_m["max_abs_roll_deg"] < 55.0
        and loiter_beta_ok
    )
    cruise_pass = (
        cruise_m["samples"] >= 15
        and cruise_m["min_alt_m"] > 20.0
        and 11.0 <= cruise_m["mean_airspeed_mps"] <= 23.0
        and cruise_m["min_airspeed_mps"] >= 9.5
        and abs(cruise_m["mean_roll_deg"]) < 12.0
        and cruise_m["max_abs_roll_deg"] < 30.0
        and cruise_m["max_abs_pitch_deg"] < 18.0
    )
    fbwa_pitch_pass = (
        pitch_m["samples"] >= 5
        and pitch_m["max_pitch_deg"] >= 8.0
        and pitch_delta_deg >= 4.0
        and pitch_alt_gain_m > 0.0
        and pitch_m["min_airspeed_mps"] >= 9.0
        and pitch_m["min_alt_m"] > 20.0
    )
    fbwa_yaw_pass = (
        yaw_m["samples"] >= 5
        and yaw_max_rate_dps > 3.0
        and yaw_max_right_deg > 2.0
        and yaw_m["min_airspeed_mps"] >= 9.0
        and yaw_m["min_alt_m"] > 20.0
    )
    fbwa_recover_pass = (
        recover_m["samples"] >= 5
        and recover_m["min_airspeed_mps"] >= 9.5
        and recover_m["min_alt_m"] > 20.0
        and abs(recover_final_pitch) < 12.0
        and abs(recover_final_roll) < 20.0
    )

    flight_performance_pass = (
        climb_pass
        and loiter_pass
        and cruise_pass
        and fbwa_pitch_pass
        and fbwa_yaw_pass
        and fbwa_recover_pass
    )
    flight_performance_checks = {
        "flight_performance_pass": flight_performance_pass,
        "climb_pass": climb_pass,
        "loiter_pass": loiter_pass,
        "cruise_pass": cruise_pass,
        "fbwa_pitch_pass": fbwa_pitch_pass,
        "fbwa_yaw_pass": fbwa_yaw_pass,
        "fbwa_recover_pass": fbwa_recover_pass,
    }

    all_pass = observability_pass and control_input_pass and flight_performance_pass
    return {
        "mode": "sitl",
        "model_sdf": str(MODEL_SDF),
        "world_sdf": str(WORLD_SDF),
        "parm_file": str(VTAIL_PARM),
        "gz_bin": gz_bin,
        "propwash_plugin": str(prop_plugin),
        "ardupilot_plugin": str(ap_plugin),
        "arduplane_bin": str(arduplane_bin),
        "final_phase": phase,
        "reached_target_alt_s": (
            round(reached_target_alt_s, 3) if reached_target_alt_s is not None else None
        ),
        "max_alt_m": round(max_alt_m, 3),
        "loiter_metrics": {**loiter_m, "synchronized_banked_turn": sync_loiter},
        "cruise_metrics": cruise_m,
        "fbwa_pitch_metrics": {
            **pitch_m,
            "entry_pitch_deg": round(fbwa_pitch_entry_deg, 2),
            "pitch_delta_deg": pitch_delta_deg,
            "alt_gain_m": pitch_alt_gain_m,
        },
        "fbwa_yaw_metrics": {
            **yaw_m,
            "max_right_heading_delta_deg": yaw_max_right_deg,
            "max_yaw_rate_dps": yaw_max_rate_dps,
        },
        "fbwa_recover_metrics": {
            **recover_m,
            "final_pitch_deg": recover_final_pitch,
            "final_roll_deg": recover_final_roll,
        },
        "status_telemetry": status_summary,
        "observability_checks": observability_checks,
        "control_input_checks": control_input_checks,
        "flight_performance_checks": flight_performance_checks,
        "observability_pass": observability_pass,
        "control_input_pass": control_input_pass,
        "flight_performance_pass": flight_performance_pass,
        "all_pass": all_pass,
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Static 0g & SITL verification for vtail_advanced_with_ardupilot."
    )
    parser.add_argument(
        "--mode",
        choices=("static", "sitl"),
        default="static",
        help="Test mode: 'static' (0g headless Gazebo, no SITL) or 'sitl'.",
    )
    parser.add_argument(
        "--json-out",
        type=Path,
        default=None,
        help="Optional path to write structured JSON report.",
    )
    parser.add_argument("--timeout-s", type=float, default=240.0)
    parser.add_argument("--target-alt-m", type=float, default=40.0)
    parser.add_argument("--loiter-settle-s", type=float, default=5.0)
    parser.add_argument("--loiter-sample-s", type=float, default=15.0)
    parser.add_argument("--cruise-settle-s", type=float, default=2.0)
    parser.add_argument("--cruise-sample-s", type=float, default=10.0)
    parser.add_argument("--fbwa-pitch-s", type=float, default=2.0)
    parser.add_argument("--fbwa-yaw-s", type=float, default=2.0)
    parser.add_argument("--fbwa-recover-s", type=float, default=3.0)
    parser.add_argument("--speedup", type=float, default=1.0)
    args = parser.parse_args(argv)

    if args.mode == "static":
        report = run_static_checks()
    else:
        report = run_sitl_flight(
            timeout_s=args.timeout_s,
            target_alt_m=args.target_alt_m,
            loiter_settle_s=args.loiter_settle_s,
            loiter_sample_s=args.loiter_sample_s,
            cruise_settle_s=args.cruise_settle_s,
            cruise_sample_s=args.cruise_sample_s,
            fbwa_pitch_s=args.fbwa_pitch_s,
            fbwa_yaw_s=args.fbwa_yaw_s,
            fbwa_recover_s=args.fbwa_recover_s,
            speedup=args.speedup,
        )

    out_text = json.dumps(report, indent=2)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(out_text + "\n", encoding="utf-8")

    print(out_text)
    return 0 if report.get("all_pass", False) else 1


if __name__ == "__main__":
    raise SystemExit(main())
