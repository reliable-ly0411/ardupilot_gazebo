#!/usr/bin/env python3
"""Static 0g wind-tunnel & ArduPlane SITL verification for glider_advanced_with_ardupilot.

Modes:
  --mode static
      Runs isolated-partition 0g headless Gazebo Jetty checks on the exact
      `models/glider_advanced_with_ardupilot/model.sdf` (NO SITL required):
        1. High-AR Glide Polar (L/D): zero-thrust neutral L/D at V=12 m/s,
           alpha=1.35 deg (~20.8-21.1, <1% error vs analytical) and near-best-glide
           V=9 m/s, alpha=5.5 deg (L/D > 25).
        2. AoA-Dependent Adverse Yaw (Cen_ctrl_alpha): roll-right aileron
           (left=+0.25, right=-0.25 rad) at V=12 m/s for alpha=0 deg vs +10 deg:
           Mx > 0 at both and Mz(10 deg) < Mz(0 deg) - 0.1 N*m matching analytical.
        3. Control Surface Polarity + Native /joint_state Alignment: elevator
           -0.25 pitch-up (My > 0), rudder -0.25 yaw-right (Mz > 0), and all 4
           native /joint_state positions match actuator telemetry (< 1e-4 rad).
        4. Cruise-Trim Static Pitch Stability: alpha_trim +/- 1 deg at 12 m/s
           neutral -> dM_CG/dalpha < 0 and near-zero trim moment.
        5. Low-Speed High-AoA Pull-up: V=10 m/s, alpha=20 deg, elev in
           {0, -0.35, +0.35} -> D_total > 0 for all 3, dMy(-0.35) > 0,
           dMy(+0.35) < 0, and all telemetry fields finite.

  --mode sitl
      Launches `worlds/glider_advanced_runway.sdf` + ArduPlane SITL (`--model JSON`)
      with `config/gazebo-glider-advanced.parm`:
        EKF ready -> motor-assist TAKEOFF -> climb to 80 m -> CRUISE + PARAM_SET
        THR_MAX=0 (confirmed via PARAM_VALUE) -> 20 s straight unpowered glide
        (assert max_glide_thrust < 1e-3 N, 14 <= L/D <= 28, steady ~12 m/s) ->
        10 s LOITER gliding turn (verify coordinated rudder deflection and
        per-phase link health).

  --mode coord_ablation
      Runs paired serial unpowered glider SITL flights comparing default active
      turn coordination (`coord_on`, default `gazebo-glider-advanced.parm`) vs
      active rudder coordination disabled (`coord_off`, `KFF_RDDRMIX=0`,
      `YAW2SRV_DAMP=0`, `YAW2SRV_SLIP=0`, `YAW2SRV_INT=0`), asserting valid
      observability on both runs, strictly more active rudder with coordination
      ON, and strictly lower synchronized banked sideslip with coordination ON.

Usage:
  python3 tests/aero/run_glider_advanced_test.py --mode static --json-out /tmp/p5_glider_static.json
  python3 tests/aero/run_glider_advanced_test.py --mode sitl --json-out /tmp/p5_glider_sitl.json
  python3 tests/aero/run_glider_advanced_test.py --mode coord_ablation --json-out /tmp/p5_glider_coord_ablation.json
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

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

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

MODEL_SDF = REPO_ROOT / "models" / "glider_advanced_with_ardupilot" / "model.sdf"
WORLD_SDF = REPO_ROOT / "worlds" / "glider_advanced_runway.sdf"
GLIDER_PARM = REPO_ROOT / "config" / "gazebo-glider-advanced.parm"

STATUS_TOPIC = "/model/glider_advanced/aero_propwash/status"
CMD_AIL_LEFT_TOPIC = "/glider_advanced/cmd_aileron_left"
CMD_AIL_RIGHT_TOPIC = "/glider_advanced/cmd_aileron_right"
CMD_ELEVATOR_TOPIC = "/glider_advanced/cmd_elevator"
CMD_RUDDER_TOPIC = "/glider_advanced/cmd_rudder"
CMD_THROTTLE_TOPIC = "/glider_advanced/cmd_throttle"

STATIC_WORLD_NAME = "glider_static_bench"
MODEL_NAME = "glider_advanced_with_ardupilot"
JOINT_STATE_TOPIC = f"/world/{STATIC_WORLD_NAME}/model/{MODEL_NAME}/joint_state"
DT = 0.001

CTRL_JOINTS = (
    "aileron_left_joint",
    "aileron_right_joint",
    "elevator_joint",
    "rudder_joint",
)
EXPECTED_PROPELLERS = ("nose_folding_prop",)
ACTIVE_SITL_PHASES = ("CLIMB", "UNPOWERED_GLIDE", "LOITER_GLIDE")
STATUS_RATE_HZ = 20.0
MIN_BANKED_BETA_SAMPLES = 10
MIN_BANKED_BETA_COVERAGE = 0.80
COORD_QUERY_PARAMS = (
    "KFF_RDDRMIX",
    "YAW2SRV_RLL",
    "YAW2SRV_SLIP",
    "YAW2SRV_DAMP",
    "YAW2SRV_INT",
)
COORD_OFF_PARAM_OVERRIDES: Dict[str, float] = {
    "KFF_RDDRMIX": 0.0,
    "YAW2SRV_DAMP": 0.0,
    "YAW2SRV_SLIP": 0.0,
    "YAW2SRV_INT": 0.0,
}

# Analytical glider reference parameters (matching model.sdf)
AREA = 0.45
MAC = 0.168
AR = 16.0
SPAN = math.sqrt(AREA * AR)
EFF = 0.92
RHO = 1.2041
CL0 = 0.25
CD0 = 0.015
CEM0 = 0.0153
CLA = 5.4
CEMA = -0.65
ALPHA_STALL = 0.28
STALL_M = 15.0
CD_FP_K1 = -0.224
CD_FP_K2 = -0.115
CEM_FP = -0.25
AIL_POST_STALL_EFF = 0.30
AIL_LEFT_CEN_ALPHA = -0.35
AIL_RIGHT_CEN_ALPHA = 0.35

HOME_LAT = -35.363262
HOME_LON = 149.165237
HOME_ALT = 584.0
HOME_HDG = 0.0


# ---------------------------------------------------------------------------
# Analytical reference helpers (exact FixedWingAero full_envelope_mode formulas)
# ---------------------------------------------------------------------------

def _logistic_stable(x: float) -> float:
    if x >= 0.0:
        return 1.0 / (1.0 + math.exp(-x))
    ex = math.exp(x)
    return ex / (1.0 + ex)


def _stall_sigmoid(alpha_rad: float, alpha_stall: float = ALPHA_STALL, m_val: float = STALL_M) -> float:
    a = -m_val * (alpha_rad - alpha_stall)
    b = m_val * (alpha_rad + alpha_stall)
    return 1.0 - _logistic_stable(a) * _logistic_stable(b)


def _analytical_neutral_polar(alpha_deg: float) -> Dict[str, float]:
    """Exact FixedWingAero neutral-surface CL, CD, L/D, Cem for full_envelope_mode=true."""
    a_rad = math.radians(alpha_deg)
    sin_a = math.sin(a_rad)
    cos_a = math.cos(a_rad)
    sigma = _stall_sigmoid(abs(a_rad))
    sgn_a = 0.0 if abs(a_rad) < 1e-12 else math.copysign(1.0, a_rad)

    cl_pre = CL0 + CLA * sin_a
    cl_post = 2.0 * sgn_a * sin_a * sin_a * cos_a
    cl = (1.0 - sigma) * cl_pre + sigma * cl_post

    ar_term = max(AR, 1.0 / AR)
    cd_fp = 2.0 / (1.0 + math.exp(CD_FP_K1 + CD_FP_K2 * ar_term))
    cd_ind = (cl * cl) / (math.pi * AR * EFF)
    cd = (1.0 - sigma) * (CD0 + cd_ind) + sigma * abs(cd_fp * (0.5 - 0.5 * math.cos(2.0 * a_rad)))
    cd = max(0.0, cd)

    cem_pre = CEM0 + CEMA * sin_a
    cem_post = CEM_FP * math.sin(2.0 * a_rad)
    cem = (1.0 - sigma) * cem_pre + sigma * cem_post

    return {
        "CL": cl,
        "CD": cd,
        "L_over_D": cl / cd if cd > 0.0 else 0.0,
        "Cem": cem,
        "sigma": sigma,
    }


def _analytical_adverse_yaw_nm(
    v_inf: float,
    alpha_deg: float,
    ail_left_rad: float,
    ail_right_rad: float,
) -> float:
    """Exact FixedWingAero full_envelope_mode Mz from aileron Cen_ctrl_alpha."""
    a_rad = math.radians(alpha_deg)
    sigma = _stall_sigmoid(abs(a_rad))
    eta = (1.0 - sigma) + sigma * AIL_POST_STALL_EFF
    alpha_linear = math.sin(a_rad)
    dcen = eta * (
        (AIL_LEFT_CEN_ALPHA * alpha_linear) * ail_left_rad
        + (AIL_RIGHT_CEN_ALPHA * alpha_linear) * ail_right_rad
    )
    q = 0.5 * RHO * v_inf * v_inf
    return dcen * q * AREA * SPAN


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
                        # Proto3 JSON omits double fields equal to 0.0.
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


def _lift_drag_from_frd(force_frd: Sequence[float], alpha_deg: float) -> Tuple[float, float]:
    fx, _fy, fz = [float(x) for x in force_frd]
    a_rad = math.radians(alpha_deg)
    # stab_x = (cos a, 0, sin a), -stab_z = (sin a, 0, -cos a)
    d_total = -(fx * math.cos(a_rad) + fz * math.sin(a_rad))
    l_total = fx * math.sin(a_rad) - fz * math.cos(a_rad)
    return l_total, d_total


# ---------------------------------------------------------------------------
# Static 0g wind-tunnel bench (NO SITL)
# ---------------------------------------------------------------------------

def _wind_world_for_flu_zero_pose(v_inf: float, alpha_deg: float) -> Tuple[float, float, float]:
    """Compute world wind vector for FLU base_link at pose (0,0,0,0,0,0).

    For base_link (<forward>=1 0 0, <upward>=0 0 1):
      bx_world = (1, 0, 0), by_world = (0, -1, 0), bz_world = (0, 0, -1).
    Desired v_air_frd = (V cos a, 0, V sin a):
      v_air_world = (V cos a, 0, -V sin a).
    With body fixed at zero velocity (v_air_world = -wind_world):
      wind_world = (-V cos a, 0, +V sin a).
    """
    a_rad = math.radians(alpha_deg)
    return (-v_inf * math.cos(a_rad), 0.0, v_inf * math.sin(a_rad))


def _build_static_bench_sdf(v_inf: float, alpha_deg: float) -> str:
    tree = ET.parse(str(MODEL_SDF))
    root = tree.getroot()
    model_el = root.find("model")
    if model_el is None:
        raise RuntimeError(f"No <model> element found in {MODEL_SDF}")
    model_copy = copy.deepcopy(model_el)

    # Strip ArduPilotPlugin (no SITL in static bench) and set status_rate_hz=0.0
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
    wx, wy, wz = _wind_world_for_flu_zero_pose(v_inf, alpha_deg)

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
        alpha_deg: float,
        watch_joint_state: bool = False,
    ) -> None:
        self.gz_bin = gz_bin
        self.v_inf = v_inf
        self.alpha_deg = alpha_deg
        self.watch_joint_state = watch_joint_state
        self.partition = f"glider-static-{os.getpid()}-{uuid.uuid4().hex[:8]}"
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
        self._tmpdir = tempfile.TemporaryDirectory(prefix="ap_glider_static_")
        tmp = Path(self._tmpdir.name)
        sdf_path = tmp / "glider_static.sdf"
        sdf_path.write_text(
            _build_static_bench_sdf(self.v_inf, self.alpha_deg),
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

    def command_and_settle(
        self,
        ail_left_rad: float = 0.0,
        ail_right_rad: float = 0.0,
        elevator_rad: float = 0.0,
        rudder_rad: float = 0.0,
        throttle: Optional[float] = None,
        settle_steps: int = 450,
    ) -> Tuple[Dict[str, Any], Dict[str, float]]:
        assert self._stream is not None
        _gz_pub_double(self.gz_bin, self.env, CMD_AIL_LEFT_TOPIC, ail_left_rad)
        _gz_pub_double(self.gz_bin, self.env, CMD_AIL_RIGHT_TOPIC, ail_right_rad)
        _gz_pub_double(self.gz_bin, self.env, CMD_ELEVATOR_TOPIC, elevator_rad)
        _gz_pub_double(self.gz_bin, self.env, CMD_RUDDER_TOPIC, rudder_rad)
        if throttle is not None:
            _gz_pub_double(self.gz_bin, self.env, CMD_THROTTLE_TOPIC, throttle)
        time.sleep(0.05)

        prev_js = self._js_stream.count() if self._js_stream is not None else 0
        target_step = self._step_count + settle_steps
        _gz_step(self.gz_bin, self.env, STATIC_WORLD_NAME, settle_steps)
        st = self._stream.wait_for_step(target_step, timeout_s=10.0)
        self._step_count = int(st["sim_step"])

        js_pos: Dict[str, float] = {}
        if self._js_stream is not None:
            # Step 1 extra tick after actuator settles so JointStatePublisher
            # reflects the post-physics-step JointPositionReset value cleanly.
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

    checks: Dict[str, Dict[str, Any]] = {}

    # ------------------------------------------------------------------
    # Check 1: High-AR Glide Polar (L/D) at cruise (12 m/s, 1.35 deg)
    #          and near-best-glide (9 m/s, 5.5 deg) with zero thrust
    # ------------------------------------------------------------------
    with StaticBenchSession(gz_bin, base_env, v_inf=12.0, alpha_deg=1.35) as bench:
        st_cr, _ = bench.command_and_settle(throttle=0.0, settle_steps=50)
    l_cr, d_cr = _lift_drag_from_frd(st_cr["total_force_frd"], 1.35)
    ld_cr_sim = l_cr / d_cr
    ref_cr = _analytical_neutral_polar(1.35)
    ld_cr_err_pct = abs(ld_cr_sim - ref_cr["L_over_D"]) / ref_cr["L_over_D"] * 100.0
    t_cr = float(st_cr["propellers"][0]["effective_thrust_N"])
    prop_f_cr = [float(x) for x in st_cr["propulsion_force_frd"]]

    with StaticBenchSession(gz_bin, base_env, v_inf=9.0, alpha_deg=5.5) as bench:
        st_bg, _ = bench.command_and_settle(throttle=0.0, settle_steps=50)
    l_bg, d_bg = _lift_drag_from_frd(st_bg["total_force_frd"], 5.5)
    ld_bg_sim = l_bg / d_bg
    ref_bg = _analytical_neutral_polar(5.5)
    ld_bg_err_pct = abs(ld_bg_sim - ref_bg["L_over_D"]) / ref_bg["L_over_D"] * 100.0
    t_bg = float(st_bg["propellers"][0]["effective_thrust_N"])

    pass_1 = (
        abs(t_cr) < 1e-12
        and max(abs(x) for x in prop_f_cr) < 1e-12
        and abs(t_bg) < 1e-12
        and ld_cr_err_pct < 1.0
        and 20.0 <= ld_cr_sim <= 22.0
        and ld_bg_err_pct < 1.0
        and ld_bg_sim > 25.0
    )
    checks["1_high_ar_glide_polar"] = {
        "pass": pass_1,
        "cruise_12mps_1p35deg": {
            "L_N": round(l_cr, 6),
            "D_N": round(d_cr, 6),
            "L_over_D_sim": round(ld_cr_sim, 4),
            "L_over_D_analytical": round(ref_cr["L_over_D"], 4),
            "rel_err_pct": round(ld_cr_err_pct, 6),
            "effective_thrust_N": round(t_cr, 9),
        },
        "best_glide_9mps_5p5deg": {
            "L_N": round(l_bg, 6),
            "D_N": round(d_bg, 6),
            "L_over_D_sim": round(ld_bg_sim, 4),
            "L_over_D_analytical": round(ref_bg["L_over_D"], 4),
            "rel_err_pct": round(ld_bg_err_pct, 6),
            "effective_thrust_N": round(t_bg, 9),
        },
    }

    # ------------------------------------------------------------------
    # Check 2 & Check 3 (share the V=12 m/s, alpha=0 deg session with /joint_state)
    # ------------------------------------------------------------------
    with StaticBenchSession(
        gz_bin, base_env, v_inf=12.0, alpha_deg=0.0, watch_joint_state=True
    ) as bench:
        st_0, _ = bench.command_and_settle(settle_steps=50)
        mx_0, my_0, mz_0 = [float(x) for x in st_0["total_torque_frd"]]

        # Check 2a: Roll-right aileron at alpha = 0 deg
        st_ail_0, js_ail_0 = bench.command_and_settle(
            ail_left_rad=0.25, ail_right_rad=-0.25,
            elevator_rad=0.0, rudder_rad=0.0,
            settle_steps=450,
        )
        mx_ail0, _my_ail0, mz_ail0 = [float(x) for x in st_ail_0["total_torque_frd"]]

        # Check 3a: Elevator pitch-up (-0.25 rad)
        st_elev, js_elev = bench.command_and_settle(
            ail_left_rad=0.0, ail_right_rad=0.0,
            elevator_rad=-0.25, rudder_rad=0.0,
            settle_steps=500,
        )
        mx_el, my_el, mz_el = [float(x) for x in st_elev["total_torque_frd"]]

        # Check 3b: Rudder yaw-right (-0.25 rad)
        st_rud, js_rud = bench.command_and_settle(
            ail_left_rad=0.0, ail_right_rad=0.0,
            elevator_rad=0.0, rudder_rad=-0.25,
            settle_steps=500,
        )
        mx_ru, my_ru, mz_ru = [float(x) for x in st_rud["total_torque_frd"]]

        # Check 3c: Simultaneous non-zero deflections on all 4 surfaces -> /joint_state match
        st_all4, js_all4 = bench.command_and_settle(
            ail_left_rad=0.20, ail_right_rad=-0.20,
            elevator_rad=-0.15, rudder_rad=-0.18,
            settle_steps=500,
        )

    # Check 2b: Roll-right aileron at V=12 m/s, alpha=+10 deg
    with StaticBenchSession(gz_bin, base_env, v_inf=12.0, alpha_deg=10.0) as bench:
        st_ail_10, _ = bench.command_and_settle(
            ail_left_rad=0.25, ail_right_rad=-0.25,
            elevator_rad=0.0, rudder_rad=0.0,
            settle_steps=450,
        )
    mx_ail10, _my_ail10, mz_ail10 = [float(x) for x in st_ail_10["total_torque_frd"]]
    mz_ail0_expected = _analytical_adverse_yaw_nm(12.0, 0.0, 0.25, -0.25)
    mz_ail10_expected = _analytical_adverse_yaw_nm(12.0, 10.0, 0.25, -0.25)
    mz_ail10_abs_err = abs(mz_ail10 - mz_ail10_expected)
    mz_ail10_rel_err_pct = abs(mz_ail10 - mz_ail10_expected) / abs(mz_ail10_expected) * 100.0

    pass_2 = (
        mx_ail0 > 0.0
        and mx_ail10 > 0.0
        and abs(mz_ail0 - mz_ail0_expected) < 1e-3
        and mz_ail10 < mz_ail0 - 0.1
        and mz_ail10_rel_err_pct < 1.0
    )
    checks["2_aoa_dependent_adverse_yaw"] = {
        "pass": pass_2,
        "v_inf_mps": 12.0,
        "ail_left_rad": 0.25,
        "ail_right_rad": -0.25,
        "alpha_0deg": {
            "Mx_Nm": round(mx_ail0, 6),
            "Mz_Nm": round(mz_ail0, 6),
            "Mz_analytical_Nm": round(mz_ail0_expected, 6),
        },
        "alpha_10deg": {
            "Mx_Nm": round(mx_ail10, 6),
            "Mz_Nm": round(mz_ail10, 6),
            "Mz_analytical_Nm": round(mz_ail10_expected, 6),
            "abs_err_Nm": round(mz_ail10_abs_err, 6),
            "rel_err_pct": round(mz_ail10_rel_err_pct, 6),
        },
        "delta_Mz_10_minus_0_Nm": round(mz_ail10 - mz_ail0, 6),
    }

    # Check 3 evaluation: polarity + /joint_state alignment (< 1e-4 rad) across all 4 joints
    js_errors: Dict[str, Dict[str, float]] = {}
    max_js_err = 0.0
    for jname in CTRL_JOINTS:
        act = float(_surface_by_name(st_all4, jname)["actual_rad"])
        js_val = float(js_all4.get(jname, float("nan")))
        err = abs(act - js_val) if math.isfinite(js_val) else float("inf")
        max_js_err = max(max_js_err, err)
        js_errors[jname] = {
            "status_actual_rad": round(act, 6),
            "joint_state_rad": round(js_val, 6) if math.isfinite(js_val) else None,
            "abs_err_rad": round(err, 8) if math.isfinite(err) else None,
        }

    elev_act = float(_surface_by_name(st_elev, "elevator_joint")["actual_rad"])
    elev_js = float(js_elev.get("elevator_joint", float("nan")))
    rud_act = float(_surface_by_name(st_rud, "rudder_joint")["actual_rad"])
    rud_js = float(js_rud.get("rudder_joint", float("nan")))
    ail_l_act = float(_surface_by_name(st_ail_0, "aileron_left_joint")["actual_rad"])
    ail_l_js = float(js_ail_0.get("aileron_left_joint", float("nan")))
    ail_r_act = float(_surface_by_name(st_ail_0, "aileron_right_joint")["actual_rad"])
    ail_r_js = float(js_ail_0.get("aileron_right_joint", float("nan")))

    pass_3 = (
        my_el > 0.0
        and (my_el - my_0) > 0.0
        and abs(mx_el) < 1e-3
        and abs(mz_el) < 1e-3
        and mz_ru > 0.0
        and (mz_ru - mz_0) > 0.0
        and abs(mx_ru) < 1e-3
        and abs(elev_act - (-0.25)) < 1e-3
        and abs(rud_act - (-0.25)) < 1e-3
        and abs(elev_act - elev_js) < 1e-4
        and abs(rud_act - rud_js) < 1e-4
        and abs(ail_l_act - ail_l_js) < 1e-4
        and abs(ail_r_act - ail_r_js) < 1e-4
        and max_js_err < 1e-4
    )
    checks["3_control_polarity_and_joint_state"] = {
        "pass": pass_3,
        "neutral_My_Nm": round(my_0, 6),
        "elevator_minus_0p25": {
            "My_Nm": round(my_el, 6),
            "dMy_Nm": round(my_el - my_0, 6),
            "actual_rad": round(elev_act, 6),
            "joint_state_rad": round(elev_js, 6),
            "js_abs_err_rad": round(abs(elev_act - elev_js), 8),
        },
        "rudder_minus_0p25": {
            "Mz_Nm": round(mz_ru, 6),
            "dMz_Nm": round(mz_ru - mz_0, 6),
            "actual_rad": round(rud_act, 6),
            "joint_state_rad": round(rud_js, 6),
            "js_abs_err_rad": round(abs(rud_act - rud_js), 8),
        },
        "all_4_joints_alignment": js_errors,
        "max_joint_state_err_rad": round(max_js_err, 8),
    }

    # ------------------------------------------------------------------
    # Check 4: Cruise-Trim Static Pitch Stability (alpha_trim +/- 1 deg at 12 m/s)
    # ------------------------------------------------------------------
    alpha_trim_deg = 1.35
    trim_pts: Dict[str, float] = {}
    for label, a_deg in (
        ("minus_1deg", alpha_trim_deg - 1.0),
        ("trim", alpha_trim_deg),
        ("plus_1deg", alpha_trim_deg + 1.0),
    ):
        with StaticBenchSession(gz_bin, base_env, v_inf=12.0, alpha_deg=a_deg) as bench:
            st_t, _ = bench.command_and_settle(settle_steps=50)
        trim_pts[label] = float(st_t["total_torque_frd"][1])

    dalpha_rad = math.radians(2.0)
    dm_dalpha_sim = (trim_pts["plus_1deg"] - trim_pts["minus_1deg"]) / dalpha_rad
    q_12 = 0.5 * RHO * 12.0 * 12.0
    my_m1_ref = _analytical_neutral_polar(alpha_trim_deg - 1.0)["Cem"] * q_12 * AREA * MAC
    my_p1_ref = _analytical_neutral_polar(alpha_trim_deg + 1.0)["Cem"] * q_12 * AREA * MAC
    dm_dalpha_ref = (my_p1_ref - my_m1_ref) / dalpha_rad
    slope_err_pct = abs(dm_dalpha_sim - dm_dalpha_ref) / abs(dm_dalpha_ref) * 100.0

    pass_4 = (
        abs(trim_pts["trim"]) < 0.05
        and trim_pts["plus_1deg"] < trim_pts["trim"] < trim_pts["minus_1deg"]
        and dm_dalpha_sim < 0.0
        and slope_err_pct < 1.0
    )
    checks["4_cruise_trim_static_pitch_stability"] = {
        "pass": pass_4,
        "v_inf_mps": 12.0,
        "alpha_trim_deg": alpha_trim_deg,
        "My_minus_1deg_Nm": round(trim_pts["minus_1deg"], 6),
        "My_trim_Nm": round(trim_pts["trim"], 6),
        "My_plus_1deg_Nm": round(trim_pts["plus_1deg"], 6),
        "dM_CG_dalpha_sim_Nm_per_rad": round(dm_dalpha_sim, 6),
        "dM_CG_dalpha_analytical_Nm_per_rad": round(dm_dalpha_ref, 6),
        "slope_rel_err_pct": round(slope_err_pct, 6),
    }

    # ------------------------------------------------------------------
    # Check 5: Low-Speed High-AoA Pull-up (10 m/s, 20 deg, elev = 0, -0.35, +0.35)
    # ------------------------------------------------------------------
    hi_pts: Dict[str, Dict[str, Any]] = {}
    with StaticBenchSession(gz_bin, base_env, v_inf=10.0, alpha_deg=20.0) as bench:
        for label, elev_cmd in (
            ("elev_0", 0.0),
            ("elev_minus_0p35", -0.35),
            ("elev_plus_0p35", 0.35),
        ):
            st_hi, _ = bench.command_and_settle(
                ail_left_rad=0.0, ail_right_rad=0.0,
                elevator_rad=elev_cmd, rudder_rad=0.0,
                throttle=0.0, settle_steps=500,
            )
            l_hi, d_hi = _lift_drag_from_frd(st_hi["total_force_frd"], 20.0)
            my_hi = float(st_hi["total_torque_frd"][1])
            act_hi = float(_surface_by_name(st_hi, "elevator_joint")["actual_rad"])
            hi_pts[label] = {
                "cmd_rad": elev_cmd,
                "actual_rad": round(act_hi, 6),
                "L_total_N": round(l_hi, 6),
                "D_total_N": round(d_hi, 6),
                "My_Nm": round(my_hi, 6),
                "telemetry_finite": _all_finite(st_hi),
            }

    dmy_up = hi_pts["elev_minus_0p35"]["My_Nm"] - hi_pts["elev_0"]["My_Nm"]
    dmy_dn = hi_pts["elev_plus_0p35"]["My_Nm"] - hi_pts["elev_0"]["My_Nm"]
    pass_5 = (
        all(p["D_total_N"] > 0.0 and p["telemetry_finite"] for p in hi_pts.values())
        and dmy_up > 0.0
        and dmy_dn < 0.0
        and abs(hi_pts["elev_minus_0p35"]["actual_rad"] - (-0.35)) < 1e-3
        and abs(hi_pts["elev_plus_0p35"]["actual_rad"] - 0.35) < 1e-3
    )
    checks["5_low_speed_high_aoa_pullup"] = {
        "pass": pass_5,
        "v_inf_mps": 10.0,
        "alpha_deg": 20.0,
        "points": hi_pts,
        "dMy_pullup_minus_0p35_Nm": round(dmy_up, 6),
        "dMy_pushdown_plus_0p35_Nm": round(dmy_dn, 6),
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

class GliderSitlStatusMonitor:
    """Monitors `<status_topic>` per flight phase during ArduPlane SITL,
    tracking phase observability, expected propeller/surface presence &
    finiteness, and synchronized loiter turn telemetry."""

    def __init__(self, gz_bin: str, env: Dict[str, str], topic: str = STATUS_TOPIC) -> None:
        self._gz_bin = gz_bin
        self._env = env
        self._topic = topic
        self._proc: Optional[subprocess.Popen] = None
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._phase: str = "INIT"
        self._obs = PhaseObservabilityTracker(
            expected_propellers=EXPECTED_PROPELLERS,
            expected_surfaces=CTRL_JOINTS,
            initial_phase="INIT",
        )

        self.status_msg_count: int = 0
        self.last_status_sim_time_s: float = 0.0
        self.prop_rx_count: int = 0
        self.climb_thrust_samples: int = 0
        self.max_climb_thrust_N: Optional[float] = None
        self.phase_msg_counts: Dict[str, int] = {}
        self.glide_max_thrust_N: Optional[float] = None
        self.glide_thrust_samples: int = 0
        self.loiter_max_thrust_N: Optional[float] = None
        self.loiter_thrust_samples: int = 0
        self.loiter_max_abs_rudder_rad: float = 0.0
        self.loiter_rudder_samples: int = 0
        self.loiter_max_abs_ail_diff_rad: float = 0.0
        self.loiter_status_samples: List[Dict[str, Any]] = []
        self.glide_alpha_deg: List[float] = []
        self.glide_beta_deg: List[float] = []

        self.surfaces: Dict[str, Dict[str, Any]] = {
            name: {
                "rx_count": 0,
                "max_abs_cmd_rad": 0.0,
                "max_abs_actual_rad": 0.0,
                "min_actual_rad": 0.0,
                "max_actual_rad": 0.0,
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
                if obs_frame.sim_time_s is not None:
                    self.last_status_sim_time_s = obs_frame.sim_time_s
                self.phase_msg_counts[ph] = self.phase_msg_counts.get(ph, 0) + 1

                for p in st.get("propellers", []):
                    if not isinstance(p, dict):
                        continue
                    rx = p.get("rx_count", 0)
                    if isinstance(rx, int) and not isinstance(rx, bool) and rx > self.prop_rx_count:
                        self.prop_rx_count = rx

                # Only record thrust when EVERY expected propeller is present and finite.
                if obs_frame.prop_valid and obs_frame.prop_thrust_sum_N is not None:
                    sum_t = obs_frame.prop_thrust_sum_N
                    if ph == "CLIMB":
                        self.climb_thrust_samples += 1
                        self.max_climb_thrust_N = (
                            sum_t
                            if self.max_climb_thrust_N is None
                            else max(self.max_climb_thrust_N, sum_t)
                        )
                    elif ph == "UNPOWERED_GLIDE":
                        self.glide_thrust_samples += 1
                        self.glide_max_thrust_N = (
                            sum_t
                            if self.glide_max_thrust_N is None
                            else max(self.glide_max_thrust_N, sum_t)
                        )
                    elif ph == "LOITER_GLIDE":
                        self.loiter_thrust_samples += 1
                        self.loiter_max_thrust_N = (
                            sum_t
                            if self.loiter_max_thrust_N is None
                            else max(self.loiter_max_thrust_N, sum_t)
                        )

                if ph == "UNPOWERED_GLIDE":
                    if obs_frame.alpha_rad is not None:
                        self.glide_alpha_deg.append(math.degrees(obs_frame.alpha_rad))
                    if obs_frame.beta_rad is not None:
                        self.glide_beta_deg.append(math.degrees(obs_frame.beta_rad))

                ail_l: Optional[float] = None
                ail_r: Optional[float] = None
                rud_act: Optional[float] = None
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

                        if cname == "aileron_left_joint":
                            ail_l = act
                        elif cname == "aileron_right_joint":
                            ail_r = act
                        elif cname == "rudder_joint":
                            rud_act = act
                            if ph == "LOITER_GLIDE":
                                self.loiter_max_abs_rudder_rad = max(
                                    self.loiter_max_abs_rudder_rad, abs(act)
                                )
                                self.loiter_rudder_samples += 1

                if ph == "LOITER_GLIDE":
                    if ail_l is not None and ail_r is not None:
                        self.loiter_max_abs_ail_diff_rad = max(
                            self.loiter_max_abs_ail_diff_rad, abs(ail_l - ail_r)
                        )
                    if obs_frame.sim_time_s is not None:
                        self.loiter_status_samples.append({
                            "sim_time_s": obs_frame.sim_time_s,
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
                            "rudder_rad": rud_act,
                            "aileron_left_rad": ail_l,
                            "aileron_right_rad": ail_r,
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
                }
                for k, v in self.surfaces.items()
            }
            return {
                "status_msg_count": self.status_msg_count,
                "last_status_sim_time_s": round(self.last_status_sim_time_s, 3),
                "prop_rx_count": self.prop_rx_count,
                "climb_thrust_samples": self.climb_thrust_samples,
                "max_climb_thrust_N": (
                    round(self.max_climb_thrust_N, 4)
                    if self.max_climb_thrust_N is not None
                    else None
                ),
                "glide_thrust_samples": self.glide_thrust_samples,
                "max_glide_thrust_N": (
                    round(self.glide_max_thrust_N, 6)
                    if self.glide_max_thrust_N is not None
                    else None
                ),
                "loiter_thrust_samples": self.loiter_thrust_samples,
                "max_loiter_thrust_N": (
                    round(self.loiter_max_thrust_N, 6)
                    if self.loiter_max_thrust_N is not None
                    else None
                ),
                "loiter_rudder_samples": self.loiter_rudder_samples,
                "loiter_max_abs_rudder_rad": round(self.loiter_max_abs_rudder_rad, 5),
                "loiter_max_abs_ail_diff_rad": round(self.loiter_max_abs_ail_diff_rad, 5),
                "phase_msg_counts": dict(self.phase_msg_counts),
                "control_surfaces": surf_summary,
                "observability": obs_eval,
            }


def _compute_synchronized_loiter_turn_metrics(
    loiter_status_samples: Sequence[Dict[str, Any]],
    loiter_mav_samples: Sequence[Dict[str, Any]],
    bank_threshold_deg: float = 20.0,
    max_sync_dt_s: float = 0.15,
) -> Dict[str, Any]:
    """Align same-timestamp Gazebo status frames (alpha, beta, rudder, ailerons)
    with MAVLink roll & lateral acceleration during LOITER_GLIDE."""
    if not loiter_status_samples:
        return {
            "total_loiter_status_samples": 0,
            "synchronized_samples": 0,
            "bank_threshold_deg": bank_threshold_deg,
            "banked_samples": 0,
            "banked_mean_roll_deg": None,
            "banked_max_abs_roll_deg": None,
            "banked_mean_abs_rudder_rad": None,
            "banked_max_abs_rudder_rad": None,
            "banked_mean_signed_rudder_into_turn_rad": None,
            "banked_rudder_into_turn_fraction": None,
            "banked_beta_samples": 0,
            "banked_beta_coverage": 0.0,
            "banked_mean_abs_beta_deg": None,
            "banked_max_abs_beta_deg": None,
            "banked_rms_beta_deg": None,
            "banked_mean_alpha_deg": None,
            "banked_max_alpha_deg": None,
            "banked_mean_abs_ay_mps2": None,
            "banked_max_abs_ay_mps2": None,
            "synchronized_banked_samples_preview": [],
        }

    gz_t0 = float(loiter_status_samples[0]["sim_time_s"])
    synced: List[Dict[str, Any]] = []
    mav_idx = 0
    n_mav = len(loiter_mav_samples)

    for s in loiter_status_samples:
        rel_t = float(s["sim_time_s"]) - gz_t0
        if n_mav == 0:
            break
        while (
            mav_idx + 1 < n_mav
            and abs(float(loiter_mav_samples[mav_idx + 1]["rel_t_s"]) - rel_t)
            <= abs(float(loiter_mav_samples[mav_idx]["rel_t_s"]) - rel_t)
        ):
            mav_idx += 1
        m = loiter_mav_samples[mav_idx]
        if abs(float(m["rel_t_s"]) - rel_t) <= max_sync_dt_s:
            synced.append({
                "sim_time_s": round(float(s["sim_time_s"]), 4),
                "roll_deg": round(float(m["roll_deg"]), 3),
                "ay_mps2": round(float(m["ay_mps2"]), 4) if m.get("ay_mps2") is not None else None,
                "alpha_deg": round(float(s["alpha_deg"]), 3) if s.get("alpha_deg") is not None else None,
                "beta_deg": round(float(s["beta_deg"]), 3) if s.get("beta_deg") is not None else None,
                "rudder_rad": round(float(s["rudder_rad"]), 5) if s.get("rudder_rad") is not None else None,
                "aileron_left_rad": (
                    round(float(s["aileron_left_rad"]), 5)
                    if s.get("aileron_left_rad") is not None
                    else None
                ),
                "aileron_right_rad": (
                    round(float(s["aileron_right_rad"]), 5)
                    if s.get("aileron_right_rad") is not None
                    else None
                ),
            })

    banked = [r for r in synced if abs(float(r["roll_deg"])) >= bank_threshold_deg]
    rud_vals = [float(r["rudder_rad"]) for r in banked if r["rudder_rad"] is not None]
    beta_vals = [float(r["beta_deg"]) for r in banked if r["beta_deg"] is not None]
    alpha_vals = [float(r["alpha_deg"]) for r in banked if r["alpha_deg"] is not None]
    ay_vals = [float(r["ay_mps2"]) for r in banked if r["ay_mps2"] is not None]

    # Glider sign convention: +roll_deg = right bank; -rudder_rad = TE right (+Mz yaw right).
    # Therefore coordinating rudder into the turn has -sign(roll_deg) * rudder_rad > 0.
    into_turn_vals = [
        -math.copysign(1.0, float(r["roll_deg"])) * float(r["rudder_rad"])
        for r in banked
        if r["rudder_rad"] is not None
    ]
    nonzero_rud = [
        (float(r["roll_deg"]), float(r["rudder_rad"]))
        for r in banked
        if r["rudder_rad"] is not None and abs(float(r["rudder_rad"])) > 1e-4
    ]
    into_turn_frac = (
        sum(1 for rl, rd in nonzero_rud if rl * rd < 0.0) / len(nonzero_rud)
        if nonzero_rud
        else None
    )

    preview: List[Dict[str, Any]] = []
    if banked:
        step = max(1, len(banked) // 10)
        preview = banked[::step][:10]

    return {
        "total_loiter_status_samples": len(loiter_status_samples),
        "synchronized_samples": len(synced),
        "bank_threshold_deg": bank_threshold_deg,
        "banked_samples": len(banked),
        "banked_mean_roll_deg": (
            round(sum(float(r["roll_deg"]) for r in banked) / len(banked), 3) if banked else None
        ),
        "banked_max_abs_roll_deg": (
            round(max(abs(float(r["roll_deg"])) for r in banked), 3) if banked else None
        ),
        "banked_mean_abs_rudder_rad": (
            round(sum(abs(v) for v in rud_vals) / len(rud_vals), 5) if rud_vals else None
        ),
        "banked_max_abs_rudder_rad": (
            round(max(abs(v) for v in rud_vals), 5) if rud_vals else None
        ),
        "banked_mean_signed_rudder_into_turn_rad": (
            round(sum(into_turn_vals) / len(into_turn_vals), 5) if into_turn_vals else None
        ),
        "banked_rudder_into_turn_fraction": (
            round(into_turn_frac, 4) if into_turn_frac is not None else None
        ),
        "banked_beta_samples": len(beta_vals),
        "banked_beta_coverage": (
            round(len(beta_vals) / len(banked), 4) if banked else 0.0
        ),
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
        "banked_max_alpha_deg": (
            round(max(alpha_vals), 3) if alpha_vals else None
        ),
        "banked_mean_abs_ay_mps2": (
            round(sum(abs(v) for v in ay_vals) / len(ay_vals), 4) if ay_vals else None
        ),
        "banked_max_abs_ay_mps2": (
            round(max(abs(v) for v in ay_vals), 4) if ay_vals else None
        ),
        "synchronized_banked_samples_preview": preview,
    }


def evaluate_banked_sideslip(sync_turn: Dict[str, Any]) -> Dict[str, Any]:
    """Require joint-valid banked sideslip sample count & coverage before passing."""
    banked_samples = int(sync_turn.get("banked_samples", 0) or 0)
    banked_beta_samples = int(sync_turn.get("banked_beta_samples", 0) or 0)
    banked_beta_coverage = (
        float(banked_beta_samples) / float(banked_samples)
        if banked_samples > 0
        else 0.0
    )
    rms_beta = sync_turn.get("banked_rms_beta_deg")
    max_beta = sync_turn.get("banked_max_abs_beta_deg")

    banked_sideslip_observed = (
        banked_samples >= MIN_BANKED_BETA_SAMPLES
        and banked_beta_samples >= MIN_BANKED_BETA_SAMPLES
        and banked_beta_coverage >= MIN_BANKED_BETA_COVERAGE
        and rms_beta is not None
        and max_beta is not None
    )
    banked_sideslip_ok = (
        banked_sideslip_observed
        and float(rms_beta) < 8.0
        and float(max_beta) < 15.0
    )
    return {
        "banked_samples": banked_samples,
        "banked_beta_samples": banked_beta_samples,
        "banked_beta_coverage": round(banked_beta_coverage, 4),
        "min_banked_beta_samples": MIN_BANKED_BETA_SAMPLES,
        "min_banked_beta_coverage": MIN_BANKED_BETA_COVERAGE,
        "banked_sideslip_observed": banked_sideslip_observed,
        "banked_sideslip_ok": banked_sideslip_ok,
    }


def _latlon_dist_m(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    earth_r = 6_371_000.0
    lat_mid = math.radians(0.5 * (lat1_deg + lat2_deg))
    dlat = math.radians(lat2_deg - lat1_deg)
    dlon = math.radians(lon2_deg - lon1_deg)
    dn = dlat * earth_r
    de = dlon * earth_r * math.cos(lat_mid)
    return math.hypot(dn, de)


def run_sitl_flight(
    timeout_s: float = 240.0,
    target_alt_m: float = 80.0,
    glide_settle_s: float = 10.0,
    glide_sample_s: float = 20.0,
    loiter_glide_s: float = 10.0,
    speedup: float = 1.0,
    kff_rddrmix_override: Optional[float] = None,
    param_overrides: Optional[Dict[str, float]] = None,
) -> Dict[str, Any]:
    from pymavlink import mavutil

    effective_overrides: Dict[str, float] = {}
    if param_overrides:
        for k, v in param_overrides.items():
            effective_overrides[str(k)] = float(v)
    if kff_rddrmix_override is not None:
        effective_overrides["KFF_RDDRMIX"] = float(kff_rddrmix_override)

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

    partition = f"sitl-glider-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    env["GZ_PARTITION"] = partition
    res_prefix = f"{REPO_ROOT / 'models'}:{REPO_ROOT / 'worlds'}"
    existing_res = env.get("GZ_SIM_RESOURCE_PATH", "").strip()
    env["GZ_SIM_RESOURCE_PATH"] = (
        f"{res_prefix}:{existing_res}" if existing_res else res_prefix
    )

    with tempfile.TemporaryDirectory(prefix="ap_sitl_glider_") as tmpdir:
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
            world_to_run = tmp / "glider_advanced_runway_speedup.sdf"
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
        status_mon = GliderSitlStatusMonitor(gz_bin, env, STATUS_TOPIC)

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

                defaults_arg = f"{plane_parm},{GLIDER_PARM}"
                if effective_overrides:
                    override_parm = tmp / "glider_override.parm"
                    override_lines = [
                        f"{k} {v:g}" for k, v in sorted(effective_overrides.items())
                    ]
                    override_parm.write_text(
                        "\n".join(override_lines) + "\n", encoding="utf-8"
                    )
                    defaults_arg = f"{defaults_arg},{override_parm}"

                ap_cmd = [
                    str(arduplane_bin),
                    "--model", "JSON",
                    "--speedup", f"{speedup:g}",
                    "--defaults", defaults_arg,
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
                (mavutil.mavlink.MAVLINK_MSG_ID_RAW_IMU, 50_000),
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
            cruise_mode_id = mode_map["CRUISE"]
            loiter_mode_id = mode_map["LOITER"]
            prearm_bit = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
            ekf_req_mask = 0x01 | 0x02 | 0x04 | 0x10

            wall_start = time.monotonic()
            sim_t0: Optional[float] = None
            sim_t_now = 0.0
            phase = "WAIT_EKF"
            status_mon.set_phase(phase)
            last_cmd_wall = 0.0
            last_param_wall = 0.0

            armed = False
            custom_mode = -1
            ekf_flags = 0
            prearm_healthy = False
            thr_max_zero_confirmed = False
            tracked_param_names = set(COORD_QUERY_PARAMS) | set(effective_overrides.keys())
            confirmed_params: Dict[str, float] = {}
            coord_params_requested = False

            lat_deg = HOME_LAT
            lon_deg = HOME_LON
            rel_alt_m = 0.0
            airspeed_mps = 0.0
            groundspeed_mps = 0.0
            throttle_pct = 0.0
            roll_deg = 0.0
            pitch_deg = 0.0
            ay_mps2: Optional[float] = None

            t_arm_sim: Optional[float] = None
            reached_target_alt_s: Optional[float] = None
            max_alt_m = 0.0
            glide_settle_end_sim = 0.0
            glide_end_sim = 0.0
            loiter_start_sim = 0.0
            loiter_end_sim = 0.0

            glide_start_pos: Optional[Tuple[float, float, float]] = None
            glide_end_pos: Optional[Tuple[float, float, float]] = None
            glide_samples: List[Dict[str, float]] = []
            loiter_samples: List[Dict[str, Any]] = []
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
                        lat_deg = float(msg.lat) * 1e-7
                        lon_deg = float(msg.lon) * 1e-7
                        rel_alt_m = float(msg.relative_alt) * 1e-3
                        max_alt_m = max(max_alt_m, rel_alt_m)
                    elif mtype == "VFR_HUD":
                        airspeed_mps = float(msg.airspeed)
                        groundspeed_mps = float(msg.groundspeed)
                        throttle_pct = float(msg.throttle)
                    elif mtype == "ATTITUDE":
                        roll_deg = math.degrees(float(msg.roll))
                        pitch_deg = math.degrees(float(msg.pitch))
                    elif mtype == "RAW_IMU":
                        ay_mps2 = float(msg.yacc) * 1e-3 * 9.80665
                    elif mtype == "PARAM_VALUE":
                        pid = msg.param_id
                        if isinstance(pid, bytes):
                            pid = pid.decode("ascii", errors="ignore")
                        pid = str(pid).rstrip("\x00")
                        pval = float(msg.param_value)
                        if pid == "THR_MAX" and abs(pval) < 1e-3:
                            thr_max_zero_confirmed = True
                        if pid in tracked_param_names:
                            confirmed_params[pid] = pval

                now_wall = time.monotonic()
                if phase == "WAIT_EKF":
                    if (ekf_flags & ekf_req_mask) == ekf_req_mask and prearm_healthy:
                        phase = "SET_TAKEOFF"
                        status_mon.set_phase(phase, mav_sim_t=sim_t_now)
                        last_cmd_wall = 0.0
                elif phase == "SET_TAKEOFF":
                    if custom_mode == takeoff_mode_id:
                        phase = "ARM"
                        status_mon.set_phase(phase, mav_sim_t=sim_t_now)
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
                        phase = "CLIMB"
                        status_mon.set_phase(phase, mav_sim_t=sim_t_now)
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
                    if sim_t_now - last_dbg_sim >= 3.0:
                        last_dbg_sim = sim_t_now
                        print(
                            f"  [glider CLIMB t={sim_t_now:.1f}s] alt={rel_alt_m:.2f}m "
                            f"aspd={airspeed_mps:.2f}m/s pitch={pitch_deg:+.1f}deg "
                            f"roll={roll_deg:+.1f}deg thr={throttle_pct:.0f}%",
                            file=sys.stderr,
                            flush=True,
                        )
                    if rel_alt_m >= target_alt_m:
                        reached_target_alt_s = (
                            sim_t_now - t_arm_sim if t_arm_sim is not None else sim_t_now
                        )
                        phase = "SWITCH_CRUISE_CUT_MOTOR"
                        status_mon.set_phase(phase, mav_sim_t=sim_t_now)
                        last_cmd_wall = 0.0
                        last_param_wall = 0.0
                elif phase == "SWITCH_CRUISE_CUT_MOTOR":
                    if custom_mode != cruise_mode_id and now_wall - last_cmd_wall > 1.0:
                        mav.mav.set_mode_send(
                            mav.target_system,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            cruise_mode_id,
                        )
                        last_cmd_wall = now_wall
                    overrides_confirmed = all(
                        k in confirmed_params and abs(confirmed_params[k] - v) < 1e-3
                        for k, v in effective_overrides.items()
                    )
                    if not coord_params_requested:
                        for pname in COORD_QUERY_PARAMS:
                            if pname not in effective_overrides:
                                mav.mav.param_request_read_send(
                                    mav.target_system,
                                    mav.target_component,
                                    pname.encode("ascii"),
                                    -1,
                                )
                        coord_params_requested = True
                    if (
                        (not thr_max_zero_confirmed or not overrides_confirmed)
                        and now_wall - last_param_wall > 1.0
                    ):
                        if not thr_max_zero_confirmed:
                            mav.mav.param_set_send(
                                mav.target_system,
                                mav.target_component,
                                b"THR_MAX",
                                0.0,
                                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                            )
                        for k, v in effective_overrides.items():
                            if k not in confirmed_params or abs(confirmed_params[k] - v) >= 1e-3:
                                mav.mav.param_set_send(
                                    mav.target_system,
                                    mav.target_component,
                                    k.encode("ascii"),
                                    float(v),
                                    mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                                )
                        last_param_wall = now_wall
                    if custom_mode == cruise_mode_id and thr_max_zero_confirmed and overrides_confirmed:
                        glide_settle_end_sim = sim_t_now + glide_settle_s
                        phase = "GLIDE_SETTLE"
                        status_mon.set_phase(phase, mav_sim_t=sim_t_now)
                elif phase == "GLIDE_SETTLE":
                    if sim_t_now >= glide_settle_end_sim:
                        glide_start_pos = (lat_deg, lon_deg, rel_alt_m)
                        glide_end_pos = glide_start_pos
                        glide_end_sim = sim_t_now + glide_sample_s
                        phase = "UNPOWERED_GLIDE"
                        status_mon.set_phase(phase, mav_sim_t=sim_t_now)
                elif phase == "UNPOWERED_GLIDE":
                    if msg is not None and msg.get_type() == "GLOBAL_POSITION_INT":
                        glide_end_pos = (lat_deg, lon_deg, rel_alt_m)
                    if msg is not None and msg.get_type() == "VFR_HUD":
                        glide_samples.append({
                            "sim_t_s": sim_t_now,
                            "rel_alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "groundspeed_mps": groundspeed_mps,
                            "throttle_pct": throttle_pct,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                        })
                    if sim_t_now >= glide_end_sim:
                        phase = "SWITCH_LOITER_GLIDE"
                        status_mon.set_phase(phase, mav_sim_t=sim_t_now)
                        last_cmd_wall = 0.0
                elif phase == "SWITCH_LOITER_GLIDE":
                    if custom_mode == loiter_mode_id:
                        loiter_start_sim = sim_t_now
                        loiter_end_sim = sim_t_now + loiter_glide_s
                        phase = "LOITER_GLIDE"
                        status_mon.set_phase(phase, mav_sim_t=sim_t_now)
                    elif now_wall - last_cmd_wall > 1.0:
                        mav.mav.set_mode_send(
                            mav.target_system,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            loiter_mode_id,
                        )
                        last_cmd_wall = now_wall
                elif phase == "LOITER_GLIDE":
                    if msg is not None and msg.get_type() == "VFR_HUD":
                        loiter_samples.append({
                            "sim_t_s": sim_t_now,
                            "rel_t_s": sim_t_now - loiter_start_sim,
                            "rel_alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "throttle_pct": throttle_pct,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                            "ay_mps2": ay_mps2,
                        })
                    if sim_t_now >= loiter_end_sim:
                        phase = "DONE"
                        status_mon.set_phase(phase, mav_sim_t=sim_t_now)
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

    if glide_start_pos is not None and glide_end_pos is not None:
        horiz_dist_m = _latlon_dist_m(
            glide_start_pos[0], glide_start_pos[1],
            glide_end_pos[0], glide_end_pos[1],
        )
        alt_loss_m = glide_start_pos[2] - glide_end_pos[2]
        glide_ratio_ld = horiz_dist_m / alt_loss_m if alt_loss_m > 0.1 else 0.0
    else:
        horiz_dist_m = 0.0
        alt_loss_m = 0.0
        glide_ratio_ld = 0.0

    if glide_samples:
        glide_mean_as = sum(s["airspeed_mps"] for s in glide_samples) / len(glide_samples)
        glide_min_as = min(s["airspeed_mps"] for s in glide_samples)
        glide_start_as = glide_samples[0]["airspeed_mps"]
        glide_end_as = glide_samples[-1]["airspeed_mps"]
        glide_min_alt = min(s["rel_alt_m"] for s in glide_samples)
        glide_max_thr = max(s["throttle_pct"] for s in glide_samples)
    else:
        glide_mean_as = glide_min_as = glide_start_as = glide_end_as = 0.0
        glide_min_alt = glide_max_thr = 0.0

    ke_height_m = (glide_start_as * glide_start_as - glide_end_as * glide_end_as) / (2.0 * 9.80665)
    energy_loss_m = alt_loss_m + ke_height_m
    energy_glide_ratio_ld = horiz_dist_m / energy_loss_m if energy_loss_m > 0.1 else 0.0

    if loiter_samples:
        loiter_min_alt = min(s["rel_alt_m"] for s in loiter_samples)
        loiter_mean_as = sum(s["airspeed_mps"] for s in loiter_samples) / len(loiter_samples)
        loiter_max_abs_roll = max(abs(s["roll_deg"]) for s in loiter_samples)
    else:
        loiter_min_alt = loiter_mean_as = loiter_max_abs_roll = 0.0

    sync_turn = _compute_synchronized_loiter_turn_metrics(
        status_mon.loiter_status_samples, loiter_samples, bank_threshold_deg=20.0
    )

    # Analytical steady glide L/D at the actual mean unpowered glide airspeed.
    # Level/shallow glide lift matches weight: CL = m*g / (0.5 * rho * V^2 * S).
    if glide_mean_as > 1.0:
        q_glide = 0.5 * RHO * glide_mean_as * glide_mean_as
        cl_glide = (1.50 * 9.80665) / (q_glide * AREA)
        cd_glide = CD0 + (cl_glide * cl_glide) / (math.pi * AR * EFF)
        analytical_ld_at_v = cl_glide / cd_glide
        energy_ld_rel_err_pct = (
            abs(energy_glide_ratio_ld - analytical_ld_at_v) / analytical_ld_at_v * 100.0
        )
    else:
        analytical_ld_at_v = 0.0
        energy_ld_rel_err_pct = 100.0

    # ---- 1. Observability checks ----
    observability_checks = status_summary["observability"]
    obs_phases = observability_checks["phases"]
    sideslip_eval = evaluate_banked_sideslip(sync_turn)
    banked_sideslip_observed = bool(sideslip_eval["banked_sideslip_observed"])
    banked_sideslip_ok = bool(sideslip_eval["banked_sideslip_ok"])
    observability_checks["banked_sideslip_observability"] = sideslip_eval
    if not banked_sideslip_observed:
        missing_beta_reason = "evidence_insufficient:missing_banked_sideslip"
        if missing_beta_reason not in observability_checks["failure_reasons"]:
            observability_checks["failure_reasons"].append(missing_beta_reason)
        loiter_phase_obs = obs_phases.get("LOITER_GLIDE")
        if loiter_phase_obs is not None:
            if missing_beta_reason not in loiter_phase_obs["failure_reasons"]:
                loiter_phase_obs["failure_reasons"].append(missing_beta_reason)
            loiter_phase_obs["pass"] = False
        observability_checks["observability_pass"] = False

    observability_pass = bool(observability_checks["observability_pass"])
    climb_obs_pass = bool(obs_phases["CLIMB"]["pass"])
    glide_obs_pass = bool(obs_phases["UNPOWERED_GLIDE"]["pass"])
    loiter_obs_pass = bool(obs_phases["LOITER_GLIDE"]["pass"])

    # ---- 2. Control input checks (zero-thrust gated on observability!) ----
    ctrl_failure_reasons: List[str] = []
    if not observability_pass:
        ctrl_failure_reasons.append("evidence_insufficient:observability_failed")

    max_climb_t = status_summary["max_climb_thrust_N"]
    climb_thrust_active_pass = (
        climb_obs_pass
        and status_summary["climb_thrust_samples"] >= 5
        and max_climb_t is not None
        and max_climb_t > 1.0
    )
    if not climb_thrust_active_pass:
        ctrl_failure_reasons.append(
            "evidence_insufficient:climb_thrust_unobserved"
            if not climb_obs_pass
            else f"climb_thrust_too_low({max_climb_t})"
        )

    max_glide_t = status_summary["max_glide_thrust_N"]
    if not glide_obs_pass:
        unpowered_glide_zero_thrust_pass = False
        ctrl_failure_reasons.append("evidence_insufficient:unpowered_glide_propeller_unobserved")
    else:
        unpowered_glide_zero_thrust_pass = (
            thr_max_zero_confirmed
            and status_summary["glide_thrust_samples"] >= 5
            and max_glide_t is not None
            and max_glide_t < 1e-3
            and glide_max_thr <= 0.5
        )
        if not unpowered_glide_zero_thrust_pass:
            ctrl_failure_reasons.append(
                f"unpowered_glide_nonzero_thrust(max_t={max_glide_t},thr_pct={glide_max_thr})"
            )

    max_loiter_t = status_summary["max_loiter_thrust_N"]
    if not loiter_obs_pass:
        loiter_glide_zero_thrust_pass = False
        ctrl_failure_reasons.append("evidence_insufficient:loiter_glide_propeller_unobserved")
    else:
        loiter_glide_zero_thrust_pass = (
            status_summary["loiter_thrust_samples"] >= 5
            and max_loiter_t is not None
            and max_loiter_t < 1e-3
        )
        if not loiter_glide_zero_thrust_pass:
            ctrl_failure_reasons.append(f"loiter_glide_nonzero_thrust(max_t={max_loiter_t})")

    surfs = status_summary["control_surfaces"]
    surfaces_active_pass = observability_pass and all(
        surfs[name]["rx_count"] > 0 and surfs[name]["max_abs_actual_rad"] > 0.005
        for name in CTRL_JOINTS
    )
    if not surfaces_active_pass:
        ctrl_failure_reasons.append(
            "evidence_insufficient:surfaces_unobserved"
            if not observability_pass
            else "surfaces_inactive"
        )

    control_input_pass = (
        observability_pass
        and climb_thrust_active_pass
        and unpowered_glide_zero_thrust_pass
        and loiter_glide_zero_thrust_pass
        and surfaces_active_pass
    )
    control_input_checks = {
        "control_input_pass": control_input_pass,
        "thr_max_zero_confirmed": thr_max_zero_confirmed,
        "climb_thrust_active_pass": climb_thrust_active_pass,
        "unpowered_glide_zero_thrust_pass": unpowered_glide_zero_thrust_pass,
        "loiter_glide_zero_thrust_pass": loiter_glide_zero_thrust_pass,
        "surfaces_active_pass": surfaces_active_pass,
        "failure_reasons": ctrl_failure_reasons,
    }

    # ---- 3. Flight performance checks ----
    climb_perf_pass = phase == "DONE" and reached_target_alt_s is not None
    unpowered_glide_perf_pass = (
        climb_perf_pass
        and len(glide_samples) >= 20
        and alt_loss_m > 2.0
        and energy_loss_m > 2.0
        and 14.0 <= energy_glide_ratio_ld <= 30.0
        and energy_ld_rel_err_pct <= 10.0
        and abs(glide_end_as - glide_start_as) < 2.0
        and 8.0 <= glide_mean_as <= 16.0
        and glide_min_as >= 7.5
        and glide_min_alt > 15.0
    )

    loiter_active_rudder_and_bounded_sideslip_pass = (
        len(loiter_samples) >= 10
        and loiter_min_alt > 15.0
        and loiter_max_abs_roll > 5.0
        and sync_turn["banked_samples"] >= MIN_BANKED_BETA_SAMPLES
        and sync_turn["banked_max_abs_rudder_rad"] is not None
        and sync_turn["banked_max_abs_rudder_rad"] > 0.01
        and banked_sideslip_observed
        and banked_sideslip_ok
    )

    flight_performance_pass = (
        climb_perf_pass
        and unpowered_glide_perf_pass
        and loiter_active_rudder_and_bounded_sideslip_pass
    )
    flight_performance_checks = {
        "flight_performance_pass": flight_performance_pass,
        "climb_perf_pass": climb_perf_pass,
        "unpowered_glide_perf_pass": unpowered_glide_perf_pass,
        "banked_sideslip_observed": banked_sideslip_observed,
        "banked_sideslip_ok": banked_sideslip_ok,
        "loiter_active_rudder_and_bounded_sideslip_pass": (
            loiter_active_rudder_and_bounded_sideslip_pass
        ),
        "turn_coordination_note": (
            "Verifies active rudder deflection and bounded joint-valid synchronized sideslip "
            "(|beta_deg| with >=10 samples and >=80% coverage) during banked loiter "
            "(|roll| >= 20 deg); run --mode coord_ablation for the on/off causal ablation."
        ),
    }

    # Legacy top-level convenience flags (gated on observability & zero thrust)
    link_health_pass = observability_pass
    unpowered_glide_pass = unpowered_glide_zero_thrust_pass and unpowered_glide_perf_pass
    loiter_turn_pass = (
        loiter_glide_zero_thrust_pass and loiter_active_rudder_and_bounded_sideslip_pass
    )
    all_pass = observability_pass and control_input_pass and flight_performance_pass

    return {
        "mode": "sitl",
        "model_sdf": str(MODEL_SDF),
        "world_sdf": str(WORLD_SDF),
        "parm_file": str(GLIDER_PARM),
        "gz_bin": gz_bin,
        "propwash_plugin": str(prop_plugin),
        "ardupilot_plugin": str(ap_plugin),
        "arduplane_bin": str(arduplane_bin),
        "final_phase": phase,
        "param_overrides": effective_overrides,
        "confirmed_coordination_params": {
            k: round(v, 5) for k, v in sorted(confirmed_params.items())
        },
        "thr_max_zero_confirmed": thr_max_zero_confirmed,
        "reached_target_alt_s": (
            round(reached_target_alt_s, 3) if reached_target_alt_s is not None else None
        ),
        "max_alt_m": round(max_alt_m, 3),
        "unpowered_glide_metrics": {
            "samples": len(glide_samples),
            "horiz_dist_m": round(horiz_dist_m, 3),
            "alt_loss_m": round(alt_loss_m, 3),
            "kinetic_energy_height_m": round(ke_height_m, 3),
            "energy_loss_m": round(energy_loss_m, 3),
            "glide_ratio_LD": round(glide_ratio_ld, 3),
            "energy_glide_ratio_LD": round(energy_glide_ratio_ld, 3),
            "analytical_LD_at_mean_airspeed": round(analytical_ld_at_v, 3),
            "energy_LD_rel_err_pct": round(energy_ld_rel_err_pct, 3),
            "start_airspeed_mps": round(glide_start_as, 3),
            "end_airspeed_mps": round(glide_end_as, 3),
            "mean_airspeed_mps": round(glide_mean_as, 3),
            "min_airspeed_mps": round(glide_min_as, 3),
            "min_alt_m": round(glide_min_alt, 3),
            "max_mav_throttle_pct": round(glide_max_thr, 2),
            "mean_alpha_deg": (
                round(sum(status_mon.glide_alpha_deg) / len(status_mon.glide_alpha_deg), 3)
                if status_mon.glide_alpha_deg
                else None
            ),
            "mean_abs_beta_deg": (
                round(
                    sum(abs(v) for v in status_mon.glide_beta_deg)
                    / len(status_mon.glide_beta_deg),
                    3,
                )
                if status_mon.glide_beta_deg
                else None
            ),
        },
        "loiter_glide_metrics": {
            "samples": len(loiter_samples),
            "mean_airspeed_mps": round(loiter_mean_as, 3),
            "min_alt_m": round(loiter_min_alt, 3),
            "max_abs_roll_deg": round(loiter_max_abs_roll, 2),
            "max_abs_rudder_rad": status_summary["loiter_max_abs_rudder_rad"],
            "synchronized_banked_turn": sync_turn,
        },
        "status_telemetry": status_summary,
        "observability_checks": observability_checks,
        "control_input_checks": control_input_checks,
        "flight_performance_checks": flight_performance_checks,
        "observability_pass": observability_pass,
        "control_input_pass": control_input_pass,
        "flight_performance_pass": flight_performance_pass,
        "link_health_pass": link_health_pass,
        "unpowered_glide_pass": unpowered_glide_pass,
        "loiter_turn_pass": loiter_turn_pass,
        "surfaces_active_pass": surfaces_active_pass,
        "all_pass": all_pass,
    }


def evaluate_coord_ablation(
    coord_on: Dict[str, Any],
    coord_off: Dict[str, Any],
    coord_off_overrides: Optional[Dict[str, float]] = None,
) -> Dict[str, Any]:
    """Compare paired coord_on vs coord_off glider SITL runs for causal turn coordination."""
    on_turn = coord_on.get("loiter_glide_metrics", {}).get("synchronized_banked_turn", {})
    off_turn = coord_off.get("loiter_glide_metrics", {}).get("synchronized_banked_turn", {})

    on_obs_ok = bool(coord_on.get("observability_pass", False))
    off_obs_ok = bool(coord_off.get("observability_pass", False))
    on_beta_obs = bool(
        coord_on.get("flight_performance_checks", {}).get("banked_sideslip_observed", False)
    )
    off_beta_obs = bool(
        coord_off.get("flight_performance_checks", {}).get("banked_sideslip_observed", False)
    )
    off_zero_thrust_ok = bool(
        coord_off.get("control_input_checks", {}).get("unpowered_glide_zero_thrust_pass", False)
        and coord_off.get("control_input_checks", {}).get("loiter_glide_zero_thrust_pass", False)
    )
    off_done = coord_off.get("final_phase") == "DONE"

    coord_on_pass = bool(coord_on.get("all_pass", False))
    both_observable = (
        on_obs_ok and off_obs_ok and on_beta_obs and off_beta_obs and off_zero_thrust_ok and off_done
    )

    on_mean_rud = on_turn.get("banked_mean_abs_rudder_rad")
    off_mean_rud = off_turn.get("banked_mean_abs_rudder_rad")
    on_max_rud = on_turn.get("banked_max_abs_rudder_rad")
    off_max_rud = off_turn.get("banked_max_abs_rudder_rad")

    on_rms_beta = on_turn.get("banked_rms_beta_deg")
    off_rms_beta = off_turn.get("banked_rms_beta_deg")
    on_mean_beta = on_turn.get("banked_mean_abs_beta_deg")
    off_mean_beta = off_turn.get("banked_mean_abs_beta_deg")
    on_max_beta = on_turn.get("banked_max_abs_beta_deg")
    off_max_beta = off_turn.get("banked_max_abs_beta_deg")
    on_mean_ay = on_turn.get("banked_mean_abs_ay_mps2")
    off_mean_ay = off_turn.get("banked_mean_abs_ay_mps2")

    rudder_more_active_on = (
        on_mean_rud is not None
        and off_mean_rud is not None
        and on_max_rud is not None
        and off_max_rud is not None
        and float(on_mean_rud) > float(off_mean_rud)
        and float(on_max_rud) > float(off_max_rud)
        and float(on_max_rud) > 0.01
    )
    sideslip_reduced_on = (
        on_rms_beta is not None
        and off_rms_beta is not None
        and on_mean_beta is not None
        and off_mean_beta is not None
        and (
            float(on_rms_beta) < float(off_rms_beta)
            or float(on_mean_beta) < float(off_mean_beta)
        )
    )

    failure_reasons: List[str] = []
    if not coord_on_pass:
        failure_reasons.append("coord_on_baseline_failed")
    if not both_observable:
        failure_reasons.append(
            f"evidence_insufficient:ablation_observability("
            f"on_obs={on_obs_ok},off_obs={off_obs_ok},"
            f"on_beta={on_beta_obs},off_beta={off_beta_obs},"
            f"off_zero_thrust={off_zero_thrust_ok},off_done={off_done})"
        )
    if not rudder_more_active_on:
        failure_reasons.append(
            f"coord_on_rudder_not_more_active("
            f"on_mean={on_mean_rud},off_mean={off_mean_rud},"
            f"on_max={on_max_rud},off_max={off_max_rud})"
        )
    if not sideslip_reduced_on:
        failure_reasons.append(
            f"coord_on_sideslip_not_reduced("
            f"on_rms={on_rms_beta},off_rms={off_rms_beta},"
            f"on_mean={on_mean_beta},off_mean={off_mean_beta})"
        )

    def _diff(a: Optional[float], b: Optional[float], digits: int = 5) -> Optional[float]:
        if a is None or b is None:
            return None
        return round(float(a) - float(b), digits)

    all_pass = (
        coord_on_pass
        and both_observable
        and rudder_more_active_on
        and sideslip_reduced_on
    )
    return {
        "mode": "coord_ablation",
        "parm_file": str(GLIDER_PARM),
        "coord_on_overrides": {},
        "coord_off_overrides": dict(
            COORD_OFF_PARAM_OVERRIDES if coord_off_overrides is None else coord_off_overrides
        ),
        "comparison": {
            "banked_samples": {
                "coord_on": on_turn.get("banked_samples"),
                "coord_off": off_turn.get("banked_samples"),
            },
            "banked_beta_samples": {
                "coord_on": on_turn.get("banked_beta_samples"),
                "coord_off": off_turn.get("banked_beta_samples"),
            },
            "banked_beta_coverage": {
                "coord_on": on_turn.get("banked_beta_coverage"),
                "coord_off": off_turn.get("banked_beta_coverage"),
            },
            "banked_mean_abs_rudder_rad": {
                "coord_on": on_mean_rud,
                "coord_off": off_mean_rud,
                "delta_on_minus_off": _diff(on_mean_rud, off_mean_rud, 5),
            },
            "banked_max_abs_rudder_rad": {
                "coord_on": on_max_rud,
                "coord_off": off_max_rud,
                "delta_on_minus_off": _diff(on_max_rud, off_max_rud, 5),
            },
            "banked_rms_beta_deg": {
                "coord_on": on_rms_beta,
                "coord_off": off_rms_beta,
                "delta_off_minus_on": _diff(off_rms_beta, on_rms_beta, 3),
            },
            "banked_mean_abs_beta_deg": {
                "coord_on": on_mean_beta,
                "coord_off": off_mean_beta,
                "delta_off_minus_on": _diff(off_mean_beta, on_mean_beta, 3),
            },
            "banked_max_abs_beta_deg": {
                "coord_on": on_max_beta,
                "coord_off": off_max_beta,
                "delta_off_minus_on": _diff(off_max_beta, on_max_beta, 3),
            },
            "banked_mean_abs_ay_mps2": {
                "coord_on": on_mean_ay,
                "coord_off": off_mean_ay,
                "delta_off_minus_on": _diff(off_mean_ay, on_mean_ay, 4),
            },
        },
        "checks": {
            "coord_on_pass": coord_on_pass,
            "both_observable": both_observable,
            "rudder_more_active_on": rudder_more_active_on,
            "sideslip_reduced_on": sideslip_reduced_on,
            "failure_reasons": failure_reasons,
        },
        "coord_on": coord_on,
        "coord_off": coord_off,
        "all_pass": all_pass,
    }


def run_coord_ablation(
    timeout_s: float = 240.0,
    target_alt_m: float = 80.0,
    glide_settle_s: float = 10.0,
    glide_sample_s: float = 20.0,
    loiter_glide_s: float = 10.0,
    speedup: float = 1.0,
) -> Dict[str, Any]:
    """Run paired serial SITL flights: active rudder coordination ON vs OFF."""
    print(
        "[coord_ablation] Running 1/2: coord_on (default gazebo-glider-advanced.parm)",
        file=sys.stderr,
        flush=True,
    )
    coord_on = run_sitl_flight(
        timeout_s=timeout_s,
        target_alt_m=target_alt_m,
        glide_settle_s=glide_settle_s,
        glide_sample_s=glide_sample_s,
        loiter_glide_s=loiter_glide_s,
        speedup=speedup,
    )
    # Allow TCP 5760 / UDP JSON FDM ports to release cleanly between serial runs.
    time.sleep(2.0)
    print(
        f"[coord_ablation] Running 2/2: coord_off ({COORD_OFF_PARAM_OVERRIDES})",
        file=sys.stderr,
        flush=True,
    )
    coord_off = run_sitl_flight(
        timeout_s=timeout_s,
        target_alt_m=target_alt_m,
        glide_settle_s=glide_settle_s,
        glide_sample_s=glide_sample_s,
        loiter_glide_s=loiter_glide_s,
        speedup=speedup,
        param_overrides=COORD_OFF_PARAM_OVERRIDES,
    )
    return evaluate_coord_ablation(
        coord_on, coord_off, coord_off_overrides=COORD_OFF_PARAM_OVERRIDES
    )


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Static 0g & SITL verification for glider_advanced_with_ardupilot."
    )
    parser.add_argument(
        "--mode",
        choices=("static", "sitl", "coord_ablation"),
        default="static",
        help=(
            "Test mode: 'static' (0g headless Gazebo, no SITL), 'sitl', "
            "or 'coord_ablation' (paired rudder coordination ON vs OFF)."
        ),
    )
    parser.add_argument(
        "--json-out",
        type=Path,
        default=None,
        help="Optional path to write structured JSON report.",
    )
    parser.add_argument("--timeout-s", type=float, default=240.0)
    parser.add_argument("--target-alt-m", type=float, default=80.0)
    parser.add_argument("--glide-settle-s", type=float, default=10.0)
    parser.add_argument("--glide-sample-s", type=float, default=20.0)
    parser.add_argument("--loiter-glide-s", type=float, default=10.0)
    parser.add_argument("--speedup", type=float, default=1.0)
    parser.add_argument(
        "--kff-rddrmix",
        type=float,
        default=None,
        help="Optional KFF_RDDRMIX override for --mode sitl.",
    )
    args = parser.parse_args(argv)

    if args.mode == "static":
        report = run_static_checks()
    elif args.mode == "coord_ablation":
        report = run_coord_ablation(
            timeout_s=args.timeout_s,
            target_alt_m=args.target_alt_m,
            glide_settle_s=args.glide_settle_s,
            glide_sample_s=args.glide_sample_s,
            loiter_glide_s=args.loiter_glide_s,
            speedup=args.speedup,
        )
    else:
        report = run_sitl_flight(
            timeout_s=args.timeout_s,
            target_alt_m=args.target_alt_m,
            glide_settle_s=args.glide_settle_s,
            glide_sample_s=args.glide_sample_s,
            loiter_glide_s=args.loiter_glide_s,
            speedup=args.speedup,
            kff_rddrmix_override=args.kff_rddrmix,
        )

    out_text = json.dumps(report, indent=2)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(out_text + "\n", encoding="utf-8")

    print(out_text)
    return 0 if report.get("all_pass", False) else 1


if __name__ == "__main__":
    raise SystemExit(main())
