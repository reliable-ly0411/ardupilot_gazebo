#!/usr/bin/env python3
"""Static 0g wind-tunnel & ArduPlane SITL verification for zephyr_advanced_with_ardupilot.

Modes:
  --mode static
      Runs isolated-partition 0g headless Gazebo Jetty checks on the exact
      AdvancedLiftDragPropwashPlugin block from
      `models/zephyr_advanced_with_ardupilot/model.sdf` (NO SITL required),
      with native `JointStatePublisher` cross-check (`|joint - actual| < 1e-4 rad`):
        1. Symmetric pitch-up       (left=+0.25, right=+0.25 rad, TE UP)   -> My > 0, |Mx| < 1e-3
        2. Symmetric pitch-down     (left=-0.25, right=-0.25 rad, TE DOWN) -> My < 0, |Mx| < 1e-3
        3. Differential roll-right  (left=-0.25, right=+0.25 rad)          -> Mx > 0, |My_delta| < 1e-3
        4. Pusher H-force check     (V=16 m/s, alpha=+15 deg, u=0.8 vs 0)
                                    -> dMy_H < 0, matching -0.13770 * |F_H| (< 1e-4 N*m)
        5. Low-speed high-AoA 3-pt  (V=10 m/s, alpha=22 deg; 0, +0.35, -0.35 rad)
                                    -> D_total > 0 for all 3, dMy(+0.35) > 0, dMy(-0.35) < 0, finite
        6. Cruise-trim static pitch stability about true composite CG (1.901 kg):
                                    V=16 m/s, alpha = 0.54, 1.54, 2.54 deg, neutral elevons, T=0
                                    -> dM_CG/dalpha < 0 (~ -10.5 N*m/rad), matches aero_reference.py

  --mode sitl
      Launches `worlds/zephyr_advanced_runway.sdf` + ArduPlane SITL (`--model JSON`)
      with `config/gazebo-zephyr-advanced.parm`, executes RFC §8.2 flying-wing profile:
        EKF ready -> TAKEOFF -> arm -> climb 40 m -> LOITER (settle 8 s + sample 10 s)
        -> CRUISE (settle 2 s + sample 8 s) -> FBWA pull-up (2.0 s ch2=1750, ch3=1650)
        + neutral recovery (3.0 s ch2=1500, ch3=1500)
      Tracks per-phase `rx_delta`, `max_msg_age_s <= 5.0 s`, elevon saturation duration
      `< 0.5 s`, and LOITER/CRUISE elevon peak-to-peak stability.

Usage:
  python3 tests/aero/run_zephyr_advanced_test.py --mode static --json-out /tmp/p5_v2_zephyr_static.json
  python3 tests/aero/run_zephyr_advanced_test.py --mode sitl --json-out /tmp/p5_v2_zephyr_sitl.json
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

MODEL_SDF = REPO_ROOT / "models" / "zephyr_advanced_with_ardupilot" / "model.sdf"
WORLD_SDF = REPO_ROOT / "worlds" / "zephyr_advanced_runway.sdf"
ZEPHYR_PARM = REPO_ROOT / "config" / "gazebo-zephyr-advanced.parm"

STATUS_TOPIC = "/model/zephyr_advanced/aero_propwash/status"
JOINT_STATE_TOPIC = "/zephyr_static/joint_state"
CMD_FLAP_LEFT_TOPIC = "/zephyr_advanced/cmd_flap_left"
CMD_FLAP_RIGHT_TOPIC = "/zephyr_advanced/cmd_flap_right"
CMD_THROTTLE_TOPIC = "/zephyr_advanced/cmd_throttle"

EXPECTED_PROPELLERS = ("pusher_prop",)
ELEVON_NAMES = ("zephyr::flap_left_joint", "zephyr::flap_right_joint")
SITL_PHASES = (
    "pre_arm",
    "takeoff_climb",
    "loiter",
    "cruise",
    "fbwa_pullup",
    "fbwa_recover",
)
ACTIVE_SITL_PHASES = (
    "takeoff_climb",
    "loiter",
    "cruise",
    "fbwa_pullup",
    "fbwa_recover",
)
STATUS_RATE_HZ = 20.0
ZEPHYR_ALPHA_STALL_DEG = round(math.degrees(0.34), 2)
ELEVON_SAT_THRESHOLD_RAD = 0.50

STATIC_WORLD_NAME = "zephyr_static_bench"
DT = 0.001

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

    def current_step(self) -> int:
        with self._lock:
            return self._max_step

    def close(self) -> None:
        _kill_proc(self.proc)
        self._thread.join(timeout=1.5)


class JointStateStream:
    """Thread-safe native Gazebo JointState subscriber indexed by simulation ms."""

    def __init__(self, gz_bin: str, env: Dict[str, str], topic: str) -> None:
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._by_ms: Dict[int, Dict[str, float]] = {}
        self._max_ms: int = 0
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
                stamp = msg.get("header", {}).get("stamp", {})
                sec = int(stamp.get("sec", 0))
                nsec = int(stamp.get("nsec", 0))
                ms = int(round((sec * 1_000_000_000 + nsec) / 1_000_000))
                angles: Dict[str, float] = {}
                for j in msg.get("joint", []):
                    jname = str(j.get("name", ""))
                    if jname:
                        angles[jname] = float(j.get("axis1", {}).get("position", 0.0))
            except Exception:
                continue
            with self._cond:
                self._by_ms[ms] = angles
                if ms > self._max_ms:
                    self._max_ms = ms
                self._cond.notify_all()

    def wait_for_ms(self, target_ms: int, timeout_s: float = 10.0) -> Dict[str, float]:
        deadline = time.monotonic() + timeout_s
        with self._cond:
            while self._max_ms < target_ms:
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    raise TimeoutError(
                        f"Timed out waiting for joint_state ms>={target_ms} "
                        f"(max_ms={self._max_ms})"
                    )
                self._cond.wait(timeout=rem)
            if target_ms in self._by_ms:
                return dict(self._by_ms[target_ms])
            # Fallback to closest available ms
            closest = min(self._by_ms.keys(), key=lambda k: abs(k - target_ms))
            return dict(self._by_ms[closest])

    def close(self) -> None:
        _kill_proc(self.proc)
        self._thread.join(timeout=1.5)


# ---------------------------------------------------------------------------
# Static 0g wind-tunnel bench (NO SITL)
# ---------------------------------------------------------------------------

def _load_zephyr_propwash_plugin() -> ET.Element:
    tree = ET.parse(str(MODEL_SDF))
    root = tree.getroot()
    for p in root.iter("plugin"):
        if p.attrib.get("filename") == "AdvancedLiftDragPropwashPlugin":
            return copy.deepcopy(p)
    raise RuntimeError(
        f"Could not find AdvancedLiftDragPropwashPlugin in {MODEL_SDF}"
    )


def _wind_world_for_zephyr_zero_pose(v_inf: float, alpha_deg: float) -> Tuple[float, float, float]:
    """Compute world wind vector for zephyr::wing at pose (0,0,0,0,0,0).

    For zephyr::wing (<forward>=0 -1 0, <upward>=0 0 1):
      bx_world = (0, -1, 0), by_world = (-1, 0, 0), bz_world = (0, 0, -1).
    Desired v_air_frd = (V cos a, 0, V sin a):
      v_air_world = (0, -V cos a, -V sin a).
    With body fixed at zero velocity (v_air_world = -wind_world):
      wind_world = (0, +V cos a, +V sin a).
    """
    a_rad = math.radians(alpha_deg)
    return (0.0, v_inf * math.cos(a_rad), v_inf * math.sin(a_rad))


def _build_static_bench_sdf(v_inf: float, alpha_deg: float) -> str:
    plugin_el = _load_zephyr_propwash_plugin()
    # Publish every step during deterministic paused stepping.
    _set_or_add(plugin_el, "status_rate_hz", "0.0")
    plugin_xml = ET.tostring(plugin_el, encoding="unicode")

    wx, wy, wz = _wind_world_for_zephyr_zero_pose(v_inf, alpha_deg)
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
    <model name="zephyr_static_bench">
      <pose>0 0 0 0 0 0</pose>
      <include>
        <uri>model://zephyr</uri>
        <plugin filename="gz-sim-joint-state-publisher-system"
                name="gz::sim::systems::JointStatePublisher">
          <topic>{JOINT_STATE_TOPIC}</topic>
        </plugin>
      </include>
      <joint name="world_lock" type="fixed">
        <parent>world</parent>
        <child>zephyr::wing</child>
      </joint>
      {plugin_xml}
    </model>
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
    ) -> None:
        self.gz_bin = gz_bin
        self.v_inf = v_inf
        self.alpha_deg = alpha_deg
        self.partition = f"zephyr-static-{os.getpid()}-{uuid.uuid4().hex[:8]}"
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
        self._tmpdir = tempfile.TemporaryDirectory(prefix="ap_zephyr_static_")
        tmp = Path(self._tmpdir.name)
        sdf_path = tmp / "zephyr_static.sdf"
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

        _wait_for_topics(
            self.gz_bin, self.env, [STATUS_TOPIC, JOINT_STATE_TOPIC], timeout_s=12.0
        )
        self._stream = StatusStream(self.gz_bin, self.env, STATUS_TOPIC)
        self._js_stream = JointStateStream(self.gz_bin, self.env, JOINT_STATE_TOPIC)
        time.sleep(0.5)
        _gz_step(self.gz_bin, self.env, STATIC_WORLD_NAME, 1)
        st_init = self._stream.wait_for_step(1, timeout_s=10.0)
        self._step_count = int(st_init["sim_step"])
        return self

    def command_and_settle(
        self,
        left_rad: float = 0.0,
        right_rad: float = 0.0,
        throttle: Optional[float] = None,
        settle_steps: int = 450,
    ) -> Dict[str, Any]:
        assert self._stream is not None
        _gz_pub_double(self.gz_bin, self.env, CMD_FLAP_LEFT_TOPIC, left_rad)
        _gz_pub_double(self.gz_bin, self.env, CMD_FLAP_RIGHT_TOPIC, right_rad)
        if throttle is not None:
            _gz_pub_double(self.gz_bin, self.env, CMD_THROTTLE_TOPIC, throttle)
        time.sleep(0.05)

        target_step = self._step_count + settle_steps
        if throttle is not None and settle_steps > 250:
            half = settle_steps // 2
            rem = settle_steps - half
            _gz_step(self.gz_bin, self.env, STATIC_WORLD_NAME, half)
            _gz_pub_double(self.gz_bin, self.env, CMD_THROTTLE_TOPIC, throttle, repeats=2)
            time.sleep(0.05)
            _gz_step(self.gz_bin, self.env, STATIC_WORLD_NAME, rem)
        else:
            _gz_step(self.gz_bin, self.env, STATIC_WORLD_NAME, settle_steps)

        st = self._stream.wait_for_step(target_step, timeout_s=10.0)
        self._step_count = int(st["sim_step"])
        return st

    def joint_positions_for_status(self, st: Dict[str, Any]) -> Dict[str, float]:
        assert self._js_stream is not None
        ms = int(round(float(st["sim_time_s"]) * 1000.0))
        return self._js_stream.wait_for_ms(ms, timeout_s=8.0)

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._js_stream is not None:
            self._js_stream.close()
        if self._stream is not None:
            self._stream.close()
        _kill_proc(self._sim_proc)
        if self._tmpdir is not None:
            self._tmpdir.cleanup()


def _extract_flap_joint_angles(js_map: Dict[str, float]) -> Tuple[float, float]:
    """Extract (flap_left_joint, flap_right_joint) from native JointState map."""
    def _lookup(short_name: str) -> float:
        for k, v in js_map.items():
            if k == short_name or k.endswith("::" + short_name):
                return float(v)
        raise KeyError(f"Joint {short_name!r} not found in native joint_state: {list(js_map)}")

    return _lookup("flap_left_joint"), _lookup("flap_right_joint")


def run_static_checks() -> Dict[str, Any]:
    gz_bin = gz_env.resolve_gz_bin()
    plugin_path, base_env = gz_env.resolve_plugin_env(
        gz_env.DEFAULT_PROPWASH_PLUGIN, required=True
    )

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

    # Checks 1-3: V=16 m/s, alpha=0 deg, unified +rad = TE UP convention
    # Cross-check actuator telemetry against native JointStatePublisher (< 1e-4 rad)
    with StaticBenchSession(gz_bin, base_env, v_inf=16.0, alpha_deg=0.0) as bench:
        st_neutral = bench.command_and_settle(left_rad=0.0, right_rad=0.0, settle_steps=50)
        mx_0, my_0, mz_0 = [float(x) for x in st_neutral["total_torque_frd"]]

        # 1. Symmetric pitch-up (left=+0.25, right=+0.25 rad, physical TE UP -> My > 0)
        st_up = bench.command_and_settle(left_rad=0.25, right_rad=0.25, settle_steps=450)
        js_l_up, js_r_up = _extract_flap_joint_angles(bench.joint_positions_for_status(st_up))
        mx_up, my_up, mz_up = [float(x) for x in st_up["total_torque_frd"]]
        cs_l_up = _surface_by_name(st_up, "zephyr::flap_left_joint")
        cs_r_up = _surface_by_name(st_up, "zephyr::flap_right_joint")
        act_l_up = float(cs_l_up["actual_rad"])
        act_r_up = float(cs_r_up["actual_rad"])
        js_err_1 = max(abs(js_l_up - act_l_up), abs(js_r_up - act_r_up))
        pass_1 = (
            my_up > 0.0
            and abs(mx_up) < 1e-3
            and abs(act_l_up - 0.25) < 1e-3
            and abs(act_r_up - 0.25) < 1e-3
            and js_err_1 < 1e-4
        )
        checks["1_symmetric_pitch_up"] = {
            "pass": pass_1,
            "v_inf_mps": 16.0,
            "alpha_deg": 0.0,
            "cmd_left_rad": 0.25,
            "cmd_right_rad": 0.25,
            "actual_left_rad": round(act_l_up, 6),
            "actual_right_rad": round(act_r_up, 6),
            "joint_state_left_rad": round(js_l_up, 6),
            "joint_state_right_rad": round(js_r_up, 6),
            "max_joint_vs_actual_err_rad": float(f"{js_err_1:.3e}"),
            "Mx_Nm": round(mx_up, 6),
            "My_Nm": round(my_up, 6),
            "Mz_Nm": round(mz_up, 6),
        }

        # 2. Symmetric pitch-down (left=-0.25, right=-0.25 rad, physical TE DOWN -> My < 0)
        st_dn = bench.command_and_settle(left_rad=-0.25, right_rad=-0.25, settle_steps=500)
        js_l_dn, js_r_dn = _extract_flap_joint_angles(bench.joint_positions_for_status(st_dn))
        mx_dn, my_dn, mz_dn = [float(x) for x in st_dn["total_torque_frd"]]
        cs_l_dn = _surface_by_name(st_dn, "zephyr::flap_left_joint")
        cs_r_dn = _surface_by_name(st_dn, "zephyr::flap_right_joint")
        act_l_dn = float(cs_l_dn["actual_rad"])
        act_r_dn = float(cs_r_dn["actual_rad"])
        js_err_2 = max(abs(js_l_dn - act_l_dn), abs(js_r_dn - act_r_dn))
        pass_2 = (
            my_dn < 0.0
            and abs(mx_dn) < 1e-3
            and abs(act_l_dn - (-0.25)) < 1e-3
            and abs(act_r_dn - (-0.25)) < 1e-3
            and js_err_2 < 1e-4
        )
        checks["2_symmetric_pitch_down"] = {
            "pass": pass_2,
            "v_inf_mps": 16.0,
            "alpha_deg": 0.0,
            "cmd_left_rad": -0.25,
            "cmd_right_rad": -0.25,
            "actual_left_rad": round(act_l_dn, 6),
            "actual_right_rad": round(act_r_dn, 6),
            "joint_state_left_rad": round(js_l_dn, 6),
            "joint_state_right_rad": round(js_r_dn, 6),
            "max_joint_vs_actual_err_rad": float(f"{js_err_2:.3e}"),
            "Mx_Nm": round(mx_dn, 6),
            "My_Nm": round(my_dn, 6),
            "Mz_Nm": round(mz_dn, 6),
        }

        # 3. Differential roll-right (left=-0.25 TE DOWN, right=+0.25 TE UP -> Mx > 0)
        st_rr = bench.command_and_settle(left_rad=-0.25, right_rad=0.25, settle_steps=500)
        js_l_rr, js_r_rr = _extract_flap_joint_angles(bench.joint_positions_for_status(st_rr))
        mx_rr, my_rr, mz_rr = [float(x) for x in st_rr["total_torque_frd"]]
        my_delta_rr = my_rr - my_0
        cs_l_rr = _surface_by_name(st_rr, "zephyr::flap_left_joint")
        cs_r_rr = _surface_by_name(st_rr, "zephyr::flap_right_joint")
        act_l_rr = float(cs_l_rr["actual_rad"])
        act_r_rr = float(cs_r_rr["actual_rad"])
        js_err_3 = max(abs(js_l_rr - act_l_rr), abs(js_r_rr - act_r_rr))
        pass_3 = (
            mx_rr > 0.0
            and abs(my_delta_rr) < 1e-3
            and abs(act_l_rr - (-0.25)) < 1e-3
            and abs(act_r_rr - 0.25) < 1e-3
            and js_err_3 < 1e-4
        )
        checks["3_differential_roll_right"] = {
            "pass": pass_3,
            "v_inf_mps": 16.0,
            "alpha_deg": 0.0,
            "cmd_left_rad": -0.25,
            "cmd_right_rad": 0.25,
            "actual_left_rad": round(act_l_rr, 6),
            "actual_right_rad": round(act_r_rr, 6),
            "joint_state_left_rad": round(js_l_rr, 6),
            "joint_state_right_rad": round(js_r_rr, 6),
            "max_joint_vs_actual_err_rad": float(f"{js_err_3:.3e}"),
            "Mx_Nm": round(mx_rr, 6),
            "My_neutral_Nm": round(my_0, 6),
            "My_Nm": round(my_rr, 6),
            "My_delta_Nm": round(my_delta_rr, 6),
            "Mz_Nm": round(mz_rr, 6),
        }

    # Check 4: Pusher H-force stabilizing check (V=16 m/s, alpha=+15 deg, u=0.8 vs u=0)
    # Propeller disk at (0, 0.07, 0.008), cp aligned to true composite CG at (0, -0.0677, 0):
    # lever_frd = (-0.13770, 0.0, -0.008) m.
    # Propulsion pitching moment about cp/CG:
    #   My_prop = lever_z * T_eff - lever_x * F_H_z = -0.008 * T_eff - 0.13770 * |F_H|.
    with StaticBenchSession(gz_bin, base_env, v_inf=16.0, alpha_deg=15.0) as bench:
        st_u0 = bench.command_and_settle(
            left_rad=0.0, right_rad=0.0, throttle=0.0, settle_steps=50
        )
        st_u8 = bench.command_and_settle(
            left_rad=0.0, right_rad=0.0, throttle=0.8, settle_steps=500
        )
        my_u0 = float(st_u0["total_torque_frd"][1])
        my_u8 = float(st_u8["total_torque_frd"][1])
        dmy_total = my_u8 - my_u0

        prop_diag = st_u8["propellers"][0]
        t_eff = float(prop_diag["effective_thrust_N"])
        cmd_timed_out = bool(prop_diag["cmd_timed_out"])
        prop_f = [float(x) for x in st_u8["propulsion_force_frd"]]
        prop_m = [float(x) for x in st_u8["propulsion_torque_frd"]]

        rho = 1.2041
        radius = 0.12
        k_m = 0.20
        v_perp = 16.0 * math.sin(math.radians(15.0))
        fh_mag_expected = k_m * math.sqrt(rho * math.pi * radius * radius * t_eff) * v_perp
        fh_mag_sim = abs(prop_f[2])

        lever_x_aft = 0.13770
        lever_z_frd = -0.008
        dmy_h_sim = dmy_total - (lever_z_frd * t_eff)
        dmy_h_expected = -lever_x_aft * fh_mag_expected
        dmy_h_err = abs(dmy_h_sim - dmy_h_expected)

        pass_4 = (
            not cmd_timed_out
            and t_eff > 1.0
            and prop_f[2] < 0.0
            and dmy_total < 0.0
            and dmy_h_sim < 0.0
            and abs(fh_mag_sim - fh_mag_expected) < 1e-4
            and dmy_h_err < 1e-4
        )
        checks["4_pusher_h_force_stabilizing"] = {
            "pass": pass_4,
            "v_inf_mps": 16.0,
            "alpha_deg": 15.0,
            "throttle_cmd": 0.8,
            "lever_x_aft_m": lever_x_aft,
            "cmd_timed_out": cmd_timed_out,
            "effective_thrust_N": round(t_eff, 6),
            "F_H_sim_N": round(fh_mag_sim, 6),
            "F_H_expected_N": round(fh_mag_expected, 6),
            "My_u0_Nm": round(my_u0, 6),
            "My_u08_Nm": round(my_u8, 6),
            "dMy_total_Nm": round(dmy_total, 6),
            "prop_My_Nm": round(prop_m[1], 6),
            "dMy_H_sim_Nm": round(dmy_h_sim, 6),
            "dMy_H_expected_Nm": round(dmy_h_expected, 6),
            "dMy_H_abs_err_Nm": round(dmy_h_err, 9),
        }

    # Check 5: Low-speed high-AoA 3-point check (V=10 m/s, alpha=22 deg; 0, +0.35, -0.35 rad)
    with StaticBenchSession(gz_bin, base_env, v_inf=10.0, alpha_deg=22.0) as bench:
        a_rad = math.radians(22.0)

        def _drag_lift(st: Dict[str, Any]) -> Tuple[float, float]:
            fx, _, fz = [float(x) for x in st["total_force_frd"]]
            d_val = -(fx * math.cos(a_rad) + fz * math.sin(a_rad))
            l_val = -(-fx * math.sin(a_rad) + fz * math.cos(a_rad))
            return d_val, l_val

        st_neu = bench.command_and_settle(left_rad=0.0, right_rad=0.0, throttle=0.0, settle_steps=100)
        st_up = bench.command_and_settle(left_rad=0.35, right_rad=0.35, throttle=0.0, settle_steps=500)
        st_dn = bench.command_and_settle(left_rad=-0.35, right_rad=-0.35, throttle=0.0, settle_steps=500)

        d_neu, l_neu = _drag_lift(st_neu)
        d_up, l_up = _drag_lift(st_up)
        d_dn, l_dn = _drag_lift(st_dn)

        my_neu = float(st_neu["total_torque_frd"][1])
        my_up_hi = float(st_up["total_torque_frd"][1])
        my_dn_hi = float(st_dn["total_torque_frd"][1])
        dmy_up_hi = my_up_hi - my_neu
        dmy_dn_hi = my_dn_hi - my_neu

        cs_l_up = _surface_by_name(st_up, "zephyr::flap_left_joint")
        cs_r_up = _surface_by_name(st_up, "zephyr::flap_right_joint")
        cs_l_dn = _surface_by_name(st_dn, "zephyr::flap_left_joint")
        cs_r_dn = _surface_by_name(st_dn, "zephyr::flap_right_joint")

        telemetry_finite = _all_finite(st_neu) and _all_finite(st_up) and _all_finite(st_dn)
        pass_5 = (
            d_neu > 0.0
            and d_up > 0.0
            and d_dn > 0.0
            and dmy_up_hi > 0.0
            and dmy_dn_hi < 0.0
            and telemetry_finite
            and abs(float(cs_l_up["actual_rad"]) - 0.35) < 1e-3
            and abs(float(cs_r_up["actual_rad"]) - 0.35) < 1e-3
            and abs(float(cs_l_dn["actual_rad"]) - (-0.35)) < 1e-3
            and abs(float(cs_r_dn["actual_rad"]) - (-0.35)) < 1e-3
        )
        checks["5_low_speed_high_aoa_pullup"] = {
            "pass": pass_5,
            "v_inf_mps": 10.0,
            "alpha_deg": 22.0,
            "neutral": {
                "cmd_rad": 0.0,
                "D_total_N": round(d_neu, 6),
                "L_total_N": round(l_neu, 6),
                "My_Nm": round(my_neu, 6),
            },
            "pullup": {
                "cmd_rad": 0.35,
                "actual_left_rad": round(float(cs_l_up["actual_rad"]), 6),
                "actual_right_rad": round(float(cs_r_up["actual_rad"]), 6),
                "D_total_N": round(d_up, 6),
                "L_total_N": round(l_up, 6),
                "My_Nm": round(my_up_hi, 6),
                "dMy_vs_neutral_Nm": round(dmy_up_hi, 6),
            },
            "pushdown": {
                "cmd_rad": -0.35,
                "actual_left_rad": round(float(cs_l_dn["actual_rad"]), 6),
                "actual_right_rad": round(float(cs_r_dn["actual_rad"]), 6),
                "D_total_N": round(d_dn, 6),
                "L_total_N": round(l_dn, 6),
                "My_Nm": round(my_dn_hi, 6),
                "dMy_vs_neutral_Nm": round(dmy_dn_hi, 6),
            },
            "telemetry_finite": telemetry_finite,
        }

    # Check 6: Cruise-trim static pitch stability about true composite CG (1.901 kg)
    # V = 16 m/s, alpha = 0.54, 1.54, 2.54 deg (alpha_trim +- 1 deg), neutral elevons, T = 0
    params_z = ar.load_aero_params_from_sdf(MODEL_SDF)
    iner_z = ar.load_composite_inertial_from_sdf(MODEL_SDF)
    R_frd_z = ar.frd_rotation_from_link(params_z.forward, params_z.upward)
    cp_frd_z = R_frd_z @ params_z.cp
    assert iner_z.cg_frd is not None
    cg_frd_z = iner_z.cg_frd
    arm_cp_minus_cg_frd = cp_frd_z - cg_frd_z

    trim_alphas = (0.54, 1.54, 2.54)
    trim_points: List[Dict[str, Any]] = []
    max_ref_f_err = 0.0
    max_ref_m_err = 0.0
    for a_deg in trim_alphas:
        with StaticBenchSession(gz_bin, base_env, v_inf=16.0, alpha_deg=a_deg) as bench:
            st_a = bench.command_and_settle(
                left_rad=0.0, right_rad=0.0, throttle=0.0, settle_steps=50
            )
        f_gz = np.asarray(st_a["total_force_frd"], dtype=float)
        m_cp_gz = np.asarray(st_a["total_torque_frd"], dtype=float)
        m_cg_gz = m_cp_gz + np.cross(arm_cp_minus_cg_frd, f_gz)

        wx, wy, wz = _wind_world_for_zephyr_zero_pose(16.0, a_deg)
        ref_a = ar.compute_aero(
            params_z,
            iner_z,
            ar.AeroState(wind_world=np.array([wx, wy, wz], dtype=float)),
            upstream_alpha0_bug=False,
            enable_extensions=True,
        )
        f_err = float(np.max(np.abs(f_gz - ref_a.force_frd)))
        m_err = float(np.max(np.abs(m_cg_gz - ref_a.torque_cg_frd)))
        max_ref_f_err = max(max_ref_f_err, f_err)
        max_ref_m_err = max(max_ref_m_err, m_err)
        trim_points.append({
            "alpha_deg": a_deg,
            "F_gz_frd_N": [round(float(x), 6) for x in f_gz],
            "M_cp_gz_Nm": [round(float(x), 6) for x in m_cp_gz],
            "My_cg_gz_Nm": round(float(m_cg_gz[1]), 6),
            "My_cg_ref_Nm": round(float(ref_a.torque_cg_frd[1]), 6),
            "force_ref_err_N": float(f"{f_err:.3e}"),
            "torque_cg_ref_err_Nm": float(f"{m_err:.3e}"),
        })

    dmy_cg_dalpha = (
        trim_points[2]["My_cg_gz_Nm"] - trim_points[0]["My_cg_gz_Nm"]
    ) / math.radians(trim_alphas[2] - trim_alphas[0])
    dmy_cg_dalpha_ref = (
        trim_points[2]["My_cg_ref_Nm"] - trim_points[0]["My_cg_ref_Nm"]
    ) / math.radians(trim_alphas[2] - trim_alphas[0])
    my_cg_at_trim = trim_points[1]["My_cg_gz_Nm"]

    pass_6 = (
        dmy_cg_dalpha < -8.0
        and abs(my_cg_at_trim) < 0.20
        and max_ref_f_err < 1e-3
        and max_ref_m_err < 1e-3
        and abs(iner_z.mass - 1.901) < 1e-6
    )
    checks["6_cruise_trim_static_stability"] = {
        "pass": pass_6,
        "v_inf_mps": 16.0,
        "composite_mass_kg": round(float(iner_z.mass), 6),
        "cg_frd_m": [round(float(x), 6) for x in cg_frd_z],
        "cp_frd_m": [round(float(x), 6) for x in cp_frd_z],
        "My_cg_at_trim_Nm": round(float(my_cg_at_trim), 6),
        "dMy_cg_dalpha_Nm_per_rad": round(float(dmy_cg_dalpha), 6),
        "dMy_cg_dalpha_ref_Nm_per_rad": round(float(dmy_cg_dalpha_ref), 6),
        "max_ref_force_err_N": float(f"{max_ref_f_err:.3e}"),
        "max_ref_torque_cg_err_Nm": float(f"{max_ref_m_err:.3e}"),
        "points": trim_points,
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
# SITL closed-loop flight verification (RFC §8.2 complete flying-wing profile)
# ---------------------------------------------------------------------------

def _new_elevon_phase_entry() -> Dict[str, Any]:
    return {
        "sat_duration_s": 0.0,
        "min_actual_rad": None,
        "max_actual_rad": None,
    }


class ZephyrSitlStatusMonitor:
    """Monitors `<status_topic>` during closed-loop ArduPlane SITL flight,
    tracking per-phase observability, propulsion & elevon rx_delta,
    plugin-reported command freshness, saturation duration, steady-state
    elevon peak-to-peak stability, and per-phase AoA / sideslip telemetry."""

    def __init__(self, gz_bin: str, env: Dict[str, str], topic: str = STATUS_TOPIC) -> None:
        self._gz_bin = gz_bin
        self._env = env
        self._topic = topic
        self._proc: Optional[subprocess.Popen] = None
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._flight_phase: str = "pre_arm"
        self._in_loiter_sample: bool = False
        self._in_cruise_sample: bool = False
        self._obs = PhaseObservabilityTracker(
            expected_propellers=EXPECTED_PROPELLERS,
            expected_surfaces=ELEVON_NAMES,
            initial_phase="pre_arm",
        )

        self.status_msg_count: int = 0
        self.last_status_sim_time_s: float = 0.0
        self._prev_sim_t: Optional[float] = None

        self.prop_rx_count: int = 0
        self.max_effective_thrust_N: float = 0.0
        self.loiter_thrusts: List[float] = []
        self.cruise_thrusts: List[float] = []

        self._phase_alpha_deg: Dict[str, List[float]] = {ph: [] for ph in SITL_PHASES}
        self._phase_beta_deg: Dict[str, List[float]] = {ph: [] for ph in SITL_PHASES}

        self.elevons: Dict[str, Dict[str, Any]] = {}
        self._elevon_phases: Dict[str, Dict[str, Dict[str, Any]]] = {}
        self._elevon_loiter_vals: Dict[str, List[float]] = {}
        self._elevon_cruise_vals: Dict[str, List[float]] = {}
        for name in ELEVON_NAMES:
            self.elevons[name] = {
                "rx_count": 0,
                "max_abs_cmd_rad": 0.0,
                "max_abs_actual_rad": 0.0,
                "min_actual_rad": 0.0,
                "max_actual_rad": 0.0,
                "sat_duration_s": 0.0,
            }
            self._elevon_phases[name] = {
                ph: _new_elevon_phase_entry()
                for ph in SITL_PHASES
            }
            self._elevon_loiter_vals[name] = []
            self._elevon_cruise_vals[name] = []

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

    def set_flight_phase(self, phase: str, mav_sim_t: Optional[float] = None) -> None:
        with self._lock:
            if phase not in SITL_PHASES:
                return
            self._flight_phase = phase
            self._obs.set_phase(phase, mav_sim_t=mav_sim_t)

    def close_current_phase(self, mav_sim_t: Optional[float] = None) -> None:
        with self._lock:
            self._obs.close_phase(mav_sim_t=mav_sim_t)

    def set_loiter_sampling(self, active: bool) -> None:
        with self._lock:
            self._in_loiter_sample = active

    def set_cruise_sampling(self, active: bool) -> None:
        with self._lock:
            self._in_cruise_sample = active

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
                    self._obs.record_parse_error(self._flight_phase)
                continue

            with self._lock:
                self.status_msg_count += 1
                ph = self._flight_phase
                obs_frame = self._obs.record_frame(ph, st)
                sim_t = (
                    obs_frame.sim_time_s
                    if obs_frame.sim_time_s is not None
                    else self.last_status_sim_time_s
                )
                dt_s = (
                    max(0.0, sim_t - self._prev_sim_t)
                    if self._prev_sim_t is not None
                    else 0.0
                )
                self._prev_sim_t = sim_t
                self.last_status_sim_time_s = sim_t

                if obs_frame.alpha_rad is not None and ph in self._phase_alpha_deg:
                    self._phase_alpha_deg[ph].append(math.degrees(obs_frame.alpha_rad))
                if obs_frame.beta_rad is not None and ph in self._phase_beta_deg:
                    self._phase_beta_deg[ph].append(math.degrees(obs_frame.beta_rad))

                for p in st.get("propellers", []):
                    if not isinstance(p, dict):
                        continue
                    rx = p.get("rx_count", 0)
                    if isinstance(rx, int) and not isinstance(rx, bool) and rx > self.prop_rx_count:
                        self.prop_rx_count = rx

                if obs_frame.prop_valid and obs_frame.prop_thrust_sum_N is not None:
                    sum_t = obs_frame.prop_thrust_sum_N
                    if sum_t > self.max_effective_thrust_N:
                        self.max_effective_thrust_N = sum_t
                    if self._in_loiter_sample:
                        self.loiter_thrusts.append(sum_t)
                    if self._in_cruise_sample:
                        self.cruise_thrusts.append(sum_t)

                for cs in st.get("control_surfaces", []):
                    if not isinstance(cs, dict):
                        continue
                    cname = str(cs.get("name", ""))
                    if cname not in self.elevons:
                        continue
                    rec = self.elevons[cname]
                    e_ent = self._elevon_phases[cname][ph]

                    rx = cs.get("rx_count", 0)
                    if isinstance(rx, int) and not isinstance(rx, bool) and rx > rec["rx_count"]:
                        rec["rx_count"] = rx

                    cmd_raw = cs.get("cmd_rad")
                    act_raw = cs.get("actual_rad")
                    if (
                        isinstance(cmd_raw, (int, float))
                        and not isinstance(cmd_raw, bool)
                        and math.isfinite(float(cmd_raw))
                    ):
                        rec["max_abs_cmd_rad"] = max(rec["max_abs_cmd_rad"], abs(float(cmd_raw)))
                    if (
                        isinstance(act_raw, (int, float))
                        and not isinstance(act_raw, bool)
                        and math.isfinite(float(act_raw))
                    ):
                        act = float(act_raw)
                        rec["max_abs_actual_rad"] = max(rec["max_abs_actual_rad"], abs(act))
                        rec["min_actual_rad"] = min(rec["min_actual_rad"], act)
                        rec["max_actual_rad"] = max(rec["max_actual_rad"], act)

                        if e_ent["min_actual_rad"] is None or act < e_ent["min_actual_rad"]:
                            e_ent["min_actual_rad"] = act
                        if e_ent["max_actual_rad"] is None or act > e_ent["max_actual_rad"]:
                            e_ent["max_actual_rad"] = act

                        if abs(act) >= ELEVON_SAT_THRESHOLD_RAD:
                            rec["sat_duration_s"] += dt_s
                            e_ent["sat_duration_s"] += dt_s

                        if self._in_loiter_sample:
                            self._elevon_loiter_vals[cname].append(act)
                        if self._in_cruise_sample:
                            self._elevon_cruise_vals[cname].append(act)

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
            mean_loiter_t = (
                sum(self.loiter_thrusts) / len(self.loiter_thrusts)
                if self.loiter_thrusts
                else 0.0
            )
            mean_cruise_t = (
                sum(self.cruise_thrusts) / len(self.cruise_thrusts)
                if self.cruise_thrusts
                else 0.0
            )
            # Derive legacy prop_phases and elevons[*].phases directly from the
            # shared PhaseObservabilityTracker (single source of truth for rx_delta
            # and command age across all SITL_PHASES, including pre_arm).
            all_phases_obs = self._obs.evaluate(
                SITL_PHASES,
                status_rate_hz=STATUS_RATE_HZ,
                max_gap_limit_s=0.50,
                max_edge_gap_s=1.0,
                min_frames=5,
                max_cmd_age_s=1.0,
                require_prop_cmd_fresh=False,
                require_surface_cmd_fresh=False,
            )["phases"]
            prop_name = EXPECTED_PROPELLERS[0]
            prop_phase_summary: Dict[str, Dict[str, Any]] = {}
            for ph in SITL_PHASES:
                ph_obs = all_phases_obs[ph]
                p_obs = ph_obs["propellers"].get(prop_name)
                if p_obs is not None:
                    p_age = p_obs["max_cmd_age_s"]
                    prop_phase_summary[ph] = {
                        "samples": int(p_obs["present_frames"]),
                        "rx_start": p_obs["rx_start"],
                        "rx_end": p_obs["rx_end"],
                        "rx_delta": int(p_obs["rx_delta"]),
                        "max_msg_age_s": (
                            round(float(p_age), 3) if p_age is not None else None
                        ),
                    }
                else:
                    prop_phase_summary[ph] = {
                        "samples": 0,
                        "rx_start": None,
                        "rx_end": None,
                        "rx_delta": 0,
                        "max_msg_age_s": None,
                    }

            elevon_summary: Dict[str, Dict[str, Any]] = {}
            for name, v in self.elevons.items():
                ph_out: Dict[str, Dict[str, Any]] = {}
                for ph in SITL_PHASES:
                    ent = self._elevon_phases[name][ph]
                    s_obs = all_phases_obs[ph]["control_surfaces"].get(name)
                    min_a = ent["min_actual_rad"]
                    max_a = ent["max_actual_rad"]
                    p2p = (max_a - min_a) if (min_a is not None and max_a is not None) else None
                    if s_obs is not None:
                        s_age = s_obs["max_cmd_age_s"]
                        ph_out[ph] = {
                            "samples": int(s_obs["present_frames"]),
                            "rx_start": s_obs["rx_start"],
                            "rx_end": s_obs["rx_end"],
                            "rx_delta": int(s_obs["rx_delta"]),
                            "max_msg_age_s": (
                                round(float(s_age), 3) if s_age is not None else None
                            ),
                            "sat_duration_s": round(float(ent["sat_duration_s"]), 3),
                            "p2p_actual_rad": round(float(p2p), 5) if p2p is not None else None,
                        }
                    else:
                        ph_out[ph] = {
                            "samples": 0,
                            "rx_start": None,
                            "rx_end": None,
                            "rx_delta": 0,
                            "max_msg_age_s": None,
                            "sat_duration_s": round(float(ent["sat_duration_s"]), 3),
                            "p2p_actual_rad": round(float(p2p), 5) if p2p is not None else None,
                        }
                l_vals = self._elevon_loiter_vals[name]
                c_vals = self._elevon_cruise_vals[name]
                loiter_p2p = (max(l_vals) - min(l_vals)) if l_vals else None
                cruise_p2p = (max(c_vals) - min(c_vals)) if c_vals else None
                elevon_summary[name] = {
                    "rx_count": v["rx_count"],
                    "max_abs_cmd_rad": round(v["max_abs_cmd_rad"], 5),
                    "max_abs_actual_rad": round(v["max_abs_actual_rad"], 5),
                    "min_actual_rad": round(v["min_actual_rad"], 5),
                    "max_actual_rad": round(v["max_actual_rad"], 5),
                    "sat_duration_s": round(v["sat_duration_s"], 3),
                    "loiter_sample_p2p_rad": (
                        round(float(loiter_p2p), 5) if loiter_p2p is not None else None
                    ),
                    "cruise_sample_p2p_rad": (
                        round(float(cruise_p2p), 5) if cruise_p2p is not None else None
                    ),
                    "phases": ph_out,
                }

            phase_aero_summary: Dict[str, Dict[str, Any]] = {}
            for ph in SITL_PHASES:
                a_vals = self._phase_alpha_deg[ph]
                b_vals = self._phase_beta_deg[ph]
                phase_aero_summary[ph] = {
                    "alpha_samples": len(a_vals),
                    "mean_alpha_deg": (
                        round(sum(a_vals) / len(a_vals), 3) if a_vals else None
                    ),
                    "peak_alpha_deg": round(max(a_vals), 3) if a_vals else None,
                    "min_alpha_deg": round(min(a_vals), 3) if a_vals else None,
                    "beta_samples": len(b_vals),
                    "mean_abs_beta_deg": (
                        round(sum(abs(v) for v in b_vals) / len(b_vals), 3)
                        if b_vals
                        else None
                    ),
                    "max_abs_beta_deg": (
                        round(max(abs(v) for v in b_vals), 3) if b_vals else None
                    ),
                }

            return {
                "status_msg_count": self.status_msg_count,
                "last_status_sim_time_s": round(self.last_status_sim_time_s, 3),
                "prop_rx_count": self.prop_rx_count,
                "max_effective_thrust_N": round(self.max_effective_thrust_N, 4),
                "mean_loiter_thrust_N": round(mean_loiter_t, 4),
                "mean_cruise_thrust_N": round(mean_cruise_t, 4),
                "prop_phases": prop_phase_summary,
                "elevons": elevon_summary,
                "phase_aero": phase_aero_summary,
                "observability": obs_eval,
            }


def _send_rc_override(
    mav: Any,
    ch1: int = 0,
    ch2: int = 0,
    ch3: int = 0,
    ch4: int = 0,
) -> None:
    mav.mav.rc_channels_override_send(
        mav.target_system,
        mav.target_component,
        ch1, ch2, ch3, ch4,
        0, 0, 0, 0,
    )


def run_sitl_flight(
    timeout_s: float = 200.0,
    loiter_settle_s: float = 8.0,
    loiter_sample_s: float = 10.0,
    cruise_settle_s: float = 2.0,
    cruise_sample_s: float = 8.0,
    fbwa_pullup_s: float = 2.0,
    fbwa_recover_s: float = 3.0,
    target_alt_m: float = 40.0,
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

    partition = f"sitl-zephyr-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    env["GZ_PARTITION"] = partition
    res_prefix = f"{REPO_ROOT / 'models'}:{REPO_ROOT / 'worlds'}"
    existing_res = env.get("GZ_SIM_RESOURCE_PATH", "").strip()
    env["GZ_SIM_RESOURCE_PATH"] = (
        f"{res_prefix}:{existing_res}" if existing_res else res_prefix
    )

    with tempfile.TemporaryDirectory(prefix="ap_sitl_zephyr_") as tmpdir:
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
            world_to_run = tmp / "zephyr_advanced_runway_speedup.sdf"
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
        status_mon = ZephyrSitlStatusMonitor(gz_bin, env, STATUS_TOPIC)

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
                    "--defaults", f"{plane_parm},{ZEPHYR_PARM}",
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

            t_arm_sim: Optional[float] = None
            reached_target_alt_s: Optional[float] = None
            loiter_sample_start = 0.0
            cruise_sample_start = 0.0
            fbwa_pullup_start = 0.0
            fbwa_recover_start = 0.0
            fbwa_entry_pitch_deg = 0.0
            fbwa_entry_alt_m = 0.0

            loiter_samples: List[Dict[str, float]] = []
            cruise_samples: List[Dict[str, float]] = []
            fbwa_pullup_samples: List[Dict[str, float]] = []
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
                        status_mon.set_flight_phase("takeoff_climb", mav_sim_t=sim_t_now)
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
                            f"  [zephyr CLIMB t={sim_t_now:.1f}s] alt={rel_alt_m:.2f}m "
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
                        status_mon.set_flight_phase("loiter", mav_sim_t=sim_t_now)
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
                        status_mon.set_loiter_sampling(True)
                        phase = "LOITER_SAMPLE"
                elif phase == "LOITER_SAMPLE":
                    if msg is not None and msg.get_type() == "VFR_HUD":
                        loiter_samples.append({
                            "sim_t_s": sim_t_now,
                            "rel_alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "throttle_pct": throttle_pct,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                        })
                    if sim_t_now >= loiter_sample_start + loiter_sample_s:
                        status_mon.set_loiter_sampling(False)
                        phase = "SWITCH_CRUISE"
                        last_cmd_wall = 0.0
                        last_rc_wall = 0.0
                elif phase == "SWITCH_CRUISE":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1450, ch4=1500)
                        last_rc_wall = now_wall
                    if custom_mode == cruise_mode_id:
                        status_mon.set_flight_phase("cruise", mav_sim_t=sim_t_now)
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
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1450, ch4=1500)
                        last_rc_wall = now_wall
                    if sim_t_now >= cruise_sample_start:
                        status_mon.set_cruise_sampling(True)
                        phase = "CRUISE_SAMPLE"
                elif phase == "CRUISE_SAMPLE":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1450, ch4=1500)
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
                        status_mon.set_cruise_sampling(False)
                        phase = "SWITCH_FBWA"
                        last_cmd_wall = 0.0
                        last_rc_wall = 0.0
                elif phase == "SWITCH_FBWA":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1500, ch4=1500)
                        last_rc_wall = now_wall
                    if custom_mode == fbwa_mode_id:
                        status_mon.set_flight_phase("fbwa_pullup", mav_sim_t=sim_t_now)
                        fbwa_pullup_start = sim_t_now
                        fbwa_entry_pitch_deg = pitch_deg
                        fbwa_entry_alt_m = rel_alt_m
                        _send_rc_override(mav, ch1=1500, ch2=1750, ch3=1650, ch4=1500)
                        last_rc_wall = now_wall
                        phase = "FBWA_PULLUP"
                    elif now_wall - last_cmd_wall > 1.0:
                        mav.mav.set_mode_send(
                            mav.target_system,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            fbwa_mode_id,
                        )
                        last_cmd_wall = now_wall
                elif phase == "FBWA_PULLUP":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1750, ch3=1650, ch4=1500)
                        last_rc_wall = now_wall
                    if msg is not None and msg.get_type() == "VFR_HUD":
                        fbwa_pullup_samples.append({
                            "sim_t_s": sim_t_now,
                            "rel_alt_m": rel_alt_m,
                            "airspeed_mps": airspeed_mps,
                            "throttle_pct": throttle_pct,
                            "roll_deg": roll_deg,
                            "pitch_deg": pitch_deg,
                        })
                    if sim_t_now >= fbwa_pullup_start + fbwa_pullup_s:
                        fbwa_recover_start = sim_t_now
                        status_mon.set_flight_phase("fbwa_recover", mav_sim_t=sim_t_now)
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1500, ch4=1500)
                        last_rc_wall = now_wall
                        phase = "FBWA_RECOVER"
                elif phase == "FBWA_RECOVER":
                    if now_wall - last_rc_wall > 0.1:
                        _send_rc_override(mav, ch1=1500, ch2=1500, ch3=1500, ch4=1500)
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
                        status_mon.close_current_phase(mav_sim_t=sim_t_now)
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

    def _agg_samples(samples: List[Dict[str, float]]) -> Dict[str, Any]:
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

    loiter_m = _agg_samples(loiter_samples)
    cruise_m = _agg_samples(cruise_samples)
    pullup_m = _agg_samples(fbwa_pullup_samples)
    recover_m = _agg_samples(fbwa_recover_samples)

    recover_final_pitch = (
        round(fbwa_recover_samples[-1]["pitch_deg"], 2) if fbwa_recover_samples else 0.0
    )
    recover_final_roll = (
        round(fbwa_recover_samples[-1]["roll_deg"], 2) if fbwa_recover_samples else 0.0
    )
    recover_final_alt = (
        round(fbwa_recover_samples[-1]["rel_alt_m"], 3) if fbwa_recover_samples else 0.0
    )
    pullup_pitch_delta = round(pullup_m["max_pitch_deg"] - fbwa_entry_pitch_deg, 2)
    pullup_alt_gain = round(pullup_m["max_alt_m"] - fbwa_entry_alt_m, 3)

    phase_aero = status_summary.get("phase_aero", {})
    pullup_aero = phase_aero.get("fbwa_pullup", {})
    recover_aero = phase_aero.get("fbwa_recover", {})
    pullup_m = {**pullup_m, **pullup_aero}
    recover_m = {**recover_m, **recover_aero}

    pullup_peak_alpha_deg = pullup_aero.get("peak_alpha_deg")
    reached_high_aoa_regime = bool(
        pullup_peak_alpha_deg is not None and pullup_peak_alpha_deg >= 12.0
    )

    # ---- 1. Observability checks ----
    observability_checks = status_summary["observability"]
    observability_pass = bool(observability_checks["observability_pass"])

    # ---- 2. Flight performance checks ----
    flight_pass = (
        phase == "DONE"
        and reached_target_alt_s is not None
        and loiter_m["samples"] >= 20
        and abs(loiter_m["mean_alt_m"] - target_alt_m) < 12.0
        and loiter_m["min_alt_m"] > 15.0
        and 10.0 <= loiter_m["mean_airspeed_mps"] <= 25.0
        and loiter_m["min_airspeed_mps"] >= 8.0
        and loiter_m["max_abs_pitch_deg"] < 35.0
        and loiter_m["max_abs_roll_deg"] < 70.0
    )

    cruise_pass = (
        cruise_m["samples"] >= 15
        and cruise_m["min_alt_m"] > 20.0
        and 10.0 <= cruise_m["mean_airspeed_mps"] <= 25.0
        and cruise_m["min_airspeed_mps"] >= 9.0
        and abs(cruise_m["mean_roll_deg"]) < 15.0
        and cruise_m["max_abs_roll_deg"] < 35.0
        and cruise_m["max_abs_pitch_deg"] < 20.0
    )

    fbwa_pullup_pass = (
        pullup_m["samples"] >= 5
        and recover_m["samples"] >= 5
        and pullup_m["max_pitch_deg"] >= 10.0
        and pullup_pitch_delta >= 5.0
        and pullup_m["min_airspeed_mps"] >= 8.0
        and pullup_m["min_alt_m"] > 20.0
        and pullup_alt_gain > 0.0
        and recover_m["min_airspeed_mps"] >= 8.5
        and recover_m["min_alt_m"] > 20.0
        and abs(recover_final_pitch) < 12.0
        and abs(recover_final_roll) < 25.0
        and recover_final_pitch < pullup_m["max_pitch_deg"] - 3.0
    )

    flight_performance_pass = flight_pass and cruise_pass and fbwa_pullup_pass
    flight_performance_checks = {
        "flight_performance_pass": flight_performance_pass,
        "flight_pass": flight_pass,
        "cruise_pass": cruise_pass,
        "fbwa_pullup_pass": fbwa_pullup_pass,
    }

    # ---- 3. Control input checks (gated on observability) ----
    ctrl_failure_reasons: List[str] = []
    if not observability_pass:
        ctrl_failure_reasons.append("evidence_insufficient:observability_failed")

    prop_phases = status_summary["prop_phases"]
    prop_phases_ok = all(
        prop_phases[ph]["rx_delta"] >= 1
        and prop_phases[ph]["max_msg_age_s"] is not None
        and prop_phases[ph]["max_msg_age_s"] <= 5.0
        for ph in SITL_PHASES
    )
    propulsion_pass = (
        observability_pass
        and status_summary["status_msg_count"] > 0
        and status_summary["prop_rx_count"] > 0
        and status_summary["max_effective_thrust_N"] > 1.0
        and status_summary["mean_loiter_thrust_N"] > 0.5
        and prop_phases_ok
    )
    if not propulsion_pass and observability_pass:
        ctrl_failure_reasons.append("propulsion_control_input_failed")

    elevons = status_summary["elevons"]
    elevon_active_pass = observability_pass and all(
        elevons[name]["rx_count"] > 0
        and elevons[name]["max_abs_actual_rad"] > 0.01
        and elevons[name]["sat_duration_s"] < 0.5
        and elevons[name]["loiter_sample_p2p_rad"] is not None
        and elevons[name]["loiter_sample_p2p_rad"] < 0.45
        and elevons[name]["cruise_sample_p2p_rad"] is not None
        and elevons[name]["cruise_sample_p2p_rad"] < 0.35
        and all(
            elevons[name]["phases"][ph]["rx_delta"] >= 1
            and elevons[name]["phases"][ph]["max_msg_age_s"] is not None
            and elevons[name]["phases"][ph]["max_msg_age_s"] <= 5.0
            for ph in SITL_PHASES
        )
        for name in ELEVON_NAMES
    )
    if not elevon_active_pass and observability_pass:
        ctrl_failure_reasons.append("elevon_control_input_failed")

    control_input_pass = observability_pass and propulsion_pass and elevon_active_pass
    control_input_checks = {
        "control_input_pass": control_input_pass,
        "propulsion_pass": propulsion_pass,
        "elevon_active_pass": elevon_active_pass,
        "failure_reasons": ctrl_failure_reasons,
    }

    all_pass = observability_pass and control_input_pass and flight_performance_pass

    return {
        "mode": "sitl",
        "model_sdf": str(MODEL_SDF),
        "world_sdf": str(WORLD_SDF),
        "parm_file": str(ZEPHYR_PARM),
        "gz_bin": gz_bin,
        "propwash_plugin": str(prop_plugin),
        "ardupilot_plugin": str(ap_plugin),
        "arduplane_bin": str(arduplane_bin),
        "final_phase": phase,
        "reached_target_alt_s": (
            round(reached_target_alt_s, 3) if reached_target_alt_s is not None else None
        ),
        "max_alt_m": round(max_alt_m, 3),
        "loiter_metrics": loiter_m,
        "cruise_metrics": cruise_m,
        "fbwa_pullup_metrics": {
            "entry_pitch_deg": round(fbwa_entry_pitch_deg, 2),
            "entry_alt_m": round(fbwa_entry_alt_m, 3),
            "pullup": pullup_m,
            "pullup_pitch_delta_deg": pullup_pitch_delta,
            "pullup_alt_gain_m": pullup_alt_gain,
            "recover": recover_m,
            "recover_final_pitch_deg": recover_final_pitch,
            "recover_final_roll_deg": recover_final_roll,
            "recover_final_alt_m": recover_final_alt,
            "alpha_stall_deg": ZEPHYR_ALPHA_STALL_DEG,
            "reached_high_aoa_regime": reached_high_aoa_regime,
            "aoa_note": (
                "Reports measured plugin alpha_deg and beta_deg across the safe FBWA "
                "pull-up (ch2=1750, ch3=1650) and neutral recovery; stall-regime entry "
                "is only claimed if peak_alpha_deg approaches alpha_stall_deg."
            ),
        },
        "status_telemetry": status_summary,
        "observability_checks": observability_checks,
        "control_input_checks": control_input_checks,
        "flight_performance_checks": flight_performance_checks,
        "observability_pass": observability_pass,
        "control_input_pass": control_input_pass,
        "flight_performance_pass": flight_performance_pass,
        "flight_pass": flight_pass,
        "cruise_pass": cruise_pass,
        "fbwa_pullup_pass": fbwa_pullup_pass,
        "propulsion_pass": propulsion_pass,
        "elevon_active_pass": elevon_active_pass,
        "all_pass": all_pass,
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Static 0g & SITL verification for zephyr_advanced_with_ardupilot."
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
    parser.add_argument("--timeout-s", type=float, default=200.0)
    parser.add_argument("--loiter-settle-s", type=float, default=8.0)
    parser.add_argument("--loiter-sample-s", type=float, default=10.0)
    parser.add_argument("--cruise-settle-s", type=float, default=2.0)
    parser.add_argument("--cruise-sample-s", type=float, default=8.0)
    parser.add_argument("--target-alt-m", type=float, default=40.0)
    parser.add_argument("--speedup", type=float, default=1.0)
    args = parser.parse_args(argv)

    if args.mode == "static":
        report = run_static_checks()
    else:
        report = run_sitl_flight(
            timeout_s=args.timeout_s,
            loiter_settle_s=args.loiter_settle_s,
            loiter_sample_s=args.loiter_sample_s,
            cruise_settle_s=args.cruise_settle_s,
            cruise_sample_s=args.cruise_sample_s,
            target_alt_m=args.target_alt_m,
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
