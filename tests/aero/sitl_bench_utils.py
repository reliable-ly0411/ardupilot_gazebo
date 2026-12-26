#!/usr/bin/env python3
"""Lean shared process, Gazebo transport, and phase observability utilities
for fixed-wing static-bench and SITL verification scripts.

Intentionally keeps only shared low-level transport helpers and reusable
telemetry observability/coverage accounting — each aircraft test retains its
own flight maneuvers, physics checks, and thresholds.
"""

from __future__ import annotations

import math
import os
import signal
import socket
import subprocess
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple


# ---------------------------------------------------------------------------
# Shared process, XML, Gazebo transport, and telemetry helpers
# ---------------------------------------------------------------------------

def kill_proc(proc: Optional[subprocess.Popen]) -> None:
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


def set_or_add(parent: ET.Element, tag: str, text: str) -> ET.Element:
    el = parent.find(tag)
    if el is None:
        el = ET.SubElement(parent, tag)
    el.text = text
    return el


def gz_step(gz_bin: str, env: Dict[str, str], world_name: str, steps: int) -> None:
    res = subprocess.run(
        [
            gz_bin, "service",
            "-s", f"/world/{world_name}/control",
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
        raise RuntimeError(
            f"WorldControl(pause: true, multi_step: {steps}) failed: "
            f"stdout={res.stdout!r} stderr={res.stderr!r}"
        )


def gz_pub_double(
    gz_bin: str,
    env: Dict[str, str],
    topic: str,
    value: float,
    repeats: int = 3,
) -> None:
    for _ in range(repeats):
        res = subprocess.run(
            [
                gz_bin, "topic",
                "-t", topic,
                "-m", "gz.msgs.Double",
                "-p", f"data: {value:.10f}",
            ],
            env=env,
            capture_output=True,
            text=True,
            timeout=5,
        )
        if res.returncode != 0:
            raise RuntimeError(
                f"Failed to publish {value} to {topic}: {res.stderr}"
            )
        time.sleep(0.025)


def wait_for_topics(
    gz_bin: str,
    env: Dict[str, str],
    topics: Sequence[str],
    timeout_s: float = 15.0,
) -> None:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        res = subprocess.run(
            [gz_bin, "topic", "-l"],
            env=env,
            capture_output=True,
            text=True,
            timeout=5,
        )
        listed = {ln.strip() for ln in res.stdout.splitlines()}
        if all(t in listed for t in topics):
            return
        time.sleep(0.1)
    raise TimeoutError(f"Timed out waiting for Gazebo topics {list(topics)}")


def all_finite(obj: Any) -> bool:
    if obj is None:
        return False
    if isinstance(obj, bool):
        return True
    if isinstance(obj, (int, float)):
        return math.isfinite(float(obj))
    if isinstance(obj, (list, tuple)):
        return all(all_finite(v) for v in obj)
    if isinstance(obj, dict):
        return all(all_finite(v) for v in obj.values())
    return True


def surface_by_name(st: Dict[str, Any], name: str) -> Dict[str, Any]:
    for cs in st.get("control_surfaces", []):
        if cs.get("name") == name:
            return cs
    raise KeyError(f"Control surface {name!r} not found in status message")


def wait_for_tcp_port(host: str, port: int, timeout_s: float = 25.0) -> None:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            with socket.create_connection((host, port), timeout=0.5):
                return
        except OSError:
            time.sleep(0.15)
    raise TimeoutError(f"Timed out waiting for TCP {host}:{port}")


# Underscore aliases for direct compatibility with existing test/review scripts
_kill_proc = kill_proc
_set_or_add = set_or_add
_gz_step = gz_step
_gz_pub_double = gz_pub_double
_wait_for_topics = wait_for_topics
_all_finite = all_finite
_surface_by_name = surface_by_name
_wait_for_tcp_port = wait_for_tcp_port


# ---------------------------------------------------------------------------
# Phase observability & telemetry coverage tracker
# ---------------------------------------------------------------------------

NON_TOPIC_PROP_MODES: Tuple[str, ...] = ("joint_velocity",)
NON_TOPIC_SURFACE_MODES: Tuple[str, ...] = ("joint_follow", "joint_position")


def _finite_float(val: Any) -> Optional[float]:
    if isinstance(val, bool):
        return None
    if isinstance(val, (int, float)):
        fval = float(val)
        return fval if math.isfinite(fval) else None
    return None


@dataclass
class FrameObservation:
    """Per-frame validated extract returned by PhaseObservabilityTracker.record_frame."""

    sim_time_s: Optional[float]
    status_finite: bool
    prop_valid: bool
    prop_thrust_sum_N: Optional[float]
    surfaces_valid: bool
    alpha_rad: Optional[float]
    beta_rad: Optional[float]
    q_inf_pa: Optional[float]


class PhaseObservabilityTracker:
    """Tracks per-phase status frame cadence, edge coverage, propeller/surface
    presence & finiteness, and plugin-reported command freshness.

    Never synthesizes a 0.0 N thrust sample when expected propeller entries are
    missing or non-finite.
    """

    def __init__(
        self,
        expected_propellers: Sequence[str] = (),
        expected_surfaces: Sequence[str] = (),
        initial_phase: str = "INIT",
    ) -> None:
        self.expected_propellers: Tuple[str, ...] = tuple(expected_propellers)
        self.expected_surfaces: Tuple[str, ...] = tuple(expected_surfaces)

        self._current_phase: str = initial_phase
        self._last_global_sim_time_s: Optional[float] = None
        self._pending_end_gap_phases: List[str] = []

        self._last_prop_rx: Dict[str, int] = {}
        self._last_prop_valid_cmd_sim_t: Dict[str, Optional[float]] = {}
        self._last_surf_rx: Dict[str, int] = {}
        self._last_surf_rx_sim_t: Dict[str, Optional[float]] = {}
        self._last_surf_valid_cmd_sim_t: Dict[str, Optional[float]] = {}

        self.parse_error_frames: int = 0
        self.nonfinite_status_frames: int = 0
        self.max_battery_rejected_count: int = 0

        self._phases: Dict[str, Dict[str, Any]] = {}
        self._ensure_phase(initial_phase)

    def _new_prop_entry(self, name: str) -> Dict[str, Any]:
        seed_rx = self._last_prop_rx.get(name)
        return {
            "mode": "",
            "present_frames": 0,
            "rx_start": seed_rx,
            "rx_end": seed_rx,
            "has_cmd_frames": 0,
            "has_cmd_true_frames": 0,
            "has_cmd_false_frames": 0,
            "timed_out_frames": 0,
            "max_cmd_age_s": None,
            "max_rejected_count": 0,
        }

    def _new_surface_entry(self, name: str) -> Dict[str, Any]:
        seed_rx = self._last_surf_rx.get(name)
        return {
            "mode": "",
            "present_frames": 0,
            "rx_start": seed_rx,
            "rx_end": seed_rx,
            "has_cmd_frames": 0,
            "has_cmd_true_frames": 0,
            "has_cmd_false_frames": 0,
            "timed_out_frames": 0,
            "max_cmd_age_s": None,
            "cmd_age_source": "none",
            "max_rejected_count": 0,
        }

    def _ensure_phase(self, phase: str) -> Dict[str, Any]:
        ent = self._phases.get(phase)
        if ent is None:
            ent = {
                "frame_count": 0,
                "parse_error_frames": 0,
                "nonfinite_status_frames": 0,
                "missing_sim_time_frames": 0,
                "non_monotonic_frames": 0,
                "first_sim_time_s": None,
                "last_sim_time_s": None,
                "max_gap_s": 0.0,
                "phase_start_ref_sim_s": None,
                "next_frame_after_end_sim_s": None,
                "start_mav_t": None,
                "end_mav_t": None,
                "expected_duration_s": None,
                "valid_prop_frames": 0,
                "missing_prop_frames": 0,
                "nonfinite_prop_frames": 0,
                "valid_surface_frames": 0,
                "missing_surface_frames": 0,
                "nonfinite_surface_frames": 0,
                "propellers": {
                    p: self._new_prop_entry(p) for p in self.expected_propellers
                },
                "surfaces": {
                    s: self._new_surface_entry(s) for s in self.expected_surfaces
                },
            }
            self._phases[phase] = ent
        return ent

    def set_phase(self, phase: str, mav_sim_t: Optional[float] = None) -> None:
        prev = self._current_phase
        if prev != phase:
            self._close_phase_internal(prev, mav_sim_t)
        ent = self._ensure_phase(phase)
        if ent["phase_start_ref_sim_s"] is None and self._last_global_sim_time_s is not None:
            ent["phase_start_ref_sim_s"] = self._last_global_sim_time_s
        if mav_sim_t is not None and ent["start_mav_t"] is None:
            ent["start_mav_t"] = float(mav_sim_t)
        for p in self.expected_propellers:
            pent = ent["propellers"][p]
            if pent["rx_start"] is None and p in self._last_prop_rx:
                pent["rx_start"] = self._last_prop_rx[p]
                pent["rx_end"] = self._last_prop_rx[p]
        for s in self.expected_surfaces:
            sent = ent["surfaces"][s]
            if sent["rx_start"] is None and s in self._last_surf_rx:
                sent["rx_start"] = self._last_surf_rx[s]
                sent["rx_end"] = self._last_surf_rx[s]
        self._current_phase = phase

    def _close_phase_internal(self, phase: str, mav_sim_t: Optional[float]) -> None:
        ent = self._phases.get(phase)
        if ent is None:
            return
        if mav_sim_t is not None:
            ent["end_mav_t"] = float(mav_sim_t)
            if ent["start_mav_t"] is not None:
                ent["expected_duration_s"] = max(
                    0.0, float(mav_sim_t) - float(ent["start_mav_t"])
                )
        if ent["last_sim_time_s"] is not None and phase not in self._pending_end_gap_phases:
            self._pending_end_gap_phases.append(phase)

    def close_phase(self, mav_sim_t: Optional[float] = None) -> None:
        self._close_phase_internal(self._current_phase, mav_sim_t)

    def record_parse_error(self, phase: Optional[str] = None) -> None:
        ph = phase if phase is not None else self._current_phase
        ent = self._ensure_phase(ph)
        self.parse_error_frames += 1
        ent["parse_error_frames"] += 1

    def record_frame(self, phase: str, st: Dict[str, Any]) -> FrameObservation:
        ent = self._ensure_phase(phase)
        ent["frame_count"] += 1

        sim_t = _finite_float(st.get("sim_time_s"))
        status_finite = all_finite(st)
        if not status_finite:
            self.nonfinite_status_frames += 1
            ent["nonfinite_status_frames"] += 1

        if sim_t is None:
            ent["missing_sim_time_frames"] += 1
        else:
            if self._pending_end_gap_phases:
                remaining: List[str] = []
                for p_prev in self._pending_end_gap_phases:
                    if p_prev == phase:
                        remaining.append(p_prev)
                        continue
                    prev_ent = self._phases.get(p_prev)
                    if prev_ent is not None and prev_ent["next_frame_after_end_sim_s"] is None:
                        prev_ent["next_frame_after_end_sim_s"] = sim_t
                self._pending_end_gap_phases = remaining

            if ent["first_sim_time_s"] is None:
                ent["first_sim_time_s"] = sim_t
            if ent["last_sim_time_s"] is not None:
                prev_t = float(ent["last_sim_time_s"])
                if sim_t < prev_t - 1e-9:
                    ent["non_monotonic_frames"] += 1
                else:
                    gap = sim_t - prev_t
                    if gap > ent["max_gap_s"]:
                        ent["max_gap_s"] = gap
            ent["last_sim_time_s"] = sim_t
            self._last_global_sim_time_s = sim_t

        batt_rej = st.get("battery_rejected_count", 0)
        if isinstance(batt_rej, int) and not isinstance(batt_rej, bool):
            self.max_battery_rejected_count = max(self.max_battery_rejected_count, batt_rej)

        # ---- Propellers ----
        props_raw = st.get("propellers")
        prop_map: Dict[str, Dict[str, Any]] = {}
        if isinstance(props_raw, list):
            for p in props_raw:
                if isinstance(p, dict) and p.get("name"):
                    prop_map[str(p["name"])] = p

        prop_valid = True
        prop_thrust_sum: Optional[float] = 0.0
        if self.expected_propellers:
            missing_any = any(pname not in prop_map for pname in self.expected_propellers)
            if missing_any:
                ent["missing_prop_frames"] += 1
                prop_valid = False
                prop_thrust_sum = None
            else:
                nonfinite_any = False
                t_sum = 0.0
                for pname in self.expected_propellers:
                    p = prop_map[pname]
                    t_eff = _finite_float(p.get("effective_thrust_N"))
                    if t_eff is None:
                        nonfinite_any = True
                        break
                    t_sum += t_eff
                if nonfinite_any:
                    ent["nonfinite_prop_frames"] += 1
                    prop_valid = False
                    prop_thrust_sum = None
                else:
                    ent["valid_prop_frames"] += 1
                    prop_valid = True
                    prop_thrust_sum = t_sum

        for pname in self.expected_propellers:
            p = prop_map.get(pname)
            if p is None:
                continue
            pent = ent["propellers"][pname]
            pent["present_frames"] += 1
            mode = str(p.get("mode", ""))
            if mode:
                pent["mode"] = mode
            rx_val = p.get("rx_count", 0)
            if isinstance(rx_val, int) and not isinstance(rx_val, bool):
                if rx_val > self._last_prop_rx.get(pname, -1):
                    self._last_prop_rx[pname] = rx_val
                if pent["rx_start"] is None:
                    pent["rx_start"] = rx_val
                pent["rx_end"] = rx_val
            rej_val = p.get("rejected_count", 0)
            if isinstance(rej_val, int) and not isinstance(rej_val, bool):
                pent["max_rejected_count"] = max(pent["max_rejected_count"], rej_val)
            has_cmd_present = "has_cmd" in p
            has_cmd = bool(p.get("has_cmd", False))
            if has_cmd_present:
                if has_cmd:
                    pent["has_cmd_frames"] += 1
                    pent["has_cmd_true_frames"] += 1
                else:
                    pent["has_cmd_false_frames"] += 1
            elif has_cmd:
                pent["has_cmd_frames"] += 1
            if bool(p.get("cmd_timed_out", False)):
                pent["timed_out_frames"] += 1
            lct = _finite_float(p.get("last_cmd_sim_time_s"))
            if has_cmd and lct is not None:
                self._last_prop_valid_cmd_sim_t[pname] = lct
                if sim_t is not None:
                    age_s = max(0.0, sim_t - lct)
                    prev_age = pent["max_cmd_age_s"]
                    pent["max_cmd_age_s"] = age_s if prev_age is None else max(prev_age, age_s)
            elif not has_cmd and sim_t is not None:
                last_valid_t = self._last_prop_valid_cmd_sim_t.get(pname)
                if last_valid_t is not None:
                    age_s = max(0.0, sim_t - last_valid_t)
                    prev_age = pent["max_cmd_age_s"]
                    pent["max_cmd_age_s"] = age_s if prev_age is None else max(prev_age, age_s)

        # ---- Control surfaces ----
        surfs_raw = st.get("control_surfaces")
        surf_map: Dict[str, Dict[str, Any]] = {}
        if isinstance(surfs_raw, list):
            for cs in surfs_raw:
                if isinstance(cs, dict) and cs.get("name"):
                    surf_map[str(cs["name"])] = cs

        surfaces_valid = True
        if self.expected_surfaces:
            missing_cs = any(sname not in surf_map for sname in self.expected_surfaces)
            if missing_cs:
                ent["missing_surface_frames"] += 1
                surfaces_valid = False
            else:
                nonfinite_cs = False
                for sname in self.expected_surfaces:
                    cs = surf_map[sname]
                    cs_mode = str(cs.get("mode", ""))
                    if _finite_float(cs.get("actual_rad")) is None:
                        nonfinite_cs = True
                        break
                    if cs_mode not in NON_TOPIC_SURFACE_MODES:
                        if _finite_float(cs.get("cmd_rad")) is None:
                            nonfinite_cs = True
                            break
                    elif "cmd_rad" in cs and _finite_float(cs.get("cmd_rad")) is None:
                        nonfinite_cs = True
                        break
                if nonfinite_cs:
                    ent["nonfinite_surface_frames"] += 1
                    surfaces_valid = False
                else:
                    ent["valid_surface_frames"] += 1
                    surfaces_valid = True

        for sname in self.expected_surfaces:
            cs = surf_map.get(sname)
            if cs is None:
                continue
            sent = ent["surfaces"][sname]
            sent["present_frames"] += 1
            mode = str(cs.get("mode", ""))
            if mode:
                sent["mode"] = mode
            rx_val = cs.get("rx_count", 0)
            rx_grew = False
            if isinstance(rx_val, int) and not isinstance(rx_val, bool):
                prev_global_rx = self._last_surf_rx.get(sname, -1)
                if rx_val > prev_global_rx:
                    self._last_surf_rx[sname] = rx_val
                    rx_grew = True
                    if sim_t is not None:
                        self._last_surf_rx_sim_t[sname] = sim_t
                if sent["rx_start"] is None:
                    sent["rx_start"] = rx_val
                sent["rx_end"] = rx_val
            rej_val = cs.get("rejected_count", 0)
            if isinstance(rej_val, int) and not isinstance(rej_val, bool):
                sent["max_rejected_count"] = max(sent["max_rejected_count"], rej_val)

            # Non-topic joint measurement modes (joint_follow / legacy joint_position)
            # do not subscribe to command topics; only track presence/actual_rad/timing.
            if mode in NON_TOPIC_SURFACE_MODES:
                sent["cmd_age_source"] = "joint_measurement"
            elif "has_cmd" in cs and "last_cmd_sim_time_s" in cs:
                sent["cmd_age_source"] = "plugin_last_cmd_sim_time_s"
                has_cmd = bool(cs.get("has_cmd", False))
                if has_cmd:
                    sent["has_cmd_frames"] += 1
                    sent["has_cmd_true_frames"] += 1
                else:
                    sent["has_cmd_false_frames"] += 1
                if bool(cs.get("cmd_timed_out", False)):
                    sent["timed_out_frames"] += 1
                lct = _finite_float(cs.get("last_cmd_sim_time_s"))
                if has_cmd and lct is not None:
                    self._last_surf_valid_cmd_sim_t[sname] = lct
                    if sim_t is not None:
                        age_s = max(0.0, sim_t - lct)
                        prev_age = sent["max_cmd_age_s"]
                        sent["max_cmd_age_s"] = age_s if prev_age is None else max(prev_age, age_s)
                elif not has_cmd and sim_t is not None:
                    last_valid_t = self._last_surf_valid_cmd_sim_t.get(sname)
                    if last_valid_t is not None:
                        age_s = max(0.0, sim_t - last_valid_t)
                        prev_age = sent["max_cmd_age_s"]
                        sent["max_cmd_age_s"] = age_s if prev_age is None else max(prev_age, age_s)
            else:
                # Backward-compatible fallback for older plugin binaries without
                # per-surface last_cmd_sim_time_s / cmd_timed_out fields.
                sent["cmd_age_source"] = "rx_count_fallback"
                if rx_grew or self._last_surf_rx.get(sname, 0) > 0:
                    sent["has_cmd_frames"] += 1
                last_rx_t = self._last_surf_rx_sim_t.get(sname)
                if sim_t is not None and last_rx_t is not None:
                    age_s = max(0.0, sim_t - last_rx_t)
                    prev_age = sent["max_cmd_age_s"]
                    sent["max_cmd_age_s"] = age_s if prev_age is None else max(prev_age, age_s)

        alpha_rad = _finite_float(st.get("alpha_rad"))
        beta_rad = _finite_float(st.get("beta_rad"))
        q_inf_pa = _finite_float(st.get("q_inf_pa"))

        return FrameObservation(
            sim_time_s=sim_t,
            status_finite=status_finite,
            prop_valid=prop_valid,
            prop_thrust_sum_N=prop_thrust_sum,
            surfaces_valid=surfaces_valid,
            alpha_rad=alpha_rad,
            beta_rad=beta_rad,
            q_inf_pa=q_inf_pa,
        )

    def evaluate(
        self,
        phases: Sequence[str],
        *,
        status_rate_hz: float = 20.0,
        max_gap_limit_s: Optional[float] = None,
        max_edge_gap_s: float = 1.0,
        min_frames: int = 5,
        max_cmd_age_s: float = 1.0,
        require_prop_cmd_fresh: bool = True,
        require_surface_cmd_fresh: bool = True,
        allow_prop_timeout_phases: Sequence[str] = (),
        max_rejected_count: int = 0,
    ) -> Dict[str, Any]:
        """Evaluate observability & coverage across required flight phases."""
        gap_limit = (
            float(max_gap_limit_s)
            if max_gap_limit_s is not None
            else max(0.50, 10.0 / max(status_rate_hz, 1.0))
        )
        allow_timeout_set = set(allow_prop_timeout_phases)

        overall_reasons: List[str] = []
        if self.parse_error_frames > 0:
            overall_reasons.append(
                f"evidence_insufficient:status_parse_error({self.parse_error_frames})"
            )
        if self.nonfinite_status_frames > 0:
            overall_reasons.append(
                f"evidence_insufficient:nonfinite_status_frames({self.nonfinite_status_frames})"
            )
        if self.max_battery_rejected_count > max_rejected_count:
            overall_reasons.append(
                f"unexpected_nonfinite_rejected_cmd:battery({self.max_battery_rejected_count})"
            )

        phases_out: Dict[str, Dict[str, Any]] = {}
        all_phases_ok = True

        for ph in phases:
            ent = self._phases.get(ph)
            reasons: List[str] = []
            if ent is None or ent["frame_count"] == 0:
                reasons.append("evidence_insufficient:no_frames")
                all_phases_ok = False
                phases_out[ph] = {
                    "pass": False,
                    "failure_reasons": reasons,
                    "frame_count": 0,
                    "first_sim_time_s": None,
                    "last_sim_time_s": None,
                    "observed_span_s": None,
                    "expected_duration_s": (
                        round(float(ent["expected_duration_s"]), 4)
                        if ent is not None and ent["expected_duration_s"] is not None
                        else None
                    ),
                    "max_gap_s": None,
                    "start_gap_s": None,
                    "end_gap_s": None,
                    "valid_prop_frames": 0,
                    "missing_prop_frames": 0,
                    "nonfinite_prop_frames": 0,
                    "valid_surface_frames": 0,
                    "missing_surface_frames": 0,
                    "nonfinite_surface_frames": 0,
                    "propellers": {},
                    "control_surfaces": {},
                }
                overall_reasons.append(f"{ph}:evidence_insufficient:no_frames")
                continue

            fc = int(ent["frame_count"])
            first_t = ent["first_sim_time_s"]
            last_t = ent["last_sim_time_s"]
            observed_span_s = (
                max(0.0, float(last_t) - float(first_t))
                if first_t is not None and last_t is not None
                else None
            )
            start_gap_s = (
                max(0.0, float(first_t) - float(ent["phase_start_ref_sim_s"]))
                if first_t is not None and ent["phase_start_ref_sim_s"] is not None
                else None
            )
            exp_dur = ent["expected_duration_s"]
            if exp_dur is not None and observed_span_s is not None:
                end_gap_s: Optional[float] = max(
                    0.0, float(exp_dur) - observed_span_s - (start_gap_s or 0.0)
                )
            elif ent["next_frame_after_end_sim_s"] is not None and last_t is not None:
                end_gap_s = max(0.0, float(ent["next_frame_after_end_sim_s"]) - float(last_t))
            else:
                end_gap_s = None

            max_gap_s = float(ent["max_gap_s"])

            if fc < min_frames:
                reasons.append(f"evidence_insufficient:insufficient_frames({fc}<{min_frames})")
            if ent["parse_error_frames"] > 0 or ent["nonfinite_status_frames"] > 0:
                reasons.append("evidence_insufficient:status_parse_or_nonfinite")
            if ent["missing_sim_time_frames"] > 0:
                reasons.append(
                    f"evidence_insufficient:missing_sim_time({ent['missing_sim_time_frames']})"
                )
            if ent["non_monotonic_frames"] > 0:
                reasons.append(
                    f"evidence_insufficient:non_monotonic_sim_time({ent['non_monotonic_frames']})"
                )
            if max_gap_s > gap_limit + 1e-9:
                reasons.append(
                    f"evidence_insufficient:status_gap_exceeded({max_gap_s:.3f}s>{gap_limit:.3f}s)"
                )
            if (start_gap_s is not None and start_gap_s > max_edge_gap_s + 1e-9) or (
                end_gap_s is not None and end_gap_s > max_edge_gap_s + 1e-9
            ):
                s_str = f"{start_gap_s:.3f}s" if start_gap_s is not None else "n/a"
                e_str = f"{end_gap_s:.3f}s" if end_gap_s is not None else "n/a"
                reasons.append(
                    f"evidence_insufficient:start_end_coverage_gap(start={s_str},end={e_str}>{max_edge_gap_s:.3f}s)"
                )

            prop_out: Dict[str, Dict[str, Any]] = {}
            if self.expected_propellers:
                if ent["missing_prop_frames"] > 0 or ent["valid_prop_frames"] < min_frames:
                    reasons.append(
                        f"evidence_insufficient:missing_propeller_telemetry"
                        f"(valid={ent['valid_prop_frames']},missing={ent['missing_prop_frames']})"
                    )
                if ent["nonfinite_prop_frames"] > 0:
                    reasons.append(
                        f"evidence_insufficient:nonfinite_propeller_telemetry"
                        f"({ent['nonfinite_prop_frames']})"
                    )
                for pname, pent in ent["propellers"].items():
                    rx_s, rx_e = pent["rx_start"], pent["rx_end"]
                    rx_d = (rx_e - rx_s) if (rx_s is not None and rx_e is not None) else 0
                    p_mode = pent["mode"]
                    p_age = pent["max_cmd_age_s"]
                    hc_true = int(pent["has_cmd_true_frames"])
                    hc_false = int(pent["has_cmd_false_frames"])
                    hc_total = hc_true + hc_false
                    cmd_cov = (hc_true / hc_total) if hc_total > 0 else None
                    prop_out[pname] = {
                        "mode": p_mode,
                        "present_frames": pent["present_frames"],
                        "rx_start": rx_s,
                        "rx_end": rx_e,
                        "rx_delta": rx_d,
                        "has_cmd_true_frames": hc_true,
                        "has_cmd_false_frames": hc_false,
                        "cmd_active_coverage": round(cmd_cov, 4) if cmd_cov is not None else None,
                        "max_cmd_age_s": round(float(p_age), 4) if p_age is not None else None,
                        "timed_out_frames": pent["timed_out_frames"],
                        "max_rejected_count": pent["max_rejected_count"],
                    }
                    if pent["max_rejected_count"] > max_rejected_count:
                        reasons.append(
                            f"unexpected_nonfinite_rejected_cmd:prop:{pname}({pent['max_rejected_count']})"
                        )
                    # Skip topic rx_count / cmd freshness checks for joint_velocity mode
                    if (
                        p_mode not in NON_TOPIC_PROP_MODES
                        and require_prop_cmd_fresh
                        and pent["present_frames"] > 0
                        and ph not in allow_timeout_set
                    ):
                        if pent["timed_out_frames"] > 0:
                            reasons.append(f"cmd_stale_or_timed_out:prop:{pname}(timed_out)")
                        if hc_false > 0 or (cmd_cov is not None and cmd_cov < 1.0 - 1e-12):
                            reasons.append(
                                f"evidence_insufficient:prop_cmd_inactive:{pname}"
                                f"(true={hc_true},false={hc_false},coverage={cmd_cov:.4f})"
                            )
                        if rx_d < 1:
                            reasons.append(f"cmd_stale_or_timed_out:prop:{pname}(rx_delta={rx_d})")
                        if p_age is None or p_age > max_cmd_age_s + 1e-9:
                            reasons.append(
                                f"cmd_stale_or_timed_out:prop:{pname}(age={p_age})"
                            )

            surf_out: Dict[str, Dict[str, Any]] = {}
            if self.expected_surfaces:
                if ent["missing_surface_frames"] > 0 or ent["valid_surface_frames"] < min_frames:
                    reasons.append(
                        f"evidence_insufficient:missing_surface_telemetry"
                        f"(valid={ent['valid_surface_frames']},missing={ent['missing_surface_frames']})"
                    )
                if ent["nonfinite_surface_frames"] > 0:
                    reasons.append(
                        f"evidence_insufficient:nonfinite_surface_telemetry"
                        f"({ent['nonfinite_surface_frames']})"
                    )
                for sname, sent in ent["surfaces"].items():
                    rx_s, rx_e = sent["rx_start"], sent["rx_end"]
                    rx_d = (rx_e - rx_s) if (rx_s is not None and rx_e is not None) else 0
                    s_mode = sent["mode"]
                    s_age = sent["max_cmd_age_s"]
                    hc_true = int(sent["has_cmd_true_frames"])
                    hc_false = int(sent["has_cmd_false_frames"])
                    hc_total = hc_true + hc_false
                    cmd_cov = (hc_true / hc_total) if hc_total > 0 else None
                    surf_out[sname] = {
                        "mode": s_mode,
                        "present_frames": sent["present_frames"],
                        "rx_start": rx_s,
                        "rx_end": rx_e,
                        "rx_delta": rx_d,
                        "has_cmd_true_frames": hc_true,
                        "has_cmd_false_frames": hc_false,
                        "cmd_active_coverage": round(cmd_cov, 4) if cmd_cov is not None else None,
                        "max_cmd_age_s": round(float(s_age), 4) if s_age is not None else None,
                        "cmd_age_source": sent["cmd_age_source"],
                        "timed_out_frames": sent["timed_out_frames"],
                        "max_rejected_count": sent["max_rejected_count"],
                    }
                    if sent["max_rejected_count"] > max_rejected_count:
                        reasons.append(
                            f"unexpected_nonfinite_rejected_cmd:surface:{sname}({sent['max_rejected_count']})"
                        )
                    if (
                        s_mode not in NON_TOPIC_SURFACE_MODES
                        and require_surface_cmd_fresh
                        and sent["present_frames"] > 0
                    ):
                        if sent["timed_out_frames"] > 0:
                            reasons.append(f"cmd_stale_or_timed_out:surface:{sname}(timed_out)")
                        if hc_false > 0 or (cmd_cov is not None and cmd_cov < 1.0 - 1e-12):
                            reasons.append(
                                f"evidence_insufficient:surface_cmd_inactive:{sname}"
                                f"(true={hc_true},false={hc_false},coverage={cmd_cov:.4f})"
                            )
                        if rx_d < 1:
                            reasons.append(
                                f"cmd_stale_or_timed_out:surface:{sname}(rx_delta={rx_d})"
                            )
                        if s_age is None or s_age > max_cmd_age_s + 1e-9:
                            reasons.append(
                                f"cmd_stale_or_timed_out:surface:{sname}(age={s_age})"
                            )

            ph_ok = len(reasons) == 0
            if not ph_ok:
                all_phases_ok = False
                for r in reasons:
                    overall_reasons.append(f"{ph}:{r}")

            phases_out[ph] = {
                "pass": ph_ok,
                "failure_reasons": reasons,
                "frame_count": fc,
                "first_sim_time_s": round(float(first_t), 4) if first_t is not None else None,
                "last_sim_time_s": round(float(last_t), 4) if last_t is not None else None,
                "observed_span_s": (
                    round(observed_span_s, 4) if observed_span_s is not None else None
                ),
                "expected_duration_s": (
                    round(float(exp_dur), 4) if exp_dur is not None else None
                ),
                "max_gap_s": round(max_gap_s, 6),
                "start_gap_s": round(start_gap_s, 4) if start_gap_s is not None else None,
                "end_gap_s": round(end_gap_s, 4) if end_gap_s is not None else None,
                "valid_prop_frames": int(ent["valid_prop_frames"]),
                "missing_prop_frames": int(ent["missing_prop_frames"]),
                "nonfinite_prop_frames": int(ent["nonfinite_prop_frames"]),
                "valid_surface_frames": int(ent["valid_surface_frames"]),
                "missing_surface_frames": int(ent["missing_surface_frames"]),
                "nonfinite_surface_frames": int(ent["nonfinite_surface_frames"]),
                "propellers": prop_out,
                "control_surfaces": surf_out,
            }

        obs_pass = all_phases_ok and len(overall_reasons) == 0
        return {
            "observability_pass": obs_pass,
            "status_rate_hz": status_rate_hz,
            "max_gap_limit_s": round(gap_limit, 4),
            "max_edge_gap_s": round(float(max_edge_gap_s), 4),
            "max_cmd_age_limit_s": round(float(max_cmd_age_s), 4),
            "parse_error_frames": self.parse_error_frames,
            "nonfinite_status_frames": self.nonfinite_status_frames,
            "battery_rejected_count": self.max_battery_rejected_count,
            "failure_reasons": overall_reasons,
            "phases": phases_out,
        }


def evaluate_phase_observability(
    tracker: PhaseObservabilityTracker,
    phases: Sequence[str],
    **kwargs: Any,
) -> Dict[str, Any]:
    """Convenience wrapper around PhaseObservabilityTracker.evaluate."""
    return tracker.evaluate(phases, **kwargs)
