#!/usr/bin/env python3
"""Headless 0g Gazebo virtual wind-tunnel test suites for AdvancedLiftDrag
and AdvancedLiftDragPropwashPlugin.

Bench execution, SDF generation, and synchronized stepping live in `wt_bench.py`.
This module defines test suites and the CLI entrypoint:
  - P0:       Group A baseline + repeatability + upstream alpha == 0.0000 deg anomaly.
  - T1:       Group A vs Group B + asymmetric immersed_cp T=0 + zero-speed (V=0, T=0).
  - T2:       Standalone alpha == 0.0000 deg singularity fix verification.
  - T3:       Static propwash (V=0, T in [0..10] N) for BOTH +-0.25 rad deflections.
  - T4:       Forward-speed decay (T=6 N, V in [0, 8, 16, 30] m/s).
  - T5:       Blown-wing stall delay (V=10 m/s, alpha=24 deg, wing_immersion=0.25).
  - T6:       Stall effectiveness attenuation x propwash recovery (V=10, alpha=28).
  - T7:       (A) Quadratic parasitic drag at true +-0.30 rad & total drag >= 0;
              (B) Low-speed blown-elevator non-negative drag regression.
  - T8:       (A) Twin-propeller differential propwash & blown-wing roll;
              (B) Tiltrotor <axis_link> wake exit (0 deg vs 90 deg).
  - T9-swirl: Spiraling slipstream yaw polarity (external_thrust, ccw/cw/pair).
  - T9-full:  Combined builtin reaction torque + swirl polarity + pair cancel.
  - T10:      Builtin actuator dynamics (delay, max_rate, time_constant, timeout return).
  - T10_sync: Multi-chunk paused step transition + Gazebo world reset/reconnect regression.
  - T11:      (A) Steady voltage/expo sweep; (B) dynamic slew/lag/inertial torque;
              (C) 2x2 real rotor_puller inertia isolation & double-inertia rejection.
  - T12:      Axial inflow thrust decay (pitch_speed=40 m/s) + direct 16 m/s 80%-throttle
              bench thrust at 12.60 V and 10.71 V + zero-throttle guard.
  - T13:      In-plane H-force (puller destabilizing vs pusher stabilizing).
  - T14:      Full-envelope numerical continuity (+-180/+-90 deg, reverse-flow beta,
              pure sideflow +-90 deg, local inflow cancellation).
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
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import aero_reference as ar  # noqa: E402
from wt_bench import (  # noqa: E402
    ABS_ACCEL_TOL,
    ABS_ALPHA_TOL,
    AcquisitionError,
    ActuatorSpec,
    BENCH_IXX,
    BENCH_IYY,
    BENCH_IZZ,
    BENCH_MASS,
    CHECK_SDF_SH,
    DT,
    GZ_BIN,
    GZ_JETTY_BIN,
    JOINT_ANGLE_TOL_RAD,
    MODEL_SDF_PATH,
    NEAR_ZERO_ACCEL,
    NEAR_ZERO_ALPHA,
    PROPWASH_PLUGIN_FILE,
    PROPWASH_PLUGIN_NAME,
    PropConfig,
    REPO_ROOT,
    RunConfig,
    SurfOverride,
    TopicStream,
    UPSTREAM_PLUGIN_FILE,
    UPSTREAM_PLUGIN_NAME,
    WT_STATUS_TOPIC,
    WT_VOLTAGE_TOPIC,
    _check_propwash_plugin_built,
    _gz_pub_double,
    _gz_reset,
    _gz_step,
    _is_empty_stream_acquisition_error,
    _kill_proc,
    _parse_json_stream,
    _start_topic_stream,
    _wait_for_ready,
    _wait_for_topic_streams,
    build_wind_tunnel_sdf,
    extract_status_record_for_step,
    resolve_gz_bin,
    resolve_plugin_env,
    run_check_sdf,
    run_single_condition,
    run_transient_trace,
    validate_sdf,
)


# ---------------------------------------------------------------------------
# Comparison & reporting helpers
# ---------------------------------------------------------------------------

def compare_vec3(
    meas: np.ndarray,
    ref: np.ndarray,
    rel_tol: float,
    abs_tol: float,
    near_zero_thresh: float,
) -> Tuple[bool, List[Dict[str, Any]]]:
    ok_all = True
    details = []
    for i, ax in enumerate(["x", "y", "z"]):
        m_v = float(meas[i])
        r_v = float(ref[i])
        abs_err = abs(m_v - r_v)
        if abs(r_v) < near_zero_thresh:
            passed = abs_err <= abs_tol
            mode = "abs"
            rel_err = None
        else:
            rel_err = abs_err / abs(r_v)
            passed = rel_err <= rel_tol
            mode = "rel"
        ok_all = ok_all and passed
        details.append({
            "axis": ax,
            "meas": m_v,
            "ref": r_v,
            "abs_err": abs_err,
            "rel_err": rel_err,
            "mode": mode,
            "pass": passed,
        })
    return ok_all, details


def compare_run_to_ref(
    run: Dict[str, Any],
    rel_tol: float = 0.01,
    abs_accel_tol: float = ABS_ACCEL_TOL,
    abs_alpha_tol: float = ABS_ALPHA_TOL,
    use_upstream_ref: bool = False,
) -> Dict[str, Any]:
    m = run["measured"]
    ref = m["ref_upstream"] if use_upstream_ref else m["ref_fixed"]
    ok_a, det_a = compare_vec3(
        m["a_meas_frd"], ref.lin_accel_frd, rel_tol, abs_accel_tol, NEAR_ZERO_ACCEL
    )
    ok_w, det_w = compare_vec3(
        m["alpha_meas_frd"], ref.ang_accel_frd, rel_tol, abs_alpha_tol, NEAR_ZERO_ALPHA
    )
    joint_ok = bool(m["joint_hold_pass"])
    return {
        "label": run["label"],
        "pass": ok_a and ok_w and joint_ok,
        "acquisition_attempts": int(run.get("acquisition_attempts", 1)),
        "joint_hold_pass": joint_ok,
        "max_joint_err_rad": m["max_joint_err_rad"],
        "deltas_cmd": run["deltas_cmd"],
        "deltas_actual_in": m["deltas_actual_in"],
        "step": m["step"],
        "v_world_in": m["v_world_in"],
        "omega_frd_in": m["omega_frd_in"],
        "joints_actual": m["joint_positions_in"],
        "a_meas": m["a_meas_frd"].tolist(),
        "a_ref": ref.lin_accel_frd.tolist(),
        "alpha_meas": m["alpha_meas_frd"].tolist(),
        "alpha_ref": ref.ang_accel_frd.tolist(),
        "accel_check": det_a,
        "alpha_check": det_w,
    }


def compare_two_runs(
    run_a: Dict[str, Any],
    run_b: Dict[str, Any],
    rel_tol: float = 0.005,
    abs_accel_tol: float = ABS_ACCEL_TOL,
    abs_alpha_tol: float = ABS_ALPHA_TOL,
) -> Dict[str, Any]:
    ma = run_a["measured"]
    mb = run_b["measured"]
    ok_a, det_a = compare_vec3(
        mb["a_meas_frd"], ma["a_meas_frd"], rel_tol, abs_accel_tol, NEAR_ZERO_ACCEL
    )
    ok_w, det_w = compare_vec3(
        mb["alpha_meas_frd"], ma["alpha_meas_frd"], rel_tol, abs_alpha_tol, NEAR_ZERO_ALPHA
    )
    joint_ok = bool(ma["joint_hold_pass"]) and bool(mb["joint_hold_pass"])
    return {
        "label": f"{run_a['label']} vs {run_b['label']}",
        "pass": ok_a and ok_w and joint_ok,
        "acquisition_attempts_A": int(run_a.get("acquisition_attempts", 1)),
        "acquisition_attempts_B": int(run_b.get("acquisition_attempts", 1)),
        "joint_hold_pass": joint_ok,
        "max_joint_err_A": ma["max_joint_err_rad"],
        "max_joint_err_B": mb["max_joint_err_rad"],
        "a_A": ma["a_meas_frd"].tolist(),
        "a_B": mb["a_meas_frd"].tolist(),
        "alpha_A": ma["alpha_meas_frd"].tolist(),
        "alpha_B": mb["alpha_meas_frd"].tolist(),
        "accel_check": det_a,
        "alpha_check": det_w,
    }


def _record_acq(
    acq_runs: List[Tuple[str, int, List[str]]],
    run: Dict[str, Any],
    label: Optional[str] = None,
) -> None:
    """Append `(case_label, acquisition_attempts, failed_partitions)` from a bench run."""
    acq_runs.append((
        label or str(run.get("label", "unnamed")),
        int(run.get("acquisition_attempts", 1)),
        list(run.get("failed_partitions", [])),
    ))


def _summarize_acquisition(
    acq_runs: Sequence[Tuple[str, int, Sequence[str]]],
) -> Dict[str, Any]:
    """Summarize per-case acquisition attempts and retried cases for JSON auditability."""
    per_case: Dict[str, int] = {}
    retried_cases: List[Dict[str, Any]] = []
    failed_partitions: List[str] = []
    for label, attempts, failed_parts in acq_runs:
        att = int(attempts)
        parts = list(failed_parts)
        per_case[label] = att
        failed_partitions.extend(parts)
        if att > 1 or parts:
            retried_cases.append({
                "case": label,
                "acquisition_attempts": att,
                "failed_partitions": parts,
            })
    return {
        "acquisition_attempts": per_case,
        "max_acquisition_attempts": max(per_case.values(), default=1),
        "retried_cases": retried_cases,
        "failed_partitions": failed_partitions,
    }


def _group_c_minimal_props_and_surfs(
    wing_immersion: float = 0.0,
    swirl_factor: float = 0.0,
    turning_direction: str = "ccw",
    immersed_cp: Tuple[float, float, float] = (-0.12, 0.0, 0.0),
    post_stall_ail: Optional[float] = None,
    post_stall_elev: Optional[float] = None,
    cd_quad_elev: Optional[float] = None,
) -> Tuple[List[PropConfig], Dict[str, SurfOverride]]:
    props = [
        PropConfig(
            name="puller_prop",
            mode="external_thrust",
            thrust_topic="/model/advanced_plane/joint/rotor_puller_joint/cmd_thrust",
            min_thrust=0.0,
            max_thrust=20.0,
            propeller_diameter=0.22,
            position=(0.22, 0.0, 0.0),
            axis=(1.0, 0.0, 0.0),
            immersed_cp=immersed_cp,
            wing_immersion=wing_immersion,
            downstream_distance=0.50,
            wake_efficiency=0.85,
            turning_direction=turning_direction,
            swirl_factor=swirl_factor,
        )
    ]
    surfs = {
        "servo_0": SurfOverride(
            propwash_factor=0.0,
            post_stall_effectiveness=post_stall_ail,
        ),
        "servo_1": SurfOverride(
            propwash_factor=0.0,
            post_stall_effectiveness=post_stall_ail,
        ),
        "servo_2": SurfOverride(
            propeller="puller_prop",
            propwash_factor=0.85,
            downstream_distance=0.72,
            post_stall_effectiveness=post_stall_elev,
            CD_ctrl_quad=cd_quad_elev,
        ),
        "servo_3": SurfOverride(
            propeller="puller_prop",
            propwash_factor=0.85,
            downstream_distance=0.72,
        ),
    }
    return props, surfs


# ---------------------------------------------------------------------------
# Test suites: P0, T1..T14
# ---------------------------------------------------------------------------

def run_p0() -> Dict[str, Any]:
    """P0: Group A baseline + repeatability + upstream alpha == 0.0000 deg anomaly."""
    print("\n=== [P0] Group A Baseline (Upstream AdvancedLiftDrag) ===")
    cases = [
        RunConfig("A_neutral_a2", False, 16.0, 2.0, 0.0, (0.0, 0.0, 0.0, 0.0)),
        RunConfig("A_aileron_right", False, 16.0, 2.0, 0.0, (-0.25, 0.25, 0.0, 0.0)),
        RunConfig("A_elevator_up", False, 16.0, 2.0, 0.0, (0.0, 0.0, 0.25, 0.0)),
        RunConfig("A_elevator_down", False, 16.0, 2.0, 0.0, (0.0, 0.0, -0.25, 0.0)),
        RunConfig("A_rudder_right", False, 16.0, 2.0, 0.0, (0.0, 0.0, 0.0, 0.25)),
        RunConfig("A_prestall_a14.5", False, 16.0, 14.5, 0.0, (0.0, 0.0, 0.0, 0.0)),
        RunConfig("A_poststall_a24", False, 16.0, 24.0, 0.0, (0.0, 0.0, 0.0, 0.0)),
        RunConfig("A_sideslip_b10", False, 16.0, 2.0, 10.0, (0.0, 0.0, 0.0, 0.0)),
    ]

    results = []
    all_pass = True
    for idx, c in enumerate(cases):
        r = run_single_condition(c, validate=(idx == 0))
        cmp = compare_run_to_ref(r, rel_tol=0.005)
        results.append(cmp)
        all_pass = all_pass and cmp["pass"]
        status = "PASS" if cmp["pass"] else "FAIL"
        print(
            f"  [{status}] {c.label:18s} "
            f"a_meas={[round(x, 3) for x in cmp['a_meas']]} "
            f"a_ref={[round(x, 3) for x in cmp['a_ref']]} | "
            f"alpha_meas={[round(x, 3) for x in cmp['alpha_meas']]} "
            f"j_err={cmp['max_joint_err_rad']:.2e}"
        )

    rep_cfg = RunConfig("A_repeat_elev", False, 16.0, 2.0, 0.0, (0.0, 0.0, 0.15, 0.0))
    r1 = run_single_condition(rep_cfg, validate=False)
    r2 = run_single_condition(rep_cfg, validate=False)
    rep_diff_a = float(np.max(np.abs(r1["measured"]["a_meas_frd"] - r2["measured"]["a_meas_frd"])))
    rep_diff_w = float(np.max(np.abs(r1["measured"]["alpha_meas_frd"] - r2["measured"]["alpha_meas_frd"])))
    rep_pass = (rep_diff_a < 1e-9) and (rep_diff_w < 1e-9) and r1["joint_hold_pass"]
    all_pass = all_pass and rep_pass
    print(
        f"  [{'PASS' if rep_pass else 'FAIL'}] Repeatability check: "
        f"max |da|={rep_diff_a:.3e} m/s^2, max |dalpha|={rep_diff_w:.3e} rad/s^2"
    )

    a0_cfg = RunConfig("A_alpha0_anomaly", False, 16.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0), measure_step=1)
    r_a0 = run_single_condition(a0_cfg, validate=False)
    s1 = r_a0["step1"]
    s2 = r_a0["step2"]
    a1_norm = float(np.linalg.norm(s1["a_meas_frd"]))
    a2_norm = float(np.linalg.norm(s2["a_meas_frd"]))
    ref_fixed_a1 = s1["ref_fixed"].lin_accel_frd
    ref_bug_alpha1 = s1["ref_upstream"].ang_accel_frd
    anomaly_confirmed = (
        a1_norm < 1e-9
        and a2_norm > 5.0
        and abs(float(s1["alpha_meas_frd"][1]) - float(ref_bug_alpha1[1])) < 0.05
    )
    all_pass = all_pass and anomaly_confirmed
    print(
        f"  [{'PASS' if anomaly_confirmed else 'FAIL'}] Upstream alpha==0.0000 deg anomaly captured: "
        f"step1 a={np.round(s1['a_meas_frd'], 4).tolist()}, step2 a={np.round(s2['a_meas_frd'], 4).tolist()}"
    )

    return {
        "suite": "p0",
        "pass": all_pass,
        "bench_inertial": {
            "mass_kg": BENCH_MASS,
            "inertia_frd_diag_kgm2": [BENCH_IXX, BENCH_IYY, BENCH_IZZ],
            "cp_flu_m": [-0.12, 0.0, 0.0],
        },
        "baseline_cases": results,
        "repeatability": {
            "pass": rep_pass,
            "max_accel_diff_mps2": rep_diff_a,
            "max_alpha_diff_radps2": rep_diff_w,
        },
        "upstream_alpha0_anomaly": {
            "confirmed": anomaly_confirmed,
            "step1_a_meas_frd": s1["a_meas_frd"].tolist(),
            "step1_alpha_meas_frd": s1["alpha_meas_frd"].tolist(),
            "step1_fixed_ref_a_frd": ref_fixed_a1.tolist(),
            "step1_fixed_ref_alpha_frd": s1["ref_fixed"].ang_accel_frd.tolist(),
            "step1_bug_ref_alpha_frd": ref_bug_alpha1.tolist(),
            "step2_a_meas_frd": s2["a_meas_frd"].tolist(),
            "step2_alpha_meas_frd": s2["alpha_meas_frd"].tolist(),
        },
    }


def run_t1() -> Dict[str, Any]:
    """T1: Group A vs Group B + asymmetric immersed_cp zero-thrust + zero-speed."""
    print("\n=== [T1] Group A vs Group B + Asymmetric immersed_cp + Zero-Speed ===")
    conds = [
        ("neutral_a2", 16.0, 2.0, 0.0, (0.0, 0.0, 0.0, 0.0)),
        ("aileron_right", 16.0, 2.0, 0.0, (-0.25, 0.25, 0.0, 0.0)),
        ("elevator_up", 16.0, 2.0, 0.0, (0.0, 0.0, 0.25, 0.0)),
        ("rudder_right", 16.0, 2.0, 0.0, (0.0, 0.0, 0.0, 0.25)),
        ("prestall_a14.5", 16.0, 14.5, 0.0, (0.0, 0.0, 0.0, 0.0)),
        ("poststall_a24", 16.0, 24.0, 0.0, (0.0, 0.0, 0.0, 0.0)),
        ("sideslip_b10", 16.0, 2.0, 10.0, (0.0, 0.0, 0.0, 0.0)),
    ]
    all_pass = True
    ab_comparisons = []
    for idx, (name, v, a, b, d) in enumerate(conds):
        ra = run_single_condition(RunConfig(f"A_{name}", False, v, a, b, d), validate=False)
        rb = run_single_condition(RunConfig(f"B_{name}", True, v, a, b, d), validate=(idx == 0))
        cmp = compare_two_runs(ra, rb, rel_tol=0.005)
        ab_comparisons.append(cmp)
        all_pass = all_pass and cmp["pass"]
        print(f"  [{'PASS' if cmp['pass'] else 'FAIL'}] {cmp['label']}")

    props_asym, surfs_asym = _group_c_minimal_props_and_surfs(
        wing_immersion=0.25, immersed_cp=(-0.22, 0.05, 0.0)
    )
    ra_ref = run_single_condition(
        RunConfig("A_asym_ref", False, 16.0, 5.0, 0.0, (0.0, 0.0, 0.15, 0.0), measure_step=8),
        validate=False,
    )
    rc_zero = run_single_condition(
        RunConfig(
            "C_asym_cp_T0",
            True,
            16.0,
            5.0,
            0.0,
            (0.0, 0.0, 0.15, 0.0),
            propellers=props_asym,
            surf_overrides=surfs_asym,
            prop_thrusts={"puller_prop": 0.0},
            measure_step=8,
        ),
        validate=True,
    )
    asym_cmp = compare_two_runs(ra_ref, rc_zero, rel_tol=0.005)
    all_pass = all_pass and asym_cmp["pass"]
    print(f"  [{'PASS' if asym_cmp['pass'] else 'FAIL'}] Asymmetric immersed_cp at T=0 vs Group A")

    rz = run_single_condition(
        RunConfig(
            "C_zero_speed_T0",
            True,
            0.0,
            0.0,
            0.0,
            (0.0, 0.0, 0.25, 0.25),
            propellers=props_asym,
            surf_overrides=surfs_asym,
            prop_thrusts={"puller_prop": 0.0},
        ),
        validate=False,
    )
    z_max_a = float(np.max(np.abs(rz["measured"]["a_meas_frd"])))
    z_max_w = float(np.max(np.abs(rz["measured"]["alpha_meas_frd"])))
    z_pass = (z_max_a < 1e-6) and (z_max_w < 1e-6) and rz["joint_hold_pass"]
    all_pass = all_pass and z_pass
    print(
        f"  [{'PASS' if z_pass else 'FAIL'}] Zero-speed (V=0, T=0): "
        f"max |a|={z_max_a:.3e} m/s^2, max |alpha|={z_max_w:.3e} rad/s^2"
    )

    return {
        "suite": "t1",
        "pass": all_pass,
        "ab_comparisons": ab_comparisons,
        "asymmetric_immersed_cp_T0": asym_cmp,
        "zero_speed_T0": {
            "pass": z_pass,
            "max_abs_accel": z_max_a,
            "max_abs_alpha": z_max_w,
        },
    }


def run_t2() -> Dict[str, Any]:
    """T2: Standalone alpha == 0.0000 deg singularity fix verification."""
    print("\n=== [T2] alpha == 0.0000 deg Singularity Fix Verification ===")
    rb = run_single_condition(
        RunConfig("B_alpha0", True, 16.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0), measure_step=1),
        validate=True,
    )
    cmp = compare_run_to_ref(rb, rel_tol=0.005)
    m = rb["measured"]
    finite_ok = bool(np.all(np.isfinite(m["a_meas_frd"])) and np.all(np.isfinite(m["alpha_meas_frd"])))
    nonzero_ok = abs(float(m["a_meas_frd"][0])) > 1.0 and abs(float(m["a_meas_frd"][2])) > 5.0
    lat_ok = (
        abs(float(m["a_meas_frd"][1])) < ABS_ACCEL_TOL
        and abs(float(m["alpha_meas_frd"][0])) < ABS_ALPHA_TOL
        and abs(float(m["alpha_meas_frd"][2])) < ABS_ALPHA_TOL
    )
    passed = cmp["pass"] and finite_ok and nonzero_ok and lat_ok
    print(
        f"  [{'PASS' if passed else 'FAIL'}] B_alpha0 step1: "
        f"a_meas={[round(x, 4) for x in cmp['a_meas']]} ref={[round(x, 4) for x in cmp['a_ref']]}"
    )
    return {
        "suite": "t2",
        "pass": passed,
        "comparison": cmp,
        "finite_ok": finite_ok,
        "nonzero_ok": nonzero_ok,
        "lateral_near_zero_ok": lat_ok,
    }


def run_t3() -> Dict[str, Any]:
    """T3: Static propwash (V_inf=0, T in [0, 2, 4, 6, 8, 10] N) for BOTH +0.25 and -0.25 rad."""
    print("\n=== [T3] Static Propwash at V_inf = 0 (Both +-0.25 rad, Linear Thrust Law) ===")
    props, surfs = _group_c_minimal_props_and_surfs(wing_immersion=0.0)
    thrusts = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]
    records = []
    acq_runs: List[Tuple[str, int, List[str]]] = []
    all_pass = True

    elev_pos_by_T: Dict[float, float] = {}
    elev_neg_by_T: Dict[float, float] = {}
    rud_pos_by_T: Dict[float, float] = {}
    rud_neg_by_T: Dict[float, float] = {}

    for idx, tval in enumerate(thrusts):
        r_neu = run_single_condition(
            RunConfig(f"T3_neu_T{tval:g}", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": tval}),
            validate=(idx == 0),
        )
        r_ep = run_single_condition(
            RunConfig(f"T3_elev_pos_T{tval:g}", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.25, 0.0),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": tval}),
            validate=False,
        )
        r_en = run_single_condition(
            RunConfig(f"T3_elev_neg_T{tval:g}", True, 0.0, 0.0, 0.0, (0.0, 0.0, -0.25, 0.0),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": tval}),
            validate=False,
        )
        r_rp = run_single_condition(
            RunConfig(f"T3_rud_pos_T{tval:g}", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.25),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": tval}),
            validate=False,
        )
        r_rn = run_single_condition(
            RunConfig(f"T3_rud_neg_T{tval:g}", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, -0.25),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": tval}),
            validate=False,
        )
        r_ail = run_single_condition(
            RunConfig(f"T3_ail_T{tval:g}", True, 0.0, 0.0, 0.0, (-0.25, 0.25, 0.0, 0.0),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": tval}),
            validate=False,
        )

        step_runs = (r_neu, r_ep, r_en, r_rp, r_rn, r_ail)
        for r_item in step_runs:
            _record_acq(acq_runs, r_item)
        j_ok = all(r["joint_hold_pass"] for r in step_runs)

        def _dtau(r_def: Dict[str, Any], axis: int) -> Tuple[float, float]:
            m = float(r_def["measured"]["torque_meas_frd"][axis] - r_neu["measured"]["torque_meas_frd"][axis])
            rf = float(r_def["measured"]["ref_fixed"].torque_cg_frd[axis] - r_neu["measured"]["ref_fixed"].torque_cg_frd[axis])
            return m, rf

        ep_m, ep_r = _dtau(r_ep, 1)
        en_m, en_r = _dtau(r_en, 1)
        rp_m, rp_r = _dtau(r_rp, 2)
        rn_m, rn_r = _dtau(r_rn, 2)
        dalpha_ail = float(r_ail["measured"]["alpha_meas_frd"][0] - r_neu["measured"]["alpha_meas_frd"][0])

        elev_pos_by_T[tval] = ep_m
        elev_neg_by_T[tval] = en_m
        rud_pos_by_T[tval] = rp_m
        rud_neg_by_T[tval] = rn_m

        if tval == 0.0:
            ok_e = abs(ep_m) < 1e-6 and abs(en_m) < 1e-6
            ok_r = abs(rp_m) < 1e-6 and abs(rn_m) < 1e-6
            ok_sym = True
        else:
            ok_e = abs(ep_m - ep_r) / abs(ep_r) < 0.02 and abs(en_m - en_r) / abs(en_r) < 0.02
            ok_r = abs(rp_m - rp_r) / abs(rp_r) < 0.02 and abs(rn_m - rn_r) / abs(rn_r) < 0.02
            ok_sym = (
                ep_m > 0.0 and en_m < 0.0 and abs(ep_m + en_m) / abs(ep_m) < 0.02
                and rp_m > 0.0 and rn_m < 0.0 and abs(rp_m + rn_m) / abs(rp_m) < 0.02
            )
        ok_a = abs(dalpha_ail) < ABS_ALPHA_TOL
        pt_pass = j_ok and ok_e and ok_r and ok_sym and ok_a
        all_pass = all_pass and pt_pass
        print(
            f"  [{'PASS' if pt_pass else 'FAIL'}] T={tval:4.1f} N: "
            f"dMy(+/-)={ep_m:+.4f}/{en_m:+.4f} | dMz(+/-)={rp_m:+.4f}/{rn_m:+.4f} | ail={dalpha_ail:+.2e}"
        )
        records.append({
            "T_N": tval,
            "pass": pt_pass,
            "joint_hold_pass": j_ok,
            "dtau_elev_pos_meas": ep_m,
            "dtau_elev_pos_ref": ep_r,
            "dtau_elev_neg_meas": en_m,
            "dtau_elev_neg_ref": en_r,
            "dtau_rud_pos_meas": rp_m,
            "dtau_rud_pos_ref": rp_r,
            "dtau_rud_neg_meas": rn_m,
            "dtau_rud_neg_ref": rn_r,
            "dalpha_ail_meas": dalpha_ail,
            "acquisition_attempts": {
                r_item["label"]: int(r_item.get("acquisition_attempts", 1))
                for r_item in step_runs
            },
            "max_acquisition_attempts": max(
                int(r_item.get("acquisition_attempts", 1)) for r_item in step_runs
            ),
        })

    ratios = {
        "elev_pos_4_over_2": elev_pos_by_T[4.0] / elev_pos_by_T[2.0],
        "elev_pos_8_over_4": elev_pos_by_T[8.0] / elev_pos_by_T[4.0],
        "elev_pos_10_over_2": elev_pos_by_T[10.0] / elev_pos_by_T[2.0],
        "elev_neg_4_over_2": elev_neg_by_T[4.0] / elev_neg_by_T[2.0],
        "elev_neg_8_over_4": elev_neg_by_T[8.0] / elev_neg_by_T[4.0],
        "rud_pos_4_over_2": rud_pos_by_T[4.0] / rud_pos_by_T[2.0],
        "rud_pos_8_over_4": rud_pos_by_T[8.0] / rud_pos_by_T[4.0],
        "rud_neg_4_over_2": rud_neg_by_T[4.0] / rud_neg_by_T[2.0],
        "rud_neg_8_over_4": rud_neg_by_T[8.0] / rud_neg_by_T[4.0],
    }
    lin_pass = (
        abs(ratios["elev_pos_4_over_2"] - 2.0) < 0.04
        and abs(ratios["elev_pos_8_over_4"] - 2.0) < 0.04
        and abs(ratios["elev_pos_10_over_2"] - 5.0) < 0.10
        and abs(ratios["elev_neg_4_over_2"] - 2.0) < 0.04
        and abs(ratios["elev_neg_8_over_4"] - 2.0) < 0.04
        and abs(ratios["rud_pos_4_over_2"] - 2.0) < 0.04
        and abs(ratios["rud_pos_8_over_4"] - 2.0) < 0.04
        and abs(ratios["rud_neg_4_over_2"] - 2.0) < 0.04
        and abs(ratios["rud_neg_8_over_4"] - 2.0) < 0.04
    )
    all_pass = all_pass and lin_pass
    print(f"  [{'PASS' if lin_pass else 'FAIL'}] Linearity ratios (+/-): { {k: round(v, 4) for k, v in ratios.items()} }")
    return {
        "suite": "t3",
        "pass": all_pass,
        "points": records,
        "linearity_ratios": ratios,
        **_summarize_acquisition(acq_runs),
    }


def run_t4() -> Dict[str, Any]:
    """T4: Forward-speed decay at fixed T=6 N across V_inf in [0, 8, 16, 30] m/s."""
    print("\n=== [T4] Forward-Speed Propwash Decay (T = 6 N) ===")
    props, surfs = _group_c_minimal_props_and_surfs(wing_immersion=0.0)
    speeds = [0.0, 8.0, 16.0, 30.0]
    t_fixed = 6.0
    records = []
    acq_runs: List[Tuple[str, int, List[str]]] = []
    ratios_pos_v = []
    all_pass = True

    for v in speeds:
        r_neu_off = run_single_condition(
            RunConfig(f"T4_neu_off_V{v:g}", True, v, 2.0 if v > 0 else 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": 0.0}),
            validate=False,
        )
        r_el_off = run_single_condition(
            RunConfig(f"T4_el_off_V{v:g}", True, v, 2.0 if v > 0 else 0.0, 0.0, (0.0, 0.0, 0.25, 0.0),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": 0.0}),
            validate=False,
        )
        r_neu_on = run_single_condition(
            RunConfig(f"T4_neu_on_V{v:g}", True, v, 2.0 if v > 0 else 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": t_fixed}),
            validate=False,
        )
        r_el_on = run_single_condition(
            RunConfig(f"T4_el_on_V{v:g}", True, v, 2.0 if v > 0 else 0.0, 0.0, (0.0, 0.0, 0.25, 0.0),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": t_fixed}),
            validate=False,
        )

        step_runs = (r_neu_off, r_el_off, r_neu_on, r_el_on)
        for r_item in step_runs:
            _record_acq(acq_runs, r_item)
        j_ok = all(r["joint_hold_pass"] for r in step_runs)
        dtau_off = float(r_el_off["measured"]["torque_meas_frd"][1] - r_neu_off["measured"]["torque_meas_frd"][1])
        dtau_on = float(r_el_on["measured"]["torque_meas_frd"][1] - r_neu_on["measured"]["torque_meas_frd"][1])
        dtau_off_ref = float(r_el_off["measured"]["ref_fixed"].torque_cg_frd[1] - r_neu_off["measured"]["ref_fixed"].torque_cg_frd[1])
        dtau_on_ref = float(r_el_on["measured"]["ref_fixed"].torque_cg_frd[1] - r_neu_on["measured"]["ref_fixed"].torque_cg_frd[1])

        rel_err_on = abs(dtau_on - dtau_on_ref) / abs(dtau_on_ref)
        if v == 0.0:
            gain_meas = None
            gain_ref = None
            pt_pass = j_ok and (rel_err_on < 0.02) and (dtau_on > 1.0)
            print(f"  [{'PASS' if pt_pass else 'FAIL'}] V= 0.0 m/s: dMy_on={dtau_on:+.4f} (ref {dtau_on_ref:+.4f})")
        else:
            gain_meas = dtau_on / dtau_off
            gain_ref = dtau_on_ref / dtau_off_ref
            ratios_pos_v.append(gain_meas)
            pt_pass = j_ok and (rel_err_on < 0.02) and (abs(gain_meas - gain_ref) / gain_ref < 0.02)
            print(f"  [{'PASS' if pt_pass else 'FAIL'}] V={v:4.1f} m/s: gain={gain_meas:.4f} (ref {gain_ref:.4f})")

        all_pass = all_pass and pt_pass
        records.append({
            "V_inf": v,
            "pass": pt_pass,
            "joint_hold_pass": j_ok,
            "dtau_off_meas": dtau_off,
            "dtau_on_meas": dtau_on,
            "dtau_off_ref": dtau_off_ref,
            "dtau_on_ref": dtau_on_ref,
            "gain_ratio_meas": gain_meas,
            "gain_ratio_ref": gain_ref,
            "acquisition_attempts": {
                r_item["label"]: int(r_item.get("acquisition_attempts", 1))
                for r_item in step_runs
            },
            "max_acquisition_attempts": max(
                int(r_item.get("acquisition_attempts", 1)) for r_item in step_runs
            ),
        })

    mono_pass = len(ratios_pos_v) == 3 and ratios_pos_v[0] > ratios_pos_v[1] > ratios_pos_v[2] > 1.0
    all_pass = all_pass and mono_pass
    print(f"  [{'PASS' if mono_pass else 'FAIL'}] Monotonic decay toward 1.0 (V>0): {[round(x, 4) for x in ratios_pos_v]}")
    return {
        "suite": "t4",
        "pass": all_pass,
        "points": records,
        "monotonic_decay_pass": mono_pass,
        **_summarize_acquisition(acq_runs),
    }


def run_t5() -> Dict[str, Any]:
    """T5: Blown-wing stall delay (V=10 m/s, alpha=24 deg, wing_immersion=0.25, T in [0, 6, 10])."""
    print("\n=== [T5] Blown-Wing Stall Delay (V=10 m/s, alpha=24 deg, wing_immersion=0.25) ===")
    props, surfs = _group_c_minimal_props_and_surfs(wing_immersion=0.25)
    alpha_rad = 24.0 * ar.DEG2RAD

    def lift_from_frd(f_frd: np.ndarray) -> float:
        return float(-f_frd[2] * math.cos(alpha_rad) + f_frd[0] * math.sin(alpha_rad))

    r0 = run_single_condition(
        RunConfig("T5_T0", True, 10.0, 24.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": 0.0}),
        validate=True,
    )
    L0_meas = lift_from_frd(r0["measured"]["force_meas_frd"])
    L0_ref = lift_from_frd(r0["measured"]["ref_fixed"].force_frd)

    all_pass = True
    records = []
    dL_prev = 0.0
    for tval in [6.0, 10.0]:
        rt = run_single_condition(
            RunConfig(f"T5_T{tval:g}", True, 10.0, 24.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                      propellers=props, surf_overrides=surfs, prop_thrusts={"puller_prop": tval}),
            validate=False,
        )
        Lt_meas = lift_from_frd(rt["measured"]["force_meas_frd"])
        Lt_ref = lift_from_frd(rt["measured"]["ref_fixed"].force_frd)
        dL_meas = Lt_meas - L0_meas
        dL_ref = Lt_ref - L0_ref
        rel_err = abs(dL_meas - dL_ref) / abs(dL_ref) if abs(dL_ref) > 1e-6 else float("inf")
        a_loc = rt["measured"]["ref_fixed"].prop_diagnostics["puller_prop"]["alpha_local_deg"]
        pt_pass = (rel_err < 0.03) and (dL_meas > dL_prev) and (a_loc < 19.43)
        dL_prev = dL_meas
        all_pass = all_pass and pt_pass
        print(f"  [{'PASS' if pt_pass else 'FAIL'}] T={tval:4.1f} N: dF_L={dL_meas:+.4f} N (ref {dL_ref:+.4f} N, err={rel_err*100:.2f}%)")
        records.append({
            "T_N": tval, "pass": pt_pass, "L_meas": Lt_meas, "dL_meas": dL_meas,
            "dL_ref": dL_ref, "rel_err": rel_err, "alpha_local_deg": a_loc,
        })

    return {"suite": "t5", "pass": all_pass, "L0_meas": L0_meas, "L0_ref": L0_ref, "points": records}


def run_t6() -> Dict[str, Any]:
    """T6: Stall effectiveness attenuation x propwash recovery (V=10, alpha=28 deg)."""
    print("\n=== [T6] Stall Effectiveness Attenuation x Propwash Recovery ===")
    props, surfs = _group_c_minimal_props_and_surfs(
        wing_immersion=0.0, post_stall_ail=0.30, post_stall_elev=0.55
    )

    def measure_pair(tval: float, use_atten: bool) -> Dict[str, Any]:
        s_ov = surfs if use_atten else _group_c_minimal_props_and_surfs(wing_immersion=0.0)[1]
        r_neu = run_single_condition(
            RunConfig(f"T6_neu_T{tval:g}", True, 10.0, 28.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                      propellers=props, surf_overrides=s_ov, prop_thrusts={"puller_prop": tval}),
            validate=False,
        )
        r_ail = run_single_condition(
            RunConfig(f"T6_ail_T{tval:g}", True, 10.0, 28.0, 0.0, (-0.25, 0.25, 0.0, 0.0),
                      propellers=props, surf_overrides=s_ov, prop_thrusts={"puller_prop": tval}),
            validate=False,
        )
        r_elev = run_single_condition(
            RunConfig(f"T6_elev_T{tval:g}", True, 10.0, 28.0, 0.0, (0.0, 0.0, 0.25, 0.0),
                      propellers=props, surf_overrides=s_ov, prop_thrusts={"puller_prop": tval}),
            validate=False,
        )
        j_ok = all(r["joint_hold_pass"] for r in (r_neu, r_ail, r_elev))
        return {
            "joint_hold_pass": j_ok,
            "dMx_ail_meas": float(r_ail["measured"]["torque_meas_frd"][0] - r_neu["measured"]["torque_meas_frd"][0]),
            "dMx_ail_ref": float(r_ail["measured"]["ref_fixed"].torque_cg_frd[0] - r_neu["measured"]["ref_fixed"].torque_cg_frd[0]),
            "dMy_elev_meas": float(r_elev["measured"]["torque_meas_frd"][1] - r_neu["measured"]["torque_meas_frd"][1]),
            "dMy_elev_ref": float(r_elev["measured"]["ref_fixed"].torque_cg_frd[1] - r_neu["measured"]["ref_fixed"].torque_cg_frd[1]),
        }

    base_T0 = measure_pair(0.0, use_atten=False)
    att_T0 = measure_pair(0.0, use_atten=True)
    att_T8 = measure_pair(8.0, use_atten=True)

    ail_atten_ratio = att_T0["dMx_ail_meas"] / base_T0["dMx_ail_meas"]
    elev_atten_ratio = att_T0["dMy_elev_meas"] / base_T0["dMy_elev_meas"]
    elev_recovery = att_T8["dMy_elev_meas"] / att_T0["dMy_elev_meas"]
    ail_drift = abs(att_T8["dMx_ail_meas"] - att_T0["dMx_ail_meas"]) / max(abs(att_T0["dMx_ail_meas"]), 1e-6)
    elev_T8_err = abs(att_T8["dMy_elev_meas"] - att_T8["dMy_elev_ref"]) / abs(att_T8["dMy_elev_ref"])
    ail_T0_err = abs(att_T0["dMx_ail_meas"] - att_T0["dMx_ail_ref"]) / abs(att_T0["dMx_ail_ref"])

    passed = (
        base_T0["joint_hold_pass"] and att_T0["joint_hold_pass"] and att_T8["joint_hold_pass"]
        and ail_atten_ratio < 0.50 and elev_atten_ratio < 0.70 and elev_recovery > 2.5
        and ail_drift < 0.02 and elev_T8_err < 0.03 and ail_T0_err < 0.03
    )
    print(
        f"  [{'PASS' if passed else 'FAIL'}] T=0 atten: ail={ail_atten_ratio:.3f}, elev={elev_atten_ratio:.3f} | "
        f"T=8 recovery: elev={elev_recovery:.2f}x, ail_drift={ail_drift*100:.2f}%"
    )
    return {
        "suite": "t6", "pass": passed, "unattenuated_T0": base_T0,
        "attenuated_T0": att_T0, "attenuated_T8": att_T8,
        "ail_atten_ratio": ail_atten_ratio, "elev_atten_ratio": elev_atten_ratio,
        "elev_recovery_ratio": elev_recovery, "ail_drift_frac": ail_drift,
    }


def run_t7() -> Dict[str, Any]:
    """T7: (A) Quadratic parasitic drag at true +-0.30 rad & total drag >= 0;
    (B) Low-speed blown-elevator non-negative drag regression."""
    print("\n=== [T7] Quadratic Parasitic Drag (+-0.30 rad) & Low-Speed Blown-Elevator Regression ===")
    alpha_rad = 2.0 * ar.DEG2RAD

    def drag_from_frd(f_frd: np.ndarray, a_rad: float) -> float:
        return float(-f_frd[0] * math.cos(a_rad) - f_frd[2] * math.sin(a_rad))

    all_pass = True
    records_a = []
    D_neutral = None
    for delta in [0.0, 0.30, -0.30]:
        r_lin = run_single_condition(
            RunConfig(f"T7a_lin_d{delta:+.2f}", True, 16.0, 2.0, 0.0, (0.0, 0.0, delta, 0.0), measure_step=8),
            validate=False,
        )
        r_quad = run_single_condition(
            RunConfig(
                f"T7a_quad_d{delta:+.2f}", True, 16.0, 2.0, 0.0, (0.0, 0.0, delta, 0.0),
                surf_overrides={"servo_2": SurfOverride(CD_ctrl_quad=0.04)}, measure_step=8,
            ),
            validate=(delta == 0.30),
        )
        j_ok = bool(r_lin["joint_hold_pass"]) and bool(r_quad["joint_hold_pass"])
        D_lin = drag_from_frd(r_lin["measured"]["force_meas_frd"], alpha_rad)
        D_quad = drag_from_frd(r_quad["measured"]["force_meas_frd"], alpha_rad)
        dD_para = D_quad - D_lin
        dD_para_ref = (
            drag_from_frd(r_quad["measured"]["ref_fixed"].force_frd, alpha_rad)
            - drag_from_frd(r_lin["measured"]["ref_fixed"].force_frd, alpha_rad)
        )
        if delta == 0.0:
            D_neutral = D_quad
            ok_para = abs(dD_para) < 1e-4
        else:
            ok_para = (dD_para > 0.0) and (abs(dD_para - dD_para_ref) / abs(dD_para_ref) < 0.02)
        ok_tot = D_quad >= 0.0
        pt_pass = j_ok and ok_para and ok_tot
        all_pass = all_pass and pt_pass
        print(
            f"  [{'PASS' if pt_pass else 'FAIL'}] [T7a] d={delta:+.2f} "
            f"(actual={r_quad['deltas_actual_in'][2]:+.6f}, max_jerr={max(r_lin['max_joint_err_rad'], r_quad['max_joint_err_rad']):.2e}): "
            f"dD_quad={dD_para:+.5f} N (ref {dD_para_ref:+.5f} N), D_total={D_quad:.4f} N"
        )
        records_a.append({
            "delta_cmd_rad": delta,
            "delta_actual_lin_rad": r_lin["deltas_actual_in"][2],
            "delta_actual_quad_rad": r_quad["deltas_actual_in"][2],
            "max_joint_err_rad": max(r_lin["max_joint_err_rad"], r_quad["max_joint_err_rad"]),
            "joint_hold_pass": j_ok,
            "measure_step": r_quad["measure_step"],
            "v_world_in_quad": r_quad["measured"]["v_world_in"],
            "omega_frd_in_quad": r_quad["measured"]["omega_frd_in"],
            "pass": pt_pass,
            "D_lin_N": D_lin,
            "D_quad_N": D_quad,
            "dD_parasitic_meas_N": dD_para,
            "dD_parasitic_ref_N": dD_para_ref,
            "total_drag_non_negative": ok_tot,
        })

    records_b = []
    for cd_quad in [0.0, 0.04]:
        props, surfs = _group_c_minimal_props_and_surfs(
            wing_immersion=0.0, swirl_factor=0.0, cd_quad_elev=cd_quad
        )
        for tval in [0.0, 6.0]:
            for delta in [0.0, 0.25, -0.25]:
                r = run_single_condition(
                    RunConfig(
                        f"T7b_q{cd_quad:g}_T{tval:g}_d{delta:+.2f}", True, 1.0, 0.0, 0.0,
                        (0.0, 0.0, delta, 0.0), propellers=props, surf_overrides=surfs,
                        prop_thrusts={"puller_prop": tval}, enable_status_topic=True,
                        status_rate_hz=0.0, measure_step=8,
                    ),
                    validate=False,
                )
                m = r["measured"]
                j_ok = bool(m["joint_hold_pass"])
                fx_meas = float(m["force_meas_frd"][0])
                fx_ref = float(m["ref_fixed"].force_frd[0])
                D_tot = -fx_meas
                st = m["status"] or {}
                fx_slip = float(st.get("ctrl_slip_force_frd", [0.0, 0.0, 0.0])[0])
                fx_slip_ref = float(m["ref_fixed"].ctrl_slip_force_frd[0])

                abs_err = abs(fx_meas - fx_ref)
                ref_ok = (abs_err < 1e-3) if abs(fx_ref) < 0.05 else (abs_err / abs(fx_ref) < 0.02)
                ok_drag = (D_tot >= -1e-6) and (fx_slip <= 1e-6)
                pt_pass = j_ok and ref_ok and ok_drag
                all_pass = all_pass and pt_pass
                print(
                    f"  [{'PASS' if pt_pass else 'FAIL'}] [T7b] CDq={cd_quad:.2f} T={tval:g}N d={delta:+.2f}: "
                    f"D_tot={D_tot:+.6f}N (ref {-fx_ref:+.6f}N), Fx_slip={fx_slip:+.6f}N"
                )
                records_b.append({
                    "CD_ctrl_quad": cd_quad, "T_N": tval, "delta_cmd_rad": delta,
                    "delta_actual_rad": m["deltas_actual_in"][2],
                    "max_joint_err_rad": m["max_joint_err_rad"], "joint_hold_pass": j_ok,
                    "D_total_N": D_tot, "D_total_ref_N": -fx_ref,
                    "Fx_slip_N": fx_slip, "Fx_slip_ref_N": fx_slip_ref, "pass": pt_pass,
                })

    return {
        "suite": "t7",
        "pass": all_pass,
        "part_a_quad_drag": records_a,
        "part_b_low_speed_blown_regression": records_b,
        "note": f"T7a neutral D={D_neutral:.4f} N; T7b confirms D_tot>=0 & Fx_slip<=0.",
    }


def run_t8() -> Dict[str, Any]:
    """T8: (A) Twin-propeller differential propwash; (B) Tiltrotor <axis_link> wake exit."""
    print("\n=== [T8] Twin-Prop Differential Propwash & Tiltrotor Wake Exit ===")
    all_pass = True

    twin_props = [
        PropConfig(
            name="prop_left", mode="external_thrust", thrust_topic="/wt/twin/left/cmd_thrust",
            position=(0.22, 0.35, 0.0), axis=(1.0, 0.0, 0.0), immersed_cp=(-0.12, 0.35, 0.0),
            wing_immersion=0.15, downstream_distance=0.45, wake_efficiency=0.85,
            turning_direction="ccw", swirl_factor=0.0,
        ),
        PropConfig(
            name="prop_right", mode="external_thrust", thrust_topic="/wt/twin/right/cmd_thrust",
            position=(0.22, -0.35, 0.0), axis=(1.0, 0.0, 0.0), immersed_cp=(-0.12, -0.35, 0.0),
            wing_immersion=0.15, downstream_distance=0.45, wake_efficiency=0.85,
            turning_direction="cw", swirl_factor=0.0,
        ),
    ]
    twin_surfs = {
        "servo_0": SurfOverride(propeller="prop_left", propwash_factor=0.85, downstream_distance=0.45),
        "servo_1": SurfOverride(propeller="prop_right", propwash_factor=0.85, downstream_distance=0.45),
        "servo_2": SurfOverride(propwash_factor=0.0),
        "servo_3": SurfOverride(propwash_factor=0.0),
    }

    r_neu = run_single_condition(
        RunConfig("T8a_twin_neu", True, 10.0, 4.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  propellers=twin_props, surf_overrides=twin_surfs,
                  prop_thrusts={"prop_left": 8.0, "prop_right": 2.0}, enable_status_topic=True),
        validate=True,
    )
    r_left = run_single_condition(
        RunConfig("T8a_twin_left_elevon", True, 10.0, 4.0, 0.0, (-0.25, 0.0, 0.0, 0.0),
                  propellers=twin_props, surf_overrides=twin_surfs,
                  prop_thrusts={"prop_left": 8.0, "prop_right": 2.0}, enable_status_topic=True),
        validate=False,
    )
    r_right = run_single_condition(
        RunConfig("T8a_twin_right_elevon", True, 10.0, 4.0, 0.0, (0.0, 0.25, 0.0, 0.0),
                  propellers=twin_props, surf_overrides=twin_surfs,
                  prop_thrusts={"prop_left": 8.0, "prop_right": 2.0}, enable_status_topic=True),
        validate=False,
    )

    mx_wing_meas = float(r_neu["measured"]["torque_meas_frd"][0])
    mx_wing_ref = float(r_neu["measured"]["ref_fixed"].torque_cg_frd[0])
    dmx_left_m = float(r_left["measured"]["torque_meas_frd"][0] - mx_wing_meas)
    dmx_left_r = float(r_left["measured"]["ref_fixed"].torque_cg_frd[0] - mx_wing_ref)
    dmx_right_m = float(r_right["measured"]["torque_meas_frd"][0] - mx_wing_meas)
    dmx_right_r = float(r_right["measured"]["ref_fixed"].torque_cg_frd[0] - mx_wing_ref)

    t8a_pass = (
        r_neu["joint_hold_pass"] and r_left["joint_hold_pass"] and r_right["joint_hold_pass"]
        and mx_wing_meas > 0.1
        and abs(mx_wing_meas - mx_wing_ref) / abs(mx_wing_ref) < 0.02
        and abs(dmx_left_m - dmx_left_r) / abs(dmx_left_r) < 0.02
        and abs(dmx_right_m - dmx_right_r) / abs(dmx_right_r) < 0.02
        and dmx_left_m > dmx_right_m * 1.25
    )
    all_pass = all_pass and t8a_pass
    print(
        f"  [{'PASS' if t8a_pass else 'FAIL'}] [T8a] Twin diff: Mx_wing={mx_wing_meas:+.4f}, "
        f"dMx_left={dmx_left_m:+.4f} > dMx_right={dmx_right_m:+.4f}"
    )

    tilt_prop = [
        PropConfig(
            name="tilt_prop", mode="external_thrust", thrust_topic="/wt/tilt/cmd_thrust",
            position=(0.22, 0.0, 0.0), axis=(1.0, 0.0, 0.0),
            axis_link="tilt_nacelle", axis_in_link=(1.0, 0.0, 0.0),
            immersed_cp=(-0.12, 0.0, 0.0), wing_immersion=0.0,
            downstream_distance=0.50, wake_efficiency=0.85,
        )
    ]
    tilt_surfs = {"servo_2": SurfOverride(propeller="tilt_prop", propwash_factor=0.85, downstream_distance=0.72)}

    r_base_T0 = run_single_condition(
        RunConfig("T8b_tilt0_T0", True, 10.0, 0.0, 0.0, (0.0, 0.0, 0.25, 0.0),
                  propellers=tilt_prop, surf_overrides=tilt_surfs, prop_thrusts={"tilt_prop": 0.0},
                  tilt_nacelle_angle_rad=0.0, enable_status_topic=True),
        validate=True,
    )
    r_tilt0 = run_single_condition(
        RunConfig("T8b_tilt0_T8", True, 10.0, 0.0, 0.0, (0.0, 0.0, 0.25, 0.0),
                  propellers=tilt_prop, surf_overrides=tilt_surfs, prop_thrusts={"tilt_prop": 8.0},
                  tilt_nacelle_angle_rad=0.0, enable_status_topic=True),
        validate=False,
    )
    r_tilt90 = run_single_condition(
        RunConfig("T8b_tilt90_T8", True, 10.0, 0.0, 0.0, (0.0, 0.0, 0.25, 0.0),
                  propellers=tilt_prop, surf_overrides=tilt_surfs, prop_thrusts={"tilt_prop": 8.0},
                  tilt_nacelle_angle_rad=-0.5 * math.pi, enable_status_topic=True),
        validate=False,
    )

    wa_0 = float((r_tilt0["measured"]["status"] or {}).get("propellers", [{}])[0].get("wake_alignment", -1.0))
    wa_90 = float((r_tilt90["measured"]["status"] or {}).get("propellers", [{}])[0].get("wake_alignment", -1.0))
    ay_base = float(r_base_T0["measured"]["alpha_meas_frd"][1])
    ay_0 = float(r_tilt0["measured"]["alpha_meas_frd"][1])
    ay_0_ref = float(r_tilt0["measured"]["ref_fixed"].ang_accel_frd[1])
    ay_90 = float(r_tilt90["measured"]["alpha_meas_frd"][1])
    resid_90 = abs(ay_90 - ay_base)

    t8b_pass = (
        r_base_T0["joint_hold_pass"] and r_tilt0["joint_hold_pass"] and r_tilt90["joint_hold_pass"]
        and abs(wa_0 - 1.0) < 1e-4 and abs(wa_90) < 1e-6
        and (ay_0 - ay_base) > 10.0 and abs(ay_0 - ay_0_ref) / abs(ay_0_ref) < 0.02
        and resid_90 < ABS_ALPHA_TOL
    )
    all_pass = all_pass and t8b_pass
    print(
        f"  [{'PASS' if t8b_pass else 'FAIL'}] [T8b] Tilt wake exit: 0deg wa={wa_0:.6f} ay={ay_0:+.3f} | "
        f"90deg wa={wa_90:.6f} ay={ay_90:+.3f} (|resid|={resid_90:.2e})"
    )

    return {
        "suite": "t8", "pass": all_pass,
        "part_a_twin_diff": {
            "pass": t8a_pass, "mx_wing_meas": mx_wing_meas, "mx_wing_ref": mx_wing_ref,
            "dmx_left_meas": dmx_left_m, "dmx_left_ref": dmx_left_r,
            "dmx_right_meas": dmx_right_m, "dmx_right_ref": dmx_right_r,
        },
        "part_b_tilt_wake_exit": {
            "pass": t8b_pass, "wake_alignment_0deg": wa_0, "wake_alignment_90deg": wa_90,
            "alpha_y_base_T0": ay_base, "alpha_y_tilt0_T8": ay_0, "alpha_y_tilt0_ref": ay_0_ref,
            "alpha_y_tilt90_T8": ay_90, "residual_90deg_radps2": resid_90,
        },
    }


def run_t9_swirl() -> Dict[str, Any]:
    """T9-swirl: Spiraling slipstream yaw polarity & symmetric counter-rotating cancellation."""
    print("\n=== [T9-swirl] Spiraling Slipstream Polarity & Counter-Rotating Cancellation ===")
    props_ccw, surfs = _group_c_minimal_props_and_surfs(
        wing_immersion=0.25, swirl_factor=0.06, turning_direction="ccw"
    )
    props_cw, _ = _group_c_minimal_props_and_surfs(
        wing_immersion=0.25, swirl_factor=0.06, turning_direction="cw"
    )

    r_ccw = run_single_condition(
        RunConfig("T9_ccw", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  propellers=props_ccw, surf_overrides=surfs, prop_thrusts={"puller_prop": 8.0}),
        validate=True,
    )
    r_cw = run_single_condition(
        RunConfig("T9_cw", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  propellers=props_cw, surf_overrides=surfs, prop_thrusts={"puller_prop": 8.0}),
        validate=False,
    )

    az_ccw = float(r_ccw["measured"]["alpha_meas_frd"][2])
    az_ccw_ref = float(r_ccw["measured"]["ref_fixed"].ang_accel_frd[2])
    az_cw = float(r_cw["measured"]["alpha_meas_frd"][2])
    az_cw_ref = float(r_cw["measured"]["ref_fixed"].ang_accel_frd[2])

    props_pair = [
        PropConfig(
            name="prop_left", thrust_topic="/model/advanced_plane/joint/rotor_left/cmd_thrust",
            position=(0.22, 0.25, 0.0), axis=(1.0, 0.0, 0.0), immersed_cp=(-0.12, 0.25, 0.0),
            wing_immersion=0.25, downstream_distance=0.50, wake_efficiency=0.85,
            turning_direction="ccw", swirl_factor=0.06,
        ),
        PropConfig(
            name="prop_right", thrust_topic="/model/advanced_plane/joint/rotor_right/cmd_thrust",
            position=(0.22, -0.25, 0.0), axis=(1.0, 0.0, 0.0), immersed_cp=(-0.12, -0.25, 0.0),
            wing_immersion=0.25, downstream_distance=0.50, wake_efficiency=0.85,
            turning_direction="cw", swirl_factor=0.06,
        ),
    ]
    r_pair = run_single_condition(
        RunConfig("T9_pair_cancel", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  propellers=props_pair, prop_thrusts={"prop_left": 8.0, "prop_right": 8.0}),
        validate=True,
    )
    az_pair = float(r_pair["measured"]["alpha_meas_frd"][2])

    ok_ccw = (az_ccw < -0.1) and (abs(az_ccw - az_ccw_ref) / abs(az_ccw_ref) < 0.03)
    ok_cw = (az_cw > 0.1) and (abs(az_cw - az_cw_ref) / abs(az_cw_ref) < 0.03)
    ok_sym = abs(az_ccw + az_cw) < ABS_ALPHA_TOL
    ok_pair = abs(az_pair) < ABS_ALPHA_TOL
    passed = ok_ccw and ok_cw and ok_sym and ok_pair
    print(f"  [{'PASS' if passed else 'FAIL'}] ccw az={az_ccw:+.4f}, cw az={az_cw:+.4f}, pair az={az_pair:+.2e}")
    return {
        "suite": "t9_swirl", "pass": passed,
        "ccw_alpha_z": az_ccw, "ccw_alpha_z_ref": az_ccw_ref,
        "cw_alpha_z": az_cw, "cw_alpha_z_ref": az_cw_ref, "pair_alpha_z": az_pair,
    }


def run_t9_full() -> Dict[str, Any]:
    """T9-full: Combined builtin reaction torque + spiraling slipstream (roll & yaw) + pair cancel."""
    print("\n=== [T9-full] Combined Builtin Reaction Torque + Swirl Polarity ===")

    def _prop(name: str, topic: str, tdir: str, y_flu: float = 0.0) -> PropConfig:
        return PropConfig(
            name=name, mode="builtin", cmd_topic=topic,
            max_thrust=10.0, max_rpm=12000.0, thrust_expo=0.0,
            torque_ratio=0.018, rotor_inertia=0.0, pitch_speed=0.0, momentum_drag_coeff=0.0,
            propeller_diameter=0.22, position=(0.22, y_flu, 0.0), axis=(1.0, 0.0, 0.0),
            immersed_cp=(-0.12, y_flu, 0.0), wing_immersion=0.25,
            downstream_distance=0.50, wake_efficiency=0.85,
            turning_direction=tdir, swirl_factor=0.06,
        )

    r_ccw = run_single_condition(
        RunConfig("T9full_ccw", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  propellers=[_prop("p0", "/wt/t9/ccw", "ccw", 0.0)],
                  prop_cmds={"p0": 0.8}, enable_status_topic=True),
        validate=True,
    )
    r_cw = run_single_condition(
        RunConfig("T9full_cw", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  propellers=[_prop("p0", "/wt/t9/cw", "cw", 0.0)],
                  prop_cmds={"p0": 0.8}, enable_status_topic=True),
        validate=False,
    )
    r_pair = run_single_condition(
        RunConfig("T9full_pair", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  propellers=[
                      _prop("p_left", "/wt/t9/left", "ccw", +0.35),
                      _prop("p_right", "/wt/t9/right", "cw", -0.35),
                  ],
                  prop_cmds={"p_left": 0.8, "p_right": 0.8}, enable_status_topic=True),
        validate=True,
    )

    ax_ccw, az_ccw = float(r_ccw["measured"]["alpha_meas_frd"][0]), float(r_ccw["measured"]["alpha_meas_frd"][2])
    ax_ccw_r, az_ccw_r = float(r_ccw["measured"]["ref_fixed"].ang_accel_frd[0]), float(r_ccw["measured"]["ref_fixed"].ang_accel_frd[2])
    ax_cw, az_cw = float(r_cw["measured"]["alpha_meas_frd"][0]), float(r_cw["measured"]["alpha_meas_frd"][2])
    ax_cw_r, az_cw_r = float(r_cw["measured"]["ref_fixed"].ang_accel_frd[0]), float(r_cw["measured"]["ref_fixed"].ang_accel_frd[2])
    ax_pair, az_pair = float(r_pair["measured"]["alpha_meas_frd"][0]), float(r_pair["measured"]["alpha_meas_frd"][2])

    ok_ccw = (
        ax_ccw < -0.1 and az_ccw < -0.1
        and abs(ax_ccw - ax_ccw_r) / abs(ax_ccw_r) < 0.02
        and abs(az_ccw - az_ccw_r) / abs(az_ccw_r) < 0.02
    )
    ok_cw = (
        ax_cw > 0.1 and az_cw > 0.1
        and abs(ax_cw - ax_cw_r) / abs(ax_cw_r) < 0.02
        and abs(az_cw - az_cw_r) / abs(az_cw_r) < 0.02
    )
    ok_sym = abs(ax_ccw + ax_cw) < ABS_ALPHA_TOL and abs(az_ccw + az_cw) < ABS_ALPHA_TOL
    ok_pair = abs(ax_pair) < ABS_ALPHA_TOL and abs(az_pair) < ABS_ALPHA_TOL
    passed = ok_ccw and ok_cw and ok_sym and ok_pair

    print(
        f"  [{'PASS' if passed else 'FAIL'}] ccw roll={ax_ccw:+.4f}, yaw={az_ccw:+.4f} | "
        f"cw roll={ax_cw:+.4f}, yaw={az_cw:+.4f} | pair roll={ax_pair:+.2e}, yaw={az_pair:+.2e}"
    )
    return {
        "suite": "t9_full", "pass": passed,
        "ccw": {"alpha_x": ax_ccw, "alpha_x_ref": ax_ccw_r, "alpha_z": az_ccw, "alpha_z_ref": az_ccw_r},
        "cw": {"alpha_x": ax_cw, "alpha_x_ref": ax_cw_r, "alpha_z": az_cw, "alpha_z_ref": az_cw_r},
        "pair": {"alpha_x": ax_pair, "alpha_z": az_pair},
    }


def run_t10() -> Dict[str, Any]:
    """T10: Builtin actuator dynamics (delay=15ms, max_rate=8 rad/s, tau=30ms, timeout -> 0)."""
    print("\n=== [T10] Builtin Actuator Dynamics (Delay, Slew, Lag, Timeout Return) ===")
    act_spec = ActuatorSpec(
        mode="builtin_actuator", cmd_topic="/wt/cmd_servo_2",
        init_angle=0.0, min_angle=-0.53, max_angle=0.53,
        delay=0.015, time_constant=0.030, max_rate=8.0, deadband=0.0,
        cmd_timeout=0.180, timeout_return_to_init=True,
    )
    cfg = RunConfig(
        label="T10_actuator", use_propwash_plugin=True, v_inf=16.0, alpha_deg=2.0, beta_deg=0.0,
        surf_overrides={"servo_2": SurfOverride(actuator=act_spec)},
        enable_status_topic=True, status_rate_hz=0.0, check_joint_tol=False,
    )
    res = run_transient_trace(cfg, [(380, {"/wt/cmd_servo_2": 0.40})], validate=True)
    trace = res["trace"]
    missing_steps = res["missing_steps"]
    if len(missing_steps) != 0 or len(trace) != 380:
        raise RuntimeError(f"T10 trace gap: got {len(trace)}/380, missing={missing_steps[:10]}")

    act_cfg = ar.ActuatorConfig(
        init_angle=0.0, min_angle=-0.53, max_angle=0.53,
        delay=0.015, time_constant=0.030, max_rate=8.0, deadband=0.0,
        cmd_timeout=0.180, timeout_return_to_init=True,
    )
    act_state = ar.ActuatorState()
    act_state.reset(0.0)

    prev_rx = 0
    max_angle_err = 0.0
    max_deadtime_val = 0.0
    val_at_170 = 0.0
    val_end = 0.0
    slew_mid_val = 0.0
    torque_check_err = 0.0
    torque_checked = False

    for entry in trace:
        st = entry["status"]
        cs_list = {c["name"]: c for c in st.get("control_surfaces", [])}
        cs2 = cs_list["servo_2"]
        rx = int(cs2["rx_count"])
        has_new = rx != prev_rx
        prev_rx = rx
        cmd_val = 0.40 if has_new else act_state.active_cmd
        sim_t = float(st["sim_time_s"])
        out_ref = ar.step_actuator(act_cfg, act_state, cmd_val, has_new, sim_t, DT)
        actual_meas = float(cs2["actual_rad"])
        max_angle_err = max(max_angle_err, abs(actual_meas - out_ref.actual_angle))

        step = entry["step"]
        if step <= 14:
            max_deadtime_val = max(max_deadtime_val, abs(actual_meas))
        if step == 45:
            slew_mid_val = actual_meas
        if step == 170:
            val_at_170 = actual_meas
            tot_tau_y = float(st["total_torque_frd"][1])
            tot_f_z = float(st["total_force_frd"][2])
            tau_cg_pred = tot_tau_y + (-res["params"].cp[0]) * tot_f_z
            tau_cg_imu = BENCH_IYY * float(entry["alpha_frd"][1])
            torque_check_err = abs(tau_cg_imu - tau_cg_pred) / max(abs(tau_cg_pred), 1e-6)
            torque_checked = True
        val_end = actual_meas

    rel_max_err = max_angle_err / 0.40
    passed = (
        len(missing_steps) == 0
        and max_deadtime_val < 1e-6
        and 0.05 < slew_mid_val < 0.30
        and abs(val_at_170 - 0.39) < 0.02
        and val_end < 0.05
        and rel_max_err < 0.03
        and torque_checked
        and torque_check_err < 0.02
    )
    print(
        f"  [{'PASS' if passed else 'FAIL'}] deadtime={max_deadtime_val:.2e}, mid(45ms)={slew_mid_val:.4f}, "
        f"settled(170ms)={val_at_170:.4f}, end={val_end:.4f}, max_err={max_angle_err:.2e}, missing={len(missing_steps)}"
    )
    return {
        "suite": "t10", "pass": passed, "samples": len(trace), "missing_steps": missing_steps,
        "max_deadtime_rad": max_deadtime_val, "angle_at_45ms_rad": slew_mid_val,
        "angle_at_170ms_rad": val_at_170, "angle_at_end_rad": val_end,
        "max_abs_err_vs_ref_rad": max_angle_err, "max_rel_err_vs_ref": rel_max_err,
        "imu_pitch_torque_rel_err": torque_check_err,
    }


def run_t10_sync() -> Dict[str, Any]:
    """T10_sync: (A) Multi-chunk paused step transition [(40, 0.2), (60, 0.8)];
    (B) Gazebo world reset & clean command/battery reconnection."""
    print("\n=== [T10_sync] Multi-Chunk Step Transition & World Reset Regression ===")
    all_pass = True

    # (A) Multi-chunk step transition
    p_mc = PropConfig(name="p", mode="builtin", cmd_topic="/wt/cmd_motor", max_thrust=10.0)
    cfg_mc = RunConfig(
        label="T10_sync_multichunk", use_propwash_plugin=True, v_inf=0.0, alpha_deg=0.0,
        propellers=[p_mc], area_override=0.0, enable_status_topic=True,
        status_rate_hz=0.0, check_joint_tol=False,
    )
    tr_mc = run_transient_trace(
        cfg_mc, [(40, {"/wt/cmd_motor": 0.2}), (60, {"/wt/cmd_motor": 0.8})], validate=True
    )
    cmd_by_step = {
        row["step"]: float(row["status"]["propellers"][0]["cmd_value"])
        for row in tr_mc["trace"]
    }
    mc_missing = tr_mc["missing_steps"]
    c40 = cmd_by_step.get(40)
    c41 = cmd_by_step.get(41)
    c100 = cmd_by_step.get(100)
    mc_pass = (
        len(mc_missing) == 0
        and len(tr_mc["trace"]) == 100
        and c40 is not None and abs(c40 - 0.2) < 1e-6
        and c41 is not None and abs(c41 - 0.8) < 1e-6
        and c100 is not None and abs(c100 - 0.8) < 1e-6
    )
    all_pass = all_pass and mc_pass
    print(
        f"  [{'PASS' if mc_pass else 'FAIL'}] [Multi-chunk] len={len(tr_mc['trace'])}, "
        f"missing={len(mc_missing)}, step40={c40}, step41={c41}, step100={c100}"
    )

    # (B) Gazebo World Reset + battery/motor/actuator reconnect
    act_r = ActuatorSpec(
        mode="builtin_actuator", cmd_topic="/wt/cmd_servo_2",
        init_angle=0.0, min_angle=-0.53, max_angle=0.53,
        delay=0.015, time_constant=0.030, max_rate=8.0, cmd_timeout=0.0,
    )
    prop_r = PropConfig(
        name="p", mode="builtin", cmd_topic="/wt/cmd_motor",
        max_thrust=10.0, max_rpm=12000.0, thrust_expo=0.30,
        delay=0.010, time_constant_up=0.04, time_constant_down=0.10,
        nominal_voltage=12.6,
    )
    cfg_r = RunConfig(
        label="T10_sync_reset", use_propwash_plugin=True, v_inf=0.0, alpha_deg=0.0,
        propellers=[prop_r], surf_overrides={"servo_2": SurfOverride(actuator=act_r)},
        battery_voltage=10.71, nominal_voltage=12.6, area_override=0.0,
        real_time_factor=1.0, enable_status_topic=True, status_rate_hz=0.0,
        check_joint_tol=False,
    )

    before_st: Dict[str, Any] = {}
    reset_st: Dict[str, Any] = {}
    reconn_st: Dict[str, Any] = {}
    reset_attempts = 0
    reset_failed_partitions: List[str] = []
    max_reset_attempts = 3

    sdf_text_r = build_wind_tunnel_sdf(cfg_r)
    for attempt in range(1, max_reset_attempts + 1):
        reset_attempts = attempt
        partition = f"wt-reset-{os.getpid()}-{uuid.uuid4().hex[:8]}"
        _, env = resolve_plugin_env(base_env=os.environ, required=True)
        env["GZ_PARTITION"] = partition
        phase1_measured = False
        try:
            with tempfile.TemporaryDirectory(prefix="ap_wt_reset_") as tmpdir:
                sdf_path = Path(tmpdir) / "reset.sdf"
                sdf_path.write_text(sdf_text_r, encoding="utf-8")
                if attempt == 1:
                    validate_sdf(sdf_path)
                sim_log = Path(tmpdir) / "sim.log"
                sim_proc = None
                st_stream: Optional[TopicStream] = None
                try:
                    with open(sim_log, "w", encoding="utf-8") as f_sim:
                        sim_proc = subprocess.Popen(
                            [GZ_BIN, "sim", "-s", str(sdf_path)],
                            env=env, stdout=f_sim, stderr=subprocess.STDOUT, start_new_session=True,
                        )
                    _wait_for_ready(env, ["/wt/imu", WT_STATUS_TOPIC], timeout_s=12.0, sim_proc=sim_proc)
                    st_stream = TopicStream(env, WT_STATUS_TOPIC, is_status_msg=True)
                    _wait_for_topic_streams(
                        env,
                        [st_stream],
                        timeout_s=10.0,
                        sim_proc=sim_proc,
                        extra_sub_topics=["/wt/cmd_servo_2", "/wt/cmd_motor", WT_VOLTAGE_TOPIC],
                    )

                    # Phase 1: drive motor=0.8, servo=0.4, battery=10.71 for 170 steps
                    _gz_pub_double(env, "/wt/cmd_servo_2", 0.40, repeats=3)
                    _gz_pub_double(env, "/wt/cmd_motor", 0.80, repeats=3)
                    _gz_pub_double(env, WT_VOLTAGE_TOPIC, 10.71, repeats=3)
                    time.sleep(0.08)
                    _gz_step(env, 170)
                    st_stream.require_step(170, timeout_s=12.0, context="[T10_sync/before_reset] ")
                    before_st = extract_status_record_for_step(
                        st_stream.snapshot_text(), 170, context="[T10_sync/before_reset] "
                    )
                    phase1_measured = True

                    # Phase 2: World reset -> clear local tracker -> step 40 ticks with NO commands
                    _gz_reset(env)
                    time.sleep(1.0)
                    st_stream.reset_tracking()
                    _gz_step(env, 40)
                    st_stream.require_step(40, timeout_s=12.0, context="[T10_sync/after_reset] ")
                    reset_st = extract_status_record_for_step(
                        st_stream.snapshot_text(), 40, context="[T10_sync/after_reset] "
                    )

                    # Phase 3: Reconnect with new targets motor=0.35, servo=-0.25, battery=11.0 for 100 steps
                    _gz_pub_double(env, "/wt/cmd_servo_2", -0.25, repeats=3)
                    _gz_pub_double(env, "/wt/cmd_motor", 0.35, repeats=3)
                    _gz_pub_double(env, WT_VOLTAGE_TOPIC, 11.0, repeats=3)
                    time.sleep(0.08)
                    _gz_step(env, 100)
                    st_stream.require_step(140, timeout_s=12.0, context="[T10_sync/reconnected] ")
                    reconn_st = extract_status_record_for_step(
                        st_stream.snapshot_text(), 140, context="[T10_sync/reconnected] "
                    )
                finally:
                    if st_stream is not None:
                        st_stream.close()
                    _kill_proc(sim_proc)
            break
        except AcquisitionError as exc:
            # Only retry on cold-start empty stream (msgs=0) before any phase data is captured;
            # partial drops (e.g. step 170 missing with msgs=169) MUST fail immediately.
            if (
                (not phase1_measured)
                and attempt < max_reset_attempts
                and _is_empty_stream_acquisition_error(exc)
            ):
                reset_failed_partitions.append(partition)
                continue
            raise

    def _get_s2(st: Dict[str, Any]) -> Dict[str, Any]:
        return {c["name"]: c for c in st.get("control_surfaces", [])}.get("servo_2", {})

    b_p = before_st.get("propellers", [{}])[0]
    b_s = _get_s2(before_st)
    r_p = reset_st.get("propellers", [{}])[0]
    r_s = _get_s2(reset_st)
    c_p = reconn_st.get("propellers", [{}])[0]
    c_s = _get_s2(reconn_st)

    ok_before = (
        float(b_p.get("effective_thrust_N", 0.0)) > 4.0
        and float(b_s.get("actual_rad", 0.0)) > 0.35
        and bool(before_st.get("battery_has_msg", False))
        and abs(float(before_st.get("battery_voltage", 0.0)) - 10.71) < 0.02
    )
    ok_reset = (
        abs(float(r_p.get("effective_thrust_N", 99.0))) < 1e-9
        and abs(float(r_p.get("omega_rad_s", 99.0))) < 1e-9
        and abs(float(r_s.get("actual_rad", 99.0))) < 1e-9
        and int(r_p.get("rx_count", -1)) == 0
        and int(reset_st.get("battery_rx_count", -1)) == 0
        and (not bool(reset_st.get("battery_has_msg", True)))
    )
    expected_reconn_t = 10.0 * ((11.0 / 12.6) ** 2) * (0.70 * 0.35 + 0.30 * (0.35 ** 2))
    ok_reconn = (
        int(c_p.get("rx_count", 0)) > 0
        and bool(reconn_st.get("battery_has_msg", False))
        and abs(float(reconn_st.get("battery_voltage", 0.0)) - 11.0) < 0.02
        and abs(float(c_p.get("effective_thrust_N", 0.0)) - expected_reconn_t) < 0.35
        and float(c_s.get("actual_rad", 0.0)) < -0.18
    )
    reset_pass = ok_before and ok_reset and ok_reconn
    all_pass = all_pass and reset_pass
    print(
        f"  [{'PASS' if reset_pass else 'FAIL'}] [World reset] "
        f"before(T={b_p.get('effective_thrust_N', 0):.2f}N, s2={b_s.get('actual_rad', 0):.3f}, V={before_st.get('battery_voltage')}) -> "
        f"reset(T={r_p.get('effective_thrust_N')}, w={r_p.get('omega_rad_s')}, s2={r_s.get('actual_rad')}, "
        f"prx={r_p.get('rx_count')}, brx={reset_st.get('battery_rx_count')}, bhas={reset_st.get('battery_has_msg')}) -> "
        f"reconn(T={c_p.get('effective_thrust_N', 0):.2f}N, s2={c_s.get('actual_rad', 0):.3f}, V={reconn_st.get('battery_voltage')})"
    )

    mc_attempts = int(tr_mc.get("acquisition_attempts", 1))
    mc_failed_partitions = list(tr_mc.get("failed_partitions", []))
    acq_runs: List[Tuple[str, int, List[str]]] = [
        ("T10_sync_multichunk", mc_attempts, mc_failed_partitions),
        ("T10_sync_reset", reset_attempts, reset_failed_partitions),
    ]
    return {
        "suite": "t10_sync",
        "pass": all_pass,
        "multichunk": {
            "pass": mc_pass, "samples": len(tr_mc["trace"]), "missing_steps": mc_missing,
            "step_40_cmd": c40, "step_41_cmd": c41, "step_100_cmd": c100,
            "acquisition_attempts": mc_attempts,
            "failed_partitions": mc_failed_partitions,
        },
        "world_reset": {
            "pass": reset_pass,
            "acquisition_attempts": reset_attempts,
            "failed_partitions": reset_failed_partitions,
            "ok_before": ok_before, "ok_reset": ok_reset, "ok_reconn": ok_reconn,
            "before": {"sim_step": int(before_st["sim_step"]), "T": b_p.get("effective_thrust_N"), "servo2": b_s.get("actual_rad"), "V": before_st.get("battery_voltage"), "bhas": before_st.get("battery_has_msg")},
            "after_reset": {"sim_step": int(reset_st["sim_step"]), "T": r_p.get("effective_thrust_N"), "omega": r_p.get("omega_rad_s"), "servo2": r_s.get("actual_rad"), "prop_rx": r_p.get("rx_count"), "batt_rx": reset_st.get("battery_rx_count"), "batt_has": reset_st.get("battery_has_msg")},
            "reconnected": {"sim_step": int(reconn_st["sim_step"]), "T": c_p.get("effective_thrust_N"), "T_expected_steady": expected_reconn_t, "servo2": c_s.get("actual_rad"), "V": reconn_st.get("battery_voltage"), "prop_rx": c_p.get("rx_count"), "batt_has": reconn_st.get("battery_has_msg")},
        },
        **_summarize_acquisition(acq_runs),
    }


def run_t11() -> Dict[str, Any]:
    """T11: (A) Steady voltage/expo sweep; (B) dynamic slew/lag/inertial torque;
    (C) 2x2 real rotor_puller inertia isolation & double-inertia rejection."""
    print("\n=== [T11] Builtin Propulsion Sweep, Dynamic Lag & 2x2 Inertia Isolation ===")
    all_pass = True

    # Part A: Steady sweep
    steady_cases = [
        (0.25, 12.6), (0.50, 12.6), (0.80, 12.6), (1.00, 12.6),
        (0.80, 10.71), (0.80, 8.82), (0.80, 0.50),
    ]
    steady_recs = []
    for idx, (u, v_batt) in enumerate(steady_cases):
        prop = PropConfig(
            name="main_prop", mode="builtin", cmd_topic="/wt/t11/cmd_throttle",
            max_thrust=10.0, max_rpm=12000.0, thrust_expo=0.30,
            torque_ratio=0.018, rotor_inertia=0.0, pitch_speed=0.0, momentum_drag_coeff=0.0,
            nominal_voltage=12.6, min_voltage_ratio=0.1,
            position=(0.22, 0.0, 0.0), axis=(1.0, 0.0, 0.0),
        )
        r = run_single_condition(
            RunConfig(
                f"T11a_u{u:g}_v{v_batt:g}", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                propellers=[prop], prop_cmds={"main_prop": u},
                battery_voltage=v_batt, nominal_voltage=12.6,
                area_override=0.0, enable_status_topic=True,
            ),
            validate=(idx == 0),
        )
        fx_meas = float(r["measured"]["force_meas_frd"][0])
        s_v = min(max(v_batt / 12.6, 0.0), 1.25)
        fx_ref = 0.0 if s_v < 0.1 else 10.0 * s_v * s_v * ((1.0 - 0.30) * u + 0.30 * u * u)
        if fx_ref == 0.0:
            ok = abs(fx_meas) < 1e-6
            rel_err = 0.0
        else:
            rel_err = abs(fx_meas - fx_ref) / fx_ref
            ok = rel_err < 0.005
        all_pass = all_pass and ok
        print(f"  [{'PASS' if ok else 'FAIL'}] [T11a] u={u:.2f}, V={v_batt:5.2f}V: Fx={fx_meas:.4f} N (ref {fx_ref:.4f} N)")
        steady_recs.append({
            "u": u, "voltage_V": v_batt, "Fx_meas_N": fx_meas, "Fx_ref_N": fx_ref,
            "rel_err": rel_err, "pass": ok,
        })

    # Part B: Dynamic step up + timeout step down
    dyn_prop = PropConfig(
        name="main_prop", mode="builtin", cmd_topic="/wt/t11/cmd_throttle",
        cmd_timeout=0.150, max_thrust=10.0, max_rpm=12000.0, thrust_expo=0.30,
        slew_max=12.0, delay=0.010, time_constant_up=0.04, time_constant_down=0.10,
        turning_direction="ccw", torque_ratio=0.018, rotor_inertia=3.0e-5,
        pitch_speed=0.0, momentum_drag_coeff=0.0, nominal_voltage=12.6,
        position=(0.22, 0.0, 0.0), axis=(1.0, 0.0, 0.0),
    )
    dyn_cfg = RunConfig(
        label="T11b_dynamic", use_propwash_plugin=True, v_inf=0.0, alpha_deg=0.0,
        propellers=[dyn_prop], area_override=0.0, enable_status_topic=True,
        status_rate_hz=0.0, check_joint_tol=False,
    )
    tr = run_transient_trace(dyn_cfg, [(420, {"/wt/t11/cmd_throttle": 0.8})], validate=True)
    trace = tr["trace"]
    missing_b = tr["missing_steps"]
    if len(missing_b) != 0 or len(trace) != 420:
        raise RuntimeError(f"T11b trace gap: got {len(trace)}/420, missing={missing_b[:10]}")

    pcfg = tr["params"].propellers[0].propulsion_config
    pstate = ar.PropulsionState()
    prev_rx = 0
    max_t_err = 0.0
    max_alpha_x_err = 0.0
    max_inertial_spike_meas = 0.0
    max_inertial_spike_ref = 0.0
    peak_steady_t = 10.0 * ((1.0 - 0.30) * 0.8 + 0.30 * 0.64)
    t_up_63: Optional[float] = None
    t_down_37: Optional[float] = None
    deadtime_t_max = 0.0

    for entry in trace:
        st = entry["status"]
        p0 = st["propellers"][0]
        rx = int(p0["rx_count"])
        has_new = rx != prev_rx
        prev_rx = rx
        u_cmd = float(p0["cmd_value"]) if has_new else pstate.active_cmd
        sim_t = float(st["sim_time_s"])
        pout = ar.step_propulsion(
            pcfg, pstate, u_cmd, has_new, 12.6, tr["params"].air_density,
            np.zeros(3), np.array([1.0, 0.0, 0.0]),
            np.array([0.22, 0.0, 0.0]), np.array([-0.12, 0.0, 0.0]),
            sim_t, DT,
        )
        t_meas = float(p0["effective_thrust_N"])
        max_t_err = max(max_t_err, abs(t_meas - pout.effective_thrust))
        alpha_x_meas = float(entry["alpha_frd"][0])
        alpha_x_ref = float(pout.torque_prop_frd[0]) / BENCH_IXX
        max_alpha_x_err = max(max_alpha_x_err, abs(alpha_x_meas - alpha_x_ref))

        steady_alpha_x = -(pcfg.torque_ratio * t_meas) / BENCH_IXX
        inert_meas = alpha_x_meas - steady_alpha_x
        inert_ref = -(pcfg.rotor_inertia * pout.omega_dot) / BENCH_IXX
        if entry["step"] <= 150:
            if abs(inert_meas) > abs(max_inertial_spike_meas):
                max_inertial_spike_meas = inert_meas
            if abs(inert_ref) > abs(max_inertial_spike_ref):
                max_inertial_spike_ref = inert_ref
        if entry["step"] <= 9:
            deadtime_t_max = max(deadtime_t_max, abs(t_meas))
        if t_up_63 is None and t_meas >= 0.632 * peak_steady_t:
            t_up_63 = sim_t
        if entry["step"] > 151 and t_down_37 is None and t_meas <= 0.368 * peak_steady_t:
            t_down_37 = sim_t - 0.151

    rel_t_err = max_t_err / peak_steady_t
    rel_spike_err = abs(max_inertial_spike_meas - max_inertial_spike_ref) / max(abs(max_inertial_spike_ref), 1e-6)
    t11b_pass = (
        len(missing_b) == 0
        and deadtime_t_max < 1e-6 and rel_t_err < 0.01
        and t_up_63 is not None and t_down_37 is not None and t_up_63 < t_down_37
        and max_inertial_spike_meas < -0.5 and rel_spike_err < 0.03 and max_alpha_x_err < 0.05
    )
    all_pass = all_pass and t11b_pass
    print(
        f"  [{'PASS' if t11b_pass else 'FAIL'}] [T11b] t_up_63={t_up_63}s < t_down_37={t_down_37:.3f}s, "
        f"spike={max_inertial_spike_meas:+.4f} (ref {max_inertial_spike_ref:+.4f}), missing={len(missing_b)}"
    )

    # Part C: 2x2 real rotor_puller inertia isolation & double-inertia rejection (Review §1)
    ROTOR_PULLER_IXX = 0.000167604
    I_TOT_X = BENCH_IXX + ROTOR_PULLER_IXX
    t11c_recs = []
    t11c_pass = True
    for vis_on, r_iner in [(False, 0.0), (False, 3.0e-5), (True, 0.0), (True, 3.0e-5)]:
        prop_c = PropConfig(
            name="puller_test", mode="builtin", cmd_topic="/wt/t11c/cmd_m",
            cmd_timeout=0.5, max_thrust=10.0, max_rpm=12000.0, thrust_expo=0.30,
            slew_max=12.0, delay=0.010, time_constant_up=0.04, time_constant_down=0.10,
            turning_direction="ccw", torque_ratio=0.0, rotor_inertia=r_iner,
            pitch_speed=40.0, momentum_drag_coeff=0.0,
            visual_joint_name="rotor_puller_joint" if vis_on else "",
            position=(0.22, 0.0, 0.0), axis=(1.0, 0.0, 0.0),
        )
        cfg_c = RunConfig(
            label=f"T11c_vis{int(vis_on)}_I{r_iner:g}", use_propwash_plugin=True,
            v_inf=0.0, alpha_deg=0.0, propellers=[prop_c], area_override=0.0,
            attach_real_rotor_puller=True, enable_status_topic=True,
            status_rate_hz=0.0, check_joint_tol=False,
        )
        expect_rejected = vis_on and (r_iner > 0.0)
        tr_c = run_transient_trace(
            cfg_c, [(250, {"/wt/t11c/cmd_m": 0.8})],
            validate=(not vis_on and r_iner == 0.0),
            expect_status=(not expect_rejected),
        )
        tc = tr_c["trace"]
        miss_c = tr_c["missing_steps"]
        w_end = float(tc[-1]["omega_frd"][0]) if tc else float("nan")
        peak_ax = float(min(x["alpha_frd"][0] for x in tc)) if tc else float("nan")
        peak_fx = float(max(abs(x["a_frd"][0]) * BENCH_MASS for x in tc)) if tc else float("nan")

        if expect_rejected:
            log_has_err = "cannot be combined with <rotor_inertia>" in tr_c["sim_log"]
            case_pass = (
                len(miss_c) == 0 and log_has_err
                and abs(w_end) < 1e-3 and peak_fx < 1e-3
            )
            print(
                f"  [{'PASS' if case_pass else 'FAIL'}] [T11c] vis=ON, I=3e-5 (REJECTED): "
                f"err_logged={log_has_err}, w_end={w_end:+.2e} rad/s, peak_Fx={peak_fx:.2e} N"
            )
            t11c_recs.append({
                "visual_joint": vis_on, "rotor_inertia": r_iner, "expected_rejected": True,
                "err_logged": log_has_err, "w_roll_end_rad_s": w_end, "peak_Fx_N": peak_fx,
                "missing_steps": miss_c, "pass": case_pass,
            })
        else:
            omega_end = float(tc[-1]["status"]["propellers"][0]["omega_rad_s"])
            if not vis_on and r_iner == 0.0:
                w_exp = 0.0
                case_pass = len(miss_c) == 0 and abs(w_end) < 1e-3 and abs(peak_ax) < 1e-2
            elif not vis_on and r_iner > 0.0:
                w_exp = -r_iner * omega_end / I_TOT_X
                case_pass = len(miss_c) == 0 and abs(w_end - w_exp) / abs(w_exp) < 0.02
            else:
                w_exp = -ROTOR_PULLER_IXX * omega_end / I_TOT_X
                case_pass = len(miss_c) == 0 and abs(w_end - w_exp) / abs(w_exp) < 0.02
            print(
                f"  [{'PASS' if case_pass else 'FAIL'}] [T11c] vis={'ON ' if vis_on else 'OFF'}, I={r_iner:g}: "
                f"omega={omega_end:.2f}, w_end={w_end:+.5f} (ref {w_exp:+.5f} rad/s), peak_ax={peak_ax:+.3f}"
            )
            t11c_recs.append({
                "visual_joint": vis_on, "rotor_inertia": r_iner, "expected_rejected": False,
                "omega_end_rad_s": omega_end, "w_roll_end_rad_s": w_end,
                "w_roll_expected_rad_s": w_exp, "peak_alpha_x_radps2": peak_ax,
                "missing_steps": miss_c, "pass": case_pass,
            })
        t11c_pass = t11c_pass and case_pass

    all_pass = all_pass and t11c_pass
    return {
        "suite": "t11",
        "pass": all_pass,
        "part_a_steady_sweep": steady_recs,
        "part_b_dynamic": {
            "pass": t11b_pass, "missing_steps": missing_b,
            "deadtime_max_N": deadtime_t_max, "t_up_63_s": t_up_63, "t_down_37_s": t_down_37,
            "max_inertial_roll_spike_meas_radps2": max_inertial_spike_meas,
            "max_inertial_roll_spike_ref_radps2": max_inertial_spike_ref,
            "inertial_spike_rel_err": rel_spike_err,
            "max_thrust_err_N": max_t_err, "max_alpha_x_err_radps2": max_alpha_x_err,
        },
        "part_c_inertia_2x2": {"pass": t11c_pass, "cases": t11c_recs},
    }


def run_t12() -> Dict[str, Any]:
    """T12: Axial inflow thrust decay (pitch_speed=40 m/s) + direct 16 m/s 80%-throttle
    bench thrust at 12.60 V and 10.71 V + zero-throttle guard."""
    print("\n=== [T12] Axial Inflow Thrust Decay & Direct 16 m/s 80%-Throttle Margin ===")
    prop = PropConfig(
        name="main_prop", mode="builtin", cmd_topic="/wt/t12/cmd_throttle",
        max_thrust=10.0, max_rpm=12000.0, thrust_expo=0.30, pitch_speed=40.0,
        nominal_voltage=12.6, position=(0.22, 0.0, 0.0), axis=(1.0, 0.0, 0.0),
    )
    all_pass = True
    records = []
    for idx, va in enumerate([0.0, 10.0, 20.0, 30.0, 40.0, 50.0]):
        r = run_single_condition(
            RunConfig(
                f"T12_Va{va:g}", True, va, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                propellers=[prop], prop_cmds={"main_prop": 1.0},
                area_override=0.0, enable_status_topic=True,
            ),
            validate=(idx == 0),
        )
        fx_meas = float(r["measured"]["force_meas_frd"][0])
        fx_ref = float(r["measured"]["ref_fixed"].force_frd[0])
        if va >= 40.0:
            ok = abs(fx_meas) < 1e-6 and math.isfinite(fx_meas)
            rel_err = 0.0
        else:
            rel_err = abs(fx_meas - fx_ref) / abs(fx_ref)
            ok = rel_err < 0.01
        all_pass = all_pass and ok
        print(f"  [{'PASS' if ok else 'FAIL'}] V_a={va:4.1f} m/s (u=1.0): Fx={fx_meas:.4f} N (ref {fx_ref:.4f} N)")
        records.append({"V_a_mps": va, "Fx_meas_N": fx_meas, "Fx_ref_N": fx_ref, "rel_err": rel_err, "pass": ok})

    # Direct 16 m/s, u=0.80 thrust measurement at 12.60 V and 10.71 V (Review §2)
    margin_recs = []
    for v_batt, t_nom in [(12.60, 4.0507), (10.71, 2.4851)]:
        r_m = run_single_condition(
            RunConfig(
                f"T12_V16_u08_v{v_batt:.2f}", True, 16.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                propellers=[prop], prop_cmds={"main_prop": 0.80},
                battery_voltage=v_batt, nominal_voltage=12.6,
                area_override=0.0, enable_status_topic=True,
                measure_step=2,  # Step 2 minimizes body acceleration drift from V_a=16.0
            ),
            validate=False,
        )
        fx_m = float(r_m["measured"]["force_meas_frd"][0])
        fx_r = float(r_m["measured"]["ref_fixed"].force_frd[0])
        # Also compare against exact zero-drift analytical formula at V_a = 16.0 m/s
        s_v = v_batt / 12.6
        t_st = 10.0 * s_v * s_v * (0.70 * 0.80 + 0.30 * 0.64)
        v_p = 40.0 * math.sqrt(t_st / 10.0)
        t_exact_16 = t_st * (1.0 - 16.0 / v_p)
        rel_err_step = abs(fx_m - fx_r) / abs(fx_r)
        rel_err_16 = abs(fx_m - t_exact_16) / abs(t_exact_16)
        ok_m = (rel_err_step < 0.005) and (rel_err_16 < 0.005)
        all_pass = all_pass and ok_m
        print(
            f"  [{'PASS' if ok_m else 'FAIL'}] [Direct 16 m/s u=0.80] V={v_batt:5.2f}V: "
            f"Fx={fx_m:.4f} N (exact@16m/s={t_exact_16:.4f} N, err={rel_err_16*100:.3f}%)"
        )
        margin_recs.append({
            "V_a_mps": 16.0, "u": 0.80, "voltage_V": v_batt,
            "Fx_meas_N": fx_m, "Fx_ref_step_N": fx_r, "Fx_exact_16mps_N": t_exact_16,
            "rel_err_vs_step_ref": rel_err_step, "rel_err_vs_16mps": rel_err_16, "pass": ok_m,
        })

    r_zero = run_single_condition(
        RunConfig(
            "T12_u0_Va20", True, 20.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
            propellers=[prop], prop_cmds={"main_prop": 0.0},
            area_override=0.0, enable_status_topic=True,
        ),
        validate=False,
    )
    fx_z = float(r_zero["measured"]["force_meas_frd"][0])
    ok_z = math.isfinite(fx_z) and abs(fx_z) < 1e-6
    all_pass = all_pass and ok_z
    print(f"  [{'PASS' if ok_z else 'FAIL'}] Zero-throttle guard (u=0, Va=20 m/s): Fx={fx_z:.3e} N")
    return {
        "suite": "t12", "pass": all_pass, "points": records,
        "direct_16mps_80pct_bench": margin_recs,
        "zero_throttle_guard": {"Fx_N": fx_z, "pass": ok_z},
    }


def run_t13() -> Dict[str, Any]:
    """T13: In-plane H-force (puller destabilizing vs pusher stabilizing)."""
    print("\n=== [T13] In-Plane Momentum Drag / H-Force (Puller vs Pusher) ===")
    all_pass = True
    records = []
    for cfg_name, x_pos in [("puller", +0.22), ("pusher", -0.22)]:
        prop = PropConfig(
            name="h_prop", mode="builtin", cmd_topic="/wt/t13/cmd_throttle",
            max_thrust=10.0, max_rpm=12000.0, thrust_expo=0.0,
            torque_ratio=0.0, rotor_inertia=0.0, pitch_speed=0.0,
            momentum_drag_coeff=0.20, propeller_diameter=0.22,
            position=(x_pos, 0.0, 0.0), axis=(1.0, 0.0, 0.0),
        )
        r_aoa = run_single_condition(
            RunConfig(f"T13_{cfg_name}_aoa15", True, 16.0, 15.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                      propellers=[prop], prop_cmds={"h_prop": 0.8},
                      area_override=0.0, enable_status_topic=True),
            validate=(cfg_name == "puller"),
        )
        fz_m, fz_r = float(r_aoa["measured"]["force_meas_frd"][2]), float(r_aoa["measured"]["ref_fixed"].force_frd[2])
        my_m, my_r = float(r_aoa["measured"]["torque_meas_frd"][1]), float(r_aoa["measured"]["ref_fixed"].torque_cg_frd[1])
        ok_aoa = (
            fz_m < -0.1 and ((my_m > 0.0) if x_pos > 0 else (my_m < 0.0))
            and abs(fz_m - fz_r) / abs(fz_r) < 0.02 and abs(my_m - my_r) / abs(my_r) < 0.02
        )

        r_beta = run_single_condition(
            RunConfig(f"T13_{cfg_name}_beta15", True, 16.0, 0.0, 15.0, (0.0, 0.0, 0.0, 0.0),
                      propellers=[prop], prop_cmds={"h_prop": 0.8},
                      area_override=0.0, enable_status_topic=True),
            validate=False,
        )
        fy_m, fy_r = float(r_beta["measured"]["force_meas_frd"][1]), float(r_beta["measured"]["ref_fixed"].force_frd[1])
        mz_m, mz_r = float(r_beta["measured"]["torque_meas_frd"][2]), float(r_beta["measured"]["ref_fixed"].torque_cg_frd[2])
        ok_beta = (
            fy_m < -0.1 and ((mz_m < 0.0) if x_pos > 0 else (mz_m > 0.0))
            and abs(fy_m - fy_r) / abs(fy_r) < 0.02 and abs(mz_m - mz_r) / abs(mz_r) < 0.02
        )

        all_pass = all_pass and ok_aoa and ok_beta
        print(f"  [{'PASS' if ok_aoa else 'FAIL'}] {cfg_name} AoA=+15: Fz={fz_m:+.4f}N, My={my_m:+.4f}Nm")
        print(f"  [{'PASS' if ok_beta else 'FAIL'}] {cfg_name} Beta=+15: Fy={fy_m:+.4f}N, Mz={mz_m:+.4f}Nm")
        records.append({
            "config": cfg_name, "x_pos_m": x_pos,
            "aoa15": {"Fz_meas": fz_m, "Fz_ref": fz_r, "My_meas": my_m, "My_ref": my_r, "pass": ok_aoa},
            "beta15": {"Fy_meas": fy_m, "Fy_ref": fy_r, "Mz_meas": mz_m, "Mz_ref": mz_r, "pass": ok_beta},
        })

    return {"suite": "t13", "pass": all_pass, "records": records}


def _eval_t14d_cancellation(
    result: Dict[str, Any],
    expected_thrust: float = 6.0,
    expected_dv_s: float = 13.6022,
    prop_name: str = "puller_prop",
) -> Dict[str, Any]:
    """Evaluate a T14d local inflow-cancellation probe using BOTH load-vs-ref
    checks AND same-step `<status_topic>` active-slipstream telemetry."""
    cmp_c = compare_run_to_ref(result, rel_tol=0.02)
    mc = result["measured"]
    finite_ok = bool(
        np.all(np.isfinite(mc["a_meas_frd"]))
        and np.all(np.isfinite(mc["alpha_meas_frd"]))
    )

    st = mc.get("status")
    props = st.get("propellers", []) if isinstance(st, dict) else []
    prop: Optional[Dict[str, Any]] = None
    for p in props:
        if p.get("name") == prop_name:
            prop = p
            break
    if prop is None and props:
        prop = props[0]

    if "v_air_cp_frd_in" in mc:
        v_air_x_in = float(mc["v_air_cp_frd_in"][0])
    else:
        v_world_x = float(mc["v_world_in"][0])
        wind_x = float(result.get("wind_world", [0.0, 0.0, 0.0])[0])
        v_air_x_in = v_world_x - wind_x

    if prop is None:
        rx_count = 0
        has_cmd = False
        eff_thrust = 0.0
        dv_s = 0.0
    else:
        rx_count = int(prop.get("rx_count", 0))
        has_cmd = prop.get("has_cmd") is True
        eff_thrust = float(prop.get("effective_thrust_N", 0.0))
        dv_s = float(prop.get("dv_s_mps", 0.0))

    v_local_x_residual = v_air_x_in + dv_s
    rx_ok = rx_count > 0
    has_cmd_ok = has_cmd is True
    thrust_ok = abs(eff_thrust - expected_thrust) < 0.05
    dv_s_ok = abs(dv_s - expected_dv_s) < 0.1
    cancel_ok = abs(v_local_x_residual) < 0.1
    condition_active_pass = bool(
        rx_ok and has_cmd_ok and thrust_ok and dv_s_ok and cancel_ok
    )
    passed = bool(cmp_c["pass"] and finite_ok and condition_active_pass)

    return {
        "pass": passed,
        "load_ref_pass": bool(cmp_c["pass"]),
        "finite_ok": finite_ok,
        "condition_active_pass": condition_active_pass,
        "checks": {
            "rx_ok": rx_ok,
            "has_cmd_ok": has_cmd_ok,
            "thrust_ok": thrust_ok,
            "dv_s_ok": dv_s_ok,
            "cancel_ok": cancel_ok,
        },
        "rx_count": rx_count,
        "has_cmd": has_cmd,
        "effective_thrust_N": eff_thrust,
        "dv_s_mps": dv_s,
        "v_air_x_in_mps": v_air_x_in,
        "v_local_x_residual_mps": v_local_x_residual,
        "force_meas_frd": mc["force_meas_frd"].tolist(),
        "torque_meas_frd": mc["torque_meas_frd"].tolist(),
        "comparison": cmp_c,
    }


def run_t14() -> Dict[str, Any]:
    """T14: Full-envelope numerical continuity (<full_envelope_mode>true, <Cem_fp>-0.25)."""
    print("\n=== [T14] Full-Envelope Numerical Continuity ===")
    all_pass = True

    # (a) Alpha continuity across +-180 deg and +-90 deg
    alpha_cases = [179.9, -179.9, 175.0, -175.0, 90.0, -90.0]
    alpha_recs = []
    by_a: Dict[float, Dict[str, Any]] = {}
    for idx, a_deg in enumerate(alpha_cases):
        r = run_single_condition(
            RunConfig(
                f"T14a_alpha_{a_deg:+.1f}", True, 10.0, a_deg, 0.0, (0.0, 0.0, 0.0, 0.0),
                full_envelope_mode=True, cem_fp=-0.25, enable_status_topic=True, measure_step=1,
            ),
            validate=(idx == 0),
        )
        cmp = compare_run_to_ref(r, rel_tol=0.01)
        m = r["measured"]
        finite_ok = bool(np.all(np.isfinite(m["a_meas_frd"])) and np.all(np.isfinite(m["alpha_meas_frd"])))
        pt_pass = cmp["pass"] and finite_ok
        all_pass = all_pass and pt_pass
        by_a[a_deg] = m
        print(
            f"  [{'PASS' if pt_pass else 'FAIL'}] [T14a] alpha={a_deg:+6.1f} deg: "
            f"F={[round(x, 3) for x in m['force_meas_frd']]}, M={[round(x, 3) for x in m['torque_meas_frd']]}"
        )
        alpha_recs.append({
            "alpha_deg": a_deg, "pass": pt_pass, "finite": finite_ok,
            "force_meas": m["force_meas_frd"].tolist(),
            "force_ref": m["ref_fixed"].force_frd.tolist(),
            "torque_meas": m["torque_meas_frd"].tolist(),
            "torque_ref": m["ref_fixed"].torque_cg_frd.tolist(),
        })

    df_180 = float(np.linalg.norm(by_a[179.9]["force_meas_frd"] - by_a[-179.9]["force_meas_frd"]))
    dt_180 = float(np.linalg.norm(by_a[179.9]["torque_meas_frd"] - by_a[-179.9]["torque_meas_frd"]))
    cont_180_pass = (df_180 < 0.15) and (dt_180 < 0.05)
    all_pass = all_pass and cont_180_pass
    print(f"  [{'PASS' if cont_180_pass else 'FAIL'}] [T14a] +-179.9 deg continuity: |dF|={df_180:.4f} N, |dM|={dt_180:.4f} Nm")

    # (b) Reverse-flow small sideslip continuity: V_air_frd = (-10, +-0.1, 0) => wind_world = (+10, +-0.1, 0)
    r_rev_p = run_single_condition(
        RunConfig("T14b_rev_pos_vy", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  wind_world_override=(+10.0, +0.1, 0.0),
                  full_envelope_mode=True, cem_fp=-0.25, enable_status_topic=True, measure_step=1),
        validate=False,
    )
    r_rev_n = run_single_condition(
        RunConfig("T14b_rev_neg_vy", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  wind_world_override=(+10.0, -0.1, 0.0),
                  full_envelope_mode=True, cem_fp=-0.25, enable_status_topic=True, measure_step=1),
        validate=False,
    )
    cmp_rp = compare_run_to_ref(r_rev_p, rel_tol=0.01)
    cmp_rn = compare_run_to_ref(r_rev_n, rel_tol=0.01)
    fy_rp, fy_rn = float(r_rev_p["measured"]["force_meas_frd"][1]), float(r_rev_n["measured"]["force_meas_frd"][1])
    mz_rp, mz_rn = float(r_rev_p["measured"]["torque_meas_frd"][2]), float(r_rev_n["measured"]["torque_meas_frd"][2])
    rev_pass = (
        cmp_rp["pass"] and cmp_rn["pass"]
        and abs(fy_rp + fy_rn) < 1e-3 and abs(mz_rp + mz_rn) < 1e-3
        and abs(fy_rp) < 0.5 and abs(mz_rp) < 0.5  # Smooth small value, NO +-2*pi jump!
    )
    all_pass = all_pass and rev_pass
    print(f"  [{'PASS' if rev_pass else 'FAIL'}] [T14b] Reverse-flow beta (+-0.1 m/s): Fy={fy_rp:+.4f}/{fy_rn:+.4f} N, Mz={mz_rp:+.4f}/{mz_rn:+.4f} Nm")

    # (c) Pure sideflow beta = +-90 deg: V_air_frd = (0, +-10, 0) => wind_world = (0, +-10, 0)
    r_sf_p = run_single_condition(
        RunConfig("T14c_sideflow_pos", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  wind_world_override=(0.0, +10.0, 0.0),
                  full_envelope_mode=True, cem_fp=-0.25, enable_status_topic=True, measure_step=1),
        validate=False,
    )
    r_sf_n = run_single_condition(
        RunConfig("T14c_sideflow_neg", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
                  wind_world_override=(0.0, -10.0, 0.0),
                  full_envelope_mode=True, cem_fp=-0.25, enable_status_topic=True, measure_step=1),
        validate=False,
    )
    cmp_sp = compare_run_to_ref(r_sf_p, rel_tol=0.01)
    cmp_sn = compare_run_to_ref(r_sf_n, rel_tol=0.01)
    fp, fn = r_sf_p["measured"]["force_meas_frd"], r_sf_n["measured"]["force_meas_frd"]
    mp, mn = r_sf_p["measured"]["torque_meas_frd"], r_sf_n["measured"]["torque_meas_frd"]
    sf_pass = (
        cmp_sp["pass"] and cmp_sn["pass"]
        and abs(float(fp[1])) > 1.0 and abs(float(mp[2])) > 0.5
        and float(np.linalg.norm(fp + fn)) < 1e-3
        and float(np.linalg.norm(mp + mn)) < 1e-3
    )
    all_pass = all_pass and sf_pass
    print(
        f"  [{'PASS' if sf_pass else 'FAIL'}] [T14c] Pure sideflow +-90 deg: "
        f"Fy={fp[1]:+.4f}/{fn[1]:+.4f} N, Mx={mp[0]:+.4f}/{mn[0]:+.4f}, Mz={mp[2]:+.4f}/{mn[2]:+.4f} Nm"
    )

    # (d) Local inflow cancellation + bracketing samples + blocked-thrust negative control
    props_d, surfs_d = _group_c_minimal_props_and_surfs(wing_immersion=0.25)
    prop_ref = ar.PropellerParams(
        name="puller_prop", mode="external_thrust", propeller_diameter=0.22,
        downstream_distance=0.50, wake_efficiency=0.85, wing_immersion=0.25,
    )
    _, _, dv_s_exact = ar.slipstream_delta_v(prop_ref, 6.0, 0.0, 1.2041)

    r_cancel = run_single_condition(
        RunConfig(
            "T14d_inflow_cancel", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
            wind_world_override=(+dv_s_exact, 0.0, 0.0),
            propellers=props_d, surf_overrides=surfs_d, prop_thrusts={"puller_prop": 6.0},
            full_envelope_mode=True, cem_fp=-0.25, enable_status_topic=True,
        ),
        validate=True,
    )
    eval_cancel = _eval_t14d_cancellation(
        r_cancel, expected_thrust=6.0, expected_dv_s=dv_s_exact
    )
    print(
        f"  [{'PASS' if eval_cancel['pass'] else 'FAIL'}] [T14d] Local inflow cancel "
        f"(V_air=-{dv_s_exact:.4f} m/s, T=6 N): rx={eval_cancel['rx_count']}, "
        f"has_cmd={eval_cancel['has_cmd']}, T_eff={eval_cancel['effective_thrust_N']:.3f} N, "
        f"dv_s={eval_cancel['dv_s_mps']:.4f} m/s, v_loc_res={eval_cancel['v_local_x_residual_mps']:+.4f} m/s"
    )

    # Bracketing samples on both sides of the cancellation point with elevator=+0.20 rad
    bracket_recs = []
    bracket_all_pass = True
    for b_label, v_air_x_target in [
        ("T14d_bracket_below", -15.6022),
        ("T14d_bracket_above", -11.6022),
    ]:
        r_b = run_single_condition(
            RunConfig(
                b_label, True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.20, 0.0),
                wind_world_override=(-v_air_x_target, 0.0, 0.0),
                propellers=props_d, surf_overrides=surfs_d, prop_thrusts={"puller_prop": 6.0},
                full_envelope_mode=True, cem_fp=-0.25, enable_status_topic=True,
            ),
            validate=False,
        )
        cmp_b = compare_run_to_ref(r_b, rel_tol=0.02)
        mb = r_b["measured"]
        finite_b = bool(
            np.all(np.isfinite(mb["a_meas_frd"]))
            and np.all(np.isfinite(mb["alpha_meas_frd"]))
        )
        f_norm = float(np.linalg.norm(mb["force_meas_frd"]))
        m_norm = float(np.linalg.norm(mb["torque_meas_frd"]))
        nonzero_b = (f_norm > 0.1) and (m_norm > 0.01)
        st_b = mb.get("status") or {}
        p_b = (st_b.get("propellers") or [{}])[0]
        slip_active_b = (
            int(p_b.get("rx_count", 0)) > 0
            and (p_b.get("has_cmd") is True)
            and abs(float(p_b.get("effective_thrust_N", 0.0)) - 6.0) < 0.05
            and abs(float(p_b.get("dv_s_mps", 0.0)) - dv_s_exact) < 0.1
        )
        b_pass = bool(cmp_b["pass"] and finite_b and nonzero_b and slip_active_b)
        bracket_all_pass = bracket_all_pass and b_pass
        print(
            f"  [{'PASS' if b_pass else 'FAIL'}] [T14d bracket] {b_label} "
            f"(V_air_x={v_air_x_target:.4f} m/s, elev=+0.20 rad): "
            f"|F|={f_norm:.4f} N, |M|={m_norm:.4f} Nm, T_eff={float(p_b.get('effective_thrust_N', 0.0)):.3f} N"
        )
        bracket_recs.append({
            "label": b_label,
            "v_air_x_mps": v_air_x_target,
            "elevator_rad": 0.20,
            "pass": b_pass,
            "finite_ok": finite_b,
            "nonzero_ok": nonzero_b,
            "slip_active_ok": slip_active_b,
            "force_norm_N": f_norm,
            "torque_norm_Nm": m_norm,
            "force_meas_frd": mb["force_meas_frd"].tolist(),
            "force_ref_frd": mb["ref_fixed"].force_frd.tolist(),
            "torque_meas_frd": mb["torque_meas_frd"].tolist(),
            "torque_ref_frd": mb["ref_fixed"].torque_cg_frd.tolist(),
            "prop_rx_count": int(p_b.get("rx_count", 0)),
            "prop_effective_thrust_N": float(p_b.get("effective_thrust_N", 0.0)),
            "prop_dv_s_mps": float(p_b.get("dv_s_mps", 0.0)),
            "comparison": cmp_b,
        })

    # Embedded blocked-thrust negative control: suppress thrust publish and pass
    # into the exact same `_eval_t14d_cancellation(...)` evaluator.
    r_blocked = run_single_condition(
        RunConfig(
            "T14d_inflow_cancel_blocked", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
            wind_world_override=(+dv_s_exact, 0.0, 0.0),
            propellers=props_d, surf_overrides=surfs_d, prop_thrusts={"puller_prop": 6.0},
            full_envelope_mode=True, cem_fp=-0.25, enable_status_topic=True,
            suppress_topic_publish=True,
        ),
        validate=False,
    )
    eval_blocked = _eval_t14d_cancellation(
        r_blocked, expected_thrust=6.0, expected_dv_s=dv_s_exact
    )
    blocked_neg_pass = (
        (eval_blocked["condition_active_pass"] is False)
        and (eval_blocked["pass"] is False)
    )
    print(
        f"  [{'PASS' if blocked_neg_pass else 'FAIL'}] [T14d neg-control] Blocked thrust rejected: "
        f"condition_active_pass={eval_blocked['condition_active_pass']}, "
        f"rx={eval_blocked['rx_count']}, has_cmd={eval_blocked['has_cmd']}, "
        f"T_eff={eval_blocked['effective_thrust_N']:.3f} N, v_loc_res={eval_blocked['v_local_x_residual_mps']:+.4f} m/s"
    )

    cancel_pass = bool(eval_cancel["pass"] and bracket_all_pass and blocked_neg_pass)
    all_pass = all_pass and cancel_pass

    # (e) Loaded 3D spherical continuity (Review §1):
    #   (e1) Reverse-flow aileron in headless Gazebo: servo_0=0.2, Cen_ctrl_alpha=-0.30, V_air=(-10, 0, +-1e-4)
    #   (e2) Pure-sideflow elevator in headless Gazebo: servo_2=0.25, post_stall_eff=0.55, V_air=(+-1e-4, 10, 0)
    #   (e3) Pure-sideflow roll-rate damping via aero_reference.py: omega_x=1.0, roll_damping_post_stall=0.25
    eps_3d = 1.0e-4

    def _run_t14e_step1_gazebo(
        label: str,
        wind_world: Tuple[float, float, float],
        surf_name: str,
        surf_ov: SurfOverride,
        cmd_topic: str,
        target_rad: float,
        validate_flag: bool,
    ) -> Dict[str, Any]:
        cfg_e = RunConfig(
            label=label, use_propwash_plugin=True, v_inf=0.0, alpha_deg=0.0,
            wind_world_override=wind_world, full_envelope_mode=True, cem_fp=-0.25,
            surf_overrides={surf_name: surf_ov}, enable_status_topic=True,
            status_rate_hz=0.0, check_joint_tol=False,
        )
        tr_e = run_transient_trace(cfg_e, [(5, {cmd_topic: target_rad})], validate=validate_flag)
        if not tr_e["trace"] or tr_e["missing_steps"]:
            raise RuntimeError(f"[{label}] Missing trace steps: {tr_e['missing_steps']}")
        e1 = tr_e["trace"][0]
        st1 = e1["status"]
        cs_map = {c["name"]: c for c in st1.get("control_surfaces", [])}
        actual_rad = float(cs_map[surf_name]["actual_rad"])
        if e1["step"] != 1 or not e1["alpha_valid"] or abs(actual_rad - target_rad) >= 1e-6:
            raise RuntimeError(
                f"[{label}] Step-1 precondition failed: step={e1['step']}, "
                f"alpha_valid={e1['alpha_valid']}, actual_rad={actual_rad} vs {target_rad}"
            )
        st_in = ar.AeroState(
            wind_world=np.asarray(wind_world, dtype=float),
            joint_positions={surf_name: actual_rad},
        )
        ref = ar.compute_aero(
            tr_e["params"], tr_e["inertial"], st_in,
            upstream_alpha0_bug=False, enable_extensions=True,
        )
        R_frd_from_flu = np.diag([1.0, -1.0, -1.0])
        cp_frd = R_frd_from_flu @ tr_e["params"].cp
        cg_frd = R_frd_from_flu @ tr_e["inertial"].cg_flu
        torque_cp_ref = ref.torque_cg_frd - np.cross(cp_frd - cg_frd, ref.force_frd)
        torque_cp_gz = np.asarray(st1["total_torque_frd"], dtype=float)
        torque_imu_gz = tr_e["inertial"].inertia_frd @ np.asarray(e1["alpha_frd"], dtype=float)
        return {
            "actual_rad": actual_rad,
            "torque_cp_gz": torque_cp_gz,
            "torque_cp_ref": torque_cp_ref,
            "torque_imu_gz": torque_imu_gz,
            "torque_imu_ref": ref.torque_cg_frd,
        }

    # (e1) Reverse-flow aileron: V_air=(-10, 0, +-eps) <=> wind_world=(+10, 0, +-eps)
    act_ail = ActuatorSpec(
        mode="builtin_actuator", cmd_topic="/wt/t14e_aileron",
        delay=0.0, time_constant=0.0, max_rate=0.0,
    )
    e1_pos = _run_t14e_step1_gazebo(
        "T14e_rev_ail_pos", (+10.0, 0.0, +eps_3d), "servo_0",
        SurfOverride(Cen_ctrl_alpha=-0.30, actuator=act_ail),
        "/wt/t14e_aileron", 0.2, validate_flag=True,
    )
    e1_neg = _run_t14e_step1_gazebo(
        "T14e_rev_ail_neg", (+10.0, 0.0, -eps_3d), "servo_0",
        SurfOverride(Cen_ctrl_alpha=-0.30, actuator=act_ail),
        "/wt/t14e_aileron", 0.2, validate_flag=False,
    )
    mz_cp_pos, mz_cp_neg = float(e1_pos["torque_cp_gz"][2]), float(e1_neg["torque_cp_gz"][2])
    mz_imu_pos, mz_imu_neg = float(e1_pos["torque_imu_gz"][2]), float(e1_neg["torque_imu_gz"][2])
    mz_cp_ref_pos, mz_cp_ref_neg = float(e1_pos["torque_cp_ref"][2]), float(e1_neg["torque_cp_ref"][2])
    mz_imu_ref_pos, mz_imu_ref_neg = float(e1_pos["torque_imu_ref"][2]), float(e1_neg["torque_imu_ref"][2])
    dmz_cp = abs(mz_cp_pos - mz_cp_neg)
    dmz_imu = abs(mz_imu_pos - mz_imu_neg)
    e1_ref_err = max(
        abs(mz_cp_pos - mz_cp_ref_pos), abs(mz_cp_neg - mz_cp_ref_neg),
        abs(mz_imu_pos - mz_imu_ref_pos), abs(mz_imu_neg - mz_imu_ref_neg),
    )
    e1_pass = (dmz_cp < 1e-3) and (dmz_imu < 1e-3) and (e1_ref_err < 1e-3)
    print(
        f"  [{'PASS' if e1_pass else 'FAIL'}] [T14e1] Reverse-flow aileron (servo_0=0.2, Cen_a=-0.30): "
        f"Mz_cp={mz_cp_pos:+.5f}/{mz_cp_neg:+.5f} (|d|={dmz_cp:.2e}), "
        f"Mz_imu={mz_imu_pos:+.5f}/{mz_imu_neg:+.5f} (|d|={dmz_imu:.2e}), ref_err={e1_ref_err:.2e} Nm"
    )

    # (e2) Pure-sideflow elevator: V_air=(+-eps, 10, 0) <=> wind_world=(-+eps, +10, 0)
    act_elev = ActuatorSpec(
        mode="builtin_actuator", cmd_topic="/wt/t14e_elevator",
        delay=0.0, time_constant=0.0, max_rate=0.0,
    )
    e2_pos = _run_t14e_step1_gazebo(
        "T14e_side_elev_pos", (-eps_3d, +10.0, 0.0), "servo_2",
        SurfOverride(post_stall_effectiveness=0.55, actuator=act_elev),
        "/wt/t14e_elevator", 0.25, validate_flag=False,
    )
    e2_neg = _run_t14e_step1_gazebo(
        "T14e_side_elev_neg", (+eps_3d, +10.0, 0.0), "servo_2",
        SurfOverride(post_stall_effectiveness=0.55, actuator=act_elev),
        "/wt/t14e_elevator", 0.25, validate_flag=False,
    )
    my_cp_pos, my_cp_neg = float(e2_pos["torque_cp_gz"][1]), float(e2_neg["torque_cp_gz"][1])
    my_imu_pos, my_imu_neg = float(e2_pos["torque_imu_gz"][1]), float(e2_neg["torque_imu_gz"][1])
    my_cp_ref_pos, my_cp_ref_neg = float(e2_pos["torque_cp_ref"][1]), float(e2_neg["torque_cp_ref"][1])
    my_imu_ref_pos, my_imu_ref_neg = float(e2_pos["torque_imu_ref"][1]), float(e2_neg["torque_imu_ref"][1])
    dmy_cp = abs(my_cp_pos - my_cp_neg)
    dmy_imu = abs(my_imu_pos - my_imu_neg)
    e2_ref_err = max(
        abs(my_cp_pos - my_cp_ref_pos), abs(my_cp_neg - my_cp_ref_neg),
        abs(my_imu_pos - my_imu_ref_pos), abs(my_imu_neg - my_imu_ref_neg),
    )
    e2_pass = (dmy_cp < 1e-3) and (dmy_imu < 1e-3) and (e2_ref_err < 1e-3)
    print(
        f"  [{'PASS' if e2_pass else 'FAIL'}] [T14e2] Pure-sideflow elevator (servo_2=0.25, eta=0.55): "
        f"My_cp={my_cp_pos:+.5f}/{my_cp_neg:+.5f} (|d|={dmy_cp:.2e}), "
        f"My_imu={my_imu_pos:+.5f}/{my_imu_neg:+.5f} (|d|={dmy_imu:.2e}), ref_err={e2_ref_err:.2e} Nm"
    )

    # (e3) Pure-sideflow roll-rate damping (roll_damping_post_stall=0.25):
    #      (1) Direct headless Gazebo Jetty observation over 5 paused steps at
    #          V_air=(+-eps, 10, 0), where Cellb*beta*q_tot accelerates genuine
    #          non-zero omega_x on steps 1..4; compare step-5 Mx_cp & Mx_imu
    #          and verify match vs aero_reference.py.
    #      (2) Analytical omega_x=1.0 rad/s aero_reference.py check (matching CTest).
    r_e3_gz_pos = run_single_condition(
        RunConfig(
            "T14e3_side_roll_pos", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
            wind_world_override=(-eps_3d, +10.0, 0.0),
            full_envelope_mode=True, cem_fp=-0.25, roll_damping_post_stall=0.25,
            enable_status_topic=True, status_rate_hz=0.0, measure_step=5,
            check_joint_tol=False,
        ),
        validate=True,
    )
    r_e3_gz_neg = run_single_condition(
        RunConfig(
            "T14e3_side_roll_neg", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
            wind_world_override=(+eps_3d, +10.0, 0.0),
            full_envelope_mode=True, cem_fp=-0.25, roll_damping_post_stall=0.25,
            enable_status_topic=True, status_rate_hz=0.0, measure_step=5,
            check_joint_tol=False,
        ),
        validate=False,
    )
    m_e3_pos = r_e3_gz_pos["measured"]
    m_e3_neg = r_e3_gz_neg["measured"]
    omega_x_pos = float(m_e3_pos["omega_frd_in"][0])
    omega_x_neg = float(m_e3_neg["omega_frd_in"][0])
    mx_cp_e3_pos = float(m_e3_pos["status"]["total_torque_frd"][0])
    mx_cp_e3_neg = float(m_e3_neg["status"]["total_torque_frd"][0])
    mx_imu_e3_pos = float(m_e3_pos["torque_meas_frd"][0])
    mx_imu_e3_neg = float(m_e3_neg["torque_meas_frd"][0])
    R_frd_wt = np.diag([1.0, -1.0, -1.0])
    cp_frd_wt = R_frd_wt @ np.asarray(r_e3_gz_pos["cp"], dtype=float)
    mx_imu_ref_e3_pos = float(m_e3_pos["ref_fixed"].torque_cg_frd[0])
    mx_imu_ref_e3_neg = float(m_e3_neg["ref_fixed"].torque_cg_frd[0])
    mx_cp_ref_e3_pos = float(
        (m_e3_pos["ref_fixed"].torque_cg_frd - np.cross(cp_frd_wt, m_e3_pos["ref_fixed"].force_frd))[0]
    )
    mx_cp_ref_e3_neg = float(
        (m_e3_neg["ref_fixed"].torque_cg_frd - np.cross(cp_frd_wt, m_e3_neg["ref_fixed"].force_frd))[0]
    )
    dmx_cp_e3 = abs(mx_cp_e3_pos - mx_cp_e3_neg)
    dmx_imu_e3 = abs(mx_imu_e3_pos - mx_imu_e3_neg)
    e3_gz_ref_err = max(
        abs(mx_cp_e3_pos - mx_cp_ref_e3_pos),
        abs(mx_cp_e3_neg - mx_cp_ref_e3_neg),
        abs(mx_imu_e3_pos - mx_imu_ref_e3_pos),
        abs(mx_imu_e3_neg - mx_imu_ref_e3_neg),
    )
    e3_gz_pass = (
        abs(omega_x_pos) > 0.01
        and abs(omega_x_neg) > 0.01
        and dmx_cp_e3 < 1e-3
        and dmx_imu_e3 < 1e-3
        and e3_gz_ref_err < 1e-3
    )

    sdf_e3 = build_wind_tunnel_sdf(
        RunConfig(
            "T14e_roll_damp_ref", True, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0),
            full_envelope_mode=True, cem_fp=-0.25, roll_damping_post_stall=0.25,
        )
    )
    params_e3 = ar.load_aero_params_from_sdf(sdf_e3)
    iner_e3 = ar.load_composite_inertial_from_sdf(sdf_e3, model_name="wt_plane")
    ref_e3_pos = ar.compute_aero(
        params_e3, iner_e3,
        ar.AeroState(
            world_ang_vel=np.array([1.0, 0.0, 0.0]),
            wind_world=np.array([-eps_3d, +10.0, 0.0]),
        ),
        upstream_alpha0_bug=False, enable_extensions=True,
    )
    ref_e3_neg = ar.compute_aero(
        params_e3, iner_e3,
        ar.AeroState(
            world_ang_vel=np.array([1.0, 0.0, 0.0]),
            wind_world=np.array([+eps_3d, +10.0, 0.0]),
        ),
        upstream_alpha0_bug=False, enable_extensions=True,
    )
    mx_e3_pos = float(ref_e3_pos.torque_cg_frd[0])
    mx_e3_neg = float(ref_e3_neg.torque_cg_frd[0])
    dmx_e3 = abs(mx_e3_pos - mx_e3_neg)
    e3_ref_pass = (dmx_e3 < 1e-6) and (abs(mx_e3_pos) > 0.1)
    e3_pass = bool(e3_gz_pass and e3_ref_pass)
    print(
        f"  [{'PASS' if e3_pass else 'FAIL'}] [T14e3] Pure-sideflow roll-rate damping "
        f"(Gazebo step5 omega_x={omega_x_pos:+.4f}/{omega_x_neg:+.4f} rad/s, "
        f"Mx_cp={mx_cp_e3_pos:+.5f}/{mx_cp_e3_neg:+.5f} |d|={dmx_cp_e3:.2e}, "
        f"Mx_imu={mx_imu_e3_pos:+.5f}/{mx_imu_e3_neg:+.5f} |d|={dmx_imu_e3:.2e}, "
        f"ref_err={e3_gz_ref_err:.2e}; ref omega_x=1.0 |d|={dmx_e3:.2e} Nm)"
    )

    # (e4) Small-M reverse-flow continuity (Review §2):
    #      full_envelope_mode=True, M=3.0, V_air=(-10, 0, +-eps_3d) neutral in Gazebo Jetty
    def _run_t14e_m3_step1_gazebo(
        label: str,
        wind_world: Tuple[float, float, float],
        m_val: float,
        validate_flag: bool,
    ) -> Dict[str, Any]:
        cfg_m = RunConfig(
            label=label, use_propwash_plugin=True, v_inf=0.0, alpha_deg=0.0,
            wind_world_override=wind_world, full_envelope_mode=True, cem_fp=-0.25,
            enable_status_topic=True, status_rate_hz=0.0, check_joint_tol=False,
        )
        sdf_root = ET.fromstring(build_wind_tunnel_sdf(cfg_m))
        plugin_el = None
        for p_el in sdf_root.iter("plugin"):
            if p_el.attrib.get("filename") == PROPWASH_PLUGIN_FILE:
                plugin_el = p_el
                break
        if plugin_el is None:
            raise RuntimeError(f"[{label}] Missing {PROPWASH_PLUGIN_FILE} in wind-tunnel SDF")
        m_el = plugin_el.find("M")
        if m_el is None:
            m_el = ET.SubElement(plugin_el, "M")
        m_el.text = f"{m_val:.6f}"
        sdf_text = ET.tostring(sdf_root, encoding="unicode")

        partition = f"wt-m3-{os.getpid()}-{uuid.uuid4().hex[:8]}"
        _, env = resolve_plugin_env(base_env=os.environ, required=True)
        env["GZ_PARTITION"] = partition

        with tempfile.TemporaryDirectory(prefix="ap_wt_m3_") as tmpdir:
            sdf_path = Path(tmpdir) / "wind_tunnel_m3.sdf"
            sdf_path.write_text(sdf_text, encoding="utf-8")
            if validate_flag:
                validate_sdf(sdf_path)
            params_m = ar.load_aero_params_from_sdf(sdf_text)
            iner_m = ar.load_composite_inertial_from_sdf(sdf_text, model_name="wt_plane")
            sim_log = Path(tmpdir) / "sim.log"
            sim_proc = None
            st_stream = None
            st_stdout = ""
            try:
                with open(sim_log, "w", encoding="utf-8") as f_sim:
                    sim_proc = subprocess.Popen(
                        [GZ_BIN, "sim", "-s", str(sdf_path)],
                        env=env, stdout=f_sim, stderr=subprocess.STDOUT,
                        start_new_session=True,
                    )
                _wait_for_ready(env, [WT_STATUS_TOPIC], timeout_s=12.0)
                st_stream = TopicStream(env, WT_STATUS_TOPIC, stop_step=1, is_status_msg=True)
                time.sleep(1.0)
                _gz_step(env, 2)
                if not st_stream.wait_for_step(1, timeout_s=10.0):
                    raise TimeoutError(f"[{label}] Timed out waiting for status step 1")
            finally:
                if st_stream is not None:
                    st_stdout = st_stream.close()
                _kill_proc(sim_proc)

        st1 = None
        for m_obj in _parse_json_stream(st_stdout):
            try:
                inner = json.loads(m_obj.get("data", "{}"))
                if int(inner.get("sim_step", 0)) == 1:
                    st1 = inner
                    break
            except Exception:
                pass
        if st1 is None:
            raise RuntimeError(f"[{label}] Missing step-1 status message")

        st_in = ar.AeroState(wind_world=np.asarray(wind_world, dtype=float))
        ref = ar.compute_aero(
            params_m, iner_m, st_in, upstream_alpha0_bug=False, enable_extensions=True
        )
        R_frd = ar.frd_rotation_from_link(params_m.forward, params_m.upward)
        cp_frd = R_frd @ params_m.cp
        cg_frd = R_frd @ iner_m.cg_flu
        torque_cp_ref = ref.torque_cg_frd - np.cross(cp_frd - cg_frd, ref.force_frd)
        return {
            "force_cp_gz": np.asarray(st1["total_force_frd"], dtype=float),
            "torque_cp_gz": np.asarray(st1["total_torque_frd"], dtype=float),
            "force_cp_ref": ref.force_frd,
            "torque_cp_ref": torque_cp_ref,
        }

    m3_pos = _run_t14e_m3_step1_gazebo(
        "T14e_m3_reverse_pos", (+10.0, 0.0, +eps_3d), 3.0, validate_flag=True
    )
    m3_neg = _run_t14e_m3_step1_gazebo(
        "T14e_m3_reverse_neg", (+10.0, 0.0, -eps_3d), 3.0, validate_flag=False
    )
    fz_m3_pos, fz_m3_neg = float(m3_pos["force_cp_gz"][2]), float(m3_neg["force_cp_gz"][2])
    my_m3_pos, my_m3_neg = float(m3_pos["torque_cp_gz"][1]), float(m3_neg["torque_cp_gz"][1])
    dfz_m3_cp = abs(fz_m3_pos - fz_m3_neg)
    dmy_m3_cp = abs(my_m3_pos - my_m3_neg)
    m3_ref_err = max(
        float(np.max(np.abs(m3_pos["force_cp_gz"] - m3_pos["force_cp_ref"]))),
        float(np.max(np.abs(m3_neg["force_cp_gz"] - m3_neg["force_cp_ref"]))),
        float(np.max(np.abs(m3_pos["torque_cp_gz"] - m3_pos["torque_cp_ref"]))),
        float(np.max(np.abs(m3_neg["torque_cp_gz"] - m3_neg["torque_cp_ref"]))),
    )
    m3_pass = (dfz_m3_cp < 1e-4) and (dmy_m3_cp < 1e-3) and (m3_ref_err < 1e-4)
    print(
        f"  [{'PASS' if m3_pass else 'FAIL'}] [T14e_m3_reverse] Small-M reverse-flow (M=3.0, V_air=(-10,0,+-{eps_3d:g})): "
        f"Fz_cp={fz_m3_pos:+.6e}/{fz_m3_neg:+.6e} (|d|={dfz_m3_cp:.2e} N), "
        f"My_cp={my_m3_pos:+.6e}/{my_m3_neg:+.6e} (|d|={dmy_m3_cp:.2e} Nm), ref_err={m3_ref_err:.2e}"
    )

    t14e_pass = bool(e1_pass and e2_pass and e3_pass and m3_pass)
    all_pass = all_pass and t14e_pass

    return {
        "suite": "t14",
        "pass": all_pass,
        "validation_scope": (
            "numerical_continuity_and_singularity_free_only; "
            "external_full_envelope_windtunnel_accuracy_pending"
        ),
        "part_a_alpha_180_90": {
            "cases": alpha_recs, "df_179p9": df_180, "dt_179p9": dt_180,
            "continuity_pass": cont_180_pass,
        },
        "part_b_reverse_beta": {
            "pass": rev_pass, "Fy_pos": fy_rp, "Fy_neg": fy_rn,
            "Mz_pos": mz_rp, "Mz_neg": mz_rn,
        },
        "part_c_pure_sideflow": {
            "pass": sf_pass, "F_pos": fp.tolist(), "F_neg": fn.tolist(),
            "M_pos": mp.tolist(), "M_neg": mn.tolist(),
        },
        "part_d_inflow_cancellation": {
            "pass": cancel_pass,
            "dv_s_exact_mps": dv_s_exact,
            "nominal": eval_cancel,
            "bracketing": {"pass": bracket_all_pass, "samples": bracket_recs},
            "blocked_negative_control": {
                "pass": blocked_neg_pass,
                "eval": eval_blocked,
            },
        },
        "part_e_loaded_3d_continuity": {
            "pass": t14e_pass,
            "eps_mps": eps_3d,
            "reverse_flow_aileron": {
                "pass": e1_pass,
                "Mz_cp_pos_Nm": mz_cp_pos, "Mz_cp_neg_Nm": mz_cp_neg, "dMz_cp_Nm": dmz_cp,
                "Mz_imu_pos_Nm": mz_imu_pos, "Mz_imu_neg_Nm": mz_imu_neg, "dMz_imu_Nm": dmz_imu,
                "Mz_cp_ref_pos_Nm": mz_cp_ref_pos, "Mz_cp_ref_neg_Nm": mz_cp_ref_neg,
                "Mz_imu_ref_pos_Nm": mz_imu_ref_pos, "Mz_imu_ref_neg_Nm": mz_imu_ref_neg,
                "max_ref_err_Nm": e1_ref_err,
            },
            "pure_sideflow_elevator": {
                "pass": e2_pass,
                "My_cp_pos_Nm": my_cp_pos, "My_cp_neg_Nm": my_cp_neg, "dMy_cp_Nm": dmy_cp,
                "My_imu_pos_Nm": my_imu_pos, "My_imu_neg_Nm": my_imu_neg, "dMy_imu_Nm": dmy_imu,
                "My_cp_ref_pos_Nm": my_cp_ref_pos, "My_cp_ref_neg_Nm": my_cp_ref_neg,
                "My_imu_ref_pos_Nm": my_imu_ref_pos, "My_imu_ref_neg_Nm": my_imu_ref_neg,
                "max_ref_err_Nm": e2_ref_err,
            },
            "pure_sideflow_roll_damping": {
                "pass": e3_pass,
                "gazebo_step5": {
                    "pass": e3_gz_pass,
                    "omega_x_pos_rad_s": omega_x_pos,
                    "omega_x_neg_rad_s": omega_x_neg,
                    "Mx_cp_pos_Nm": mx_cp_e3_pos,
                    "Mx_cp_neg_Nm": mx_cp_e3_neg,
                    "dMx_cp_Nm": dmx_cp_e3,
                    "Mx_imu_pos_Nm": mx_imu_e3_pos,
                    "Mx_imu_neg_Nm": mx_imu_e3_neg,
                    "dMx_imu_Nm": dmx_imu_e3,
                    "Mx_cp_ref_pos_Nm": mx_cp_ref_e3_pos,
                    "Mx_cp_ref_neg_Nm": mx_cp_ref_e3_neg,
                    "Mx_imu_ref_pos_Nm": mx_imu_ref_e3_pos,
                    "Mx_imu_ref_neg_Nm": mx_imu_ref_e3_neg,
                    "max_ref_err_Nm": e3_gz_ref_err,
                },
                "ref_omega1": {
                    "pass": e3_ref_pass,
                    "Mx_pos_Nm": mx_e3_pos,
                    "Mx_neg_Nm": mx_e3_neg,
                    "dMx_Nm": dmx_e3,
                },
            },
            "small_m_reverse_flow": {
                "pass": m3_pass,
                "M": 3.0,
                "Fz_cp_pos_N": fz_m3_pos,
                "Fz_cp_neg_N": fz_m3_neg,
                "dFz_cp_N": dfz_m3_cp,
                "My_cp_pos_Nm": my_m3_pos,
                "My_cp_neg_Nm": my_m3_neg,
                "dMy_cp_Nm": dmy_m3_cp,
                "max_ref_err": m3_ref_err,
            },
        },
    }


def _strict_json_loads(raw: str) -> Dict[str, Any]:
    """Parse JSON strictly rejecting non-standard NaN / Infinity tokens."""
    def _reject_constant(token: str) -> Any:
        raise ValueError(f"Non-standard JSON constant {token!r}")

    obj = json.loads(raw, parse_constant=_reject_constant)
    if not isinstance(obj, dict):
        raise ValueError(f"Expected JSON object, got {type(obj).__name__}")
    return obj


def _all_finite(obj: Any) -> bool:
    if isinstance(obj, float):
        return math.isfinite(obj)
    if isinstance(obj, dict):
        return all(_all_finite(v) for v in obj.values())
    if isinstance(obj, (list, tuple)):
        return all(_all_finite(v) for v in obj)
    return True


def run_ci_smoke() -> Dict[str, Any]:
    """Fast (<15s) deterministic CI smoke test: baseline T1 cruise + static slipstream."""
    print("\n=== [CI Smoke] Fast Deterministic Baseline + Slipstream Check ===")
    all_pass = True

    r_base = run_single_condition(
        RunConfig(
            "CI_smoke_baseline_cruise",
            use_propwash_plugin=True,
            v_inf=16.0,
            alpha_deg=2.0,
            beta_deg=0.0,
            deltas=(0.0, 0.0, 0.0, 0.0),
            enable_status_topic=True,
            status_rate_hz=0.0,
        ),
        validate=True,
    )
    cmp_base = compare_run_to_ref(r_base, rel_tol=0.01)
    st_base = r_base["measured"]["status"]
    base_tel_ok = (
        isinstance(st_base, dict)
        and _all_finite(st_base)
        and "alpha_rad" in st_base
        and "beta_rad" in st_base
        and "q_inf_pa" in st_base
        and float(st_base["q_inf_pa"]) > 100.0
    )
    base_ok = bool(cmp_base["pass"] and base_tel_ok)
    all_pass = all_pass and base_ok
    print(
        f"  [{'PASS' if base_ok else 'FAIL'}] [CI_smoke_base] V=16 a=2 deg: "
        f"ref_match={cmp_base['pass']}, tel_ok={base_tel_ok}"
    )

    prop = PropConfig(
        name="puller_prop",
        mode="external_thrust",
        thrust_topic="/wt/ci_smoke/cmd_thrust",
        propeller_diameter=0.22,
        position=(0.22, 0.0, 0.0),
        axis=(1.0, 0.0, 0.0),
        downstream_distance=0.50,
        wake_efficiency=0.85,
    )
    r_slip = run_single_condition(
        RunConfig(
            "CI_smoke_static_slipstream",
            use_propwash_plugin=True,
            v_inf=0.0,
            alpha_deg=0.0,
            beta_deg=0.0,
            deltas=(0.0, 0.0, 0.25, 0.0),
            propellers=[prop],
            surf_overrides={"servo_2": SurfOverride(propeller="puller_prop", propwash_factor=0.6)},
            prop_thrusts={"puller_prop": 6.0},
            enable_status_topic=True,
            status_rate_hz=0.0,
        ),
        validate=False,
    )
    cmp_slip = compare_run_to_ref(r_slip, rel_tol=0.015)
    st_slip = r_slip["measured"]["status"]
    dv_s = float(st_slip["propellers"][0]["dv_s_mps"]) if st_slip else 0.0
    my_slip = float(st_slip["ctrl_slip_torque_frd"][1]) if st_slip else 0.0
    slip_ok = bool(cmp_slip["pass"] and dv_s > 5.0 and abs(my_slip) > 0.05)
    all_pass = all_pass and slip_ok
    print(
        f"  [{'PASS' if slip_ok else 'FAIL'}] [CI_smoke_slip] V=0 T=6N de=+0.25: "
        f"ref_match={cmp_slip['pass']}, dV_s={dv_s:.3f} m/s, slip_My={my_slip:+.4f} Nm"
    )

    acq_runs: List[Tuple[str, int, List[str]]] = []
    _record_acq(acq_runs, r_base)
    _record_acq(acq_runs, r_slip)
    return {
        "suite": "ci_smoke",
        "pass": all_pass,
        "baseline": {"pass": base_ok, "cmp": cmp_base, "telemetry_ok": base_tel_ok},
        "slipstream": {"pass": slip_ok, "cmp": cmp_slip, "dv_s_mps": dv_s, "slip_My_Nm": my_slip},
        **_summarize_acquisition(acq_runs),
    }


def _run_t15a_nonfinite_inputs() -> Dict[str, Any]:
    """T15a: NaN/+Inf/-Inf rejection, timeout preservation, and recovery across all 3 DoubleReceiver inputs."""
    print("  -- [T15a] Non-finite input rejection & timeout preservation (actuator, throttle, battery) --")
    elev_topic = "/wt/t15a/cmd_elev"
    prop_topic = "/wt/t15a/cmd_throttle"
    prop = PropConfig(
        name="main_prop",
        mode="builtin",
        cmd_topic=prop_topic,
        cmd_timeout=0.10,
        max_thrust=10.0,
        max_rpm=12000.0,
        delay=0.010,
        time_constant_up=0.03,
        time_constant_down=0.03,
        position=(0.22, 0.0, 0.0),
        axis=(1.0, 0.0, 0.0),
    )
    act = ActuatorSpec(
        mode="builtin_actuator",
        cmd_topic=elev_topic,
        init_angle=0.0,
        min_angle=-0.53,
        max_angle=0.53,
        delay=0.015,
        time_constant=0.030,
        max_rate=8.0,
        cmd_timeout=0.10,
        timeout_return_to_init=True,
    )
    cfg = RunConfig(
        label="T15a_nonfinite",
        use_propwash_plugin=True,
        v_inf=16.0,
        alpha_deg=2.0,
        propellers=[prop],
        surf_overrides={"servo_2": SurfOverride(actuator=act)},
        battery_voltage=12.6,
        nominal_voltage=12.6,
        enable_status_topic=True,
        status_rate_hz=0.0,
        check_joint_tol=False,
    )

    partition = f"wt-t15a-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    _, env = resolve_plugin_env(base_env=os.environ, required=True)
    env["GZ_PARTITION"] = partition

    with tempfile.TemporaryDirectory(prefix="ap_wt_t15a_") as tmpdir:
        sdf_path = Path(tmpdir) / "t15a.sdf"
        sdf_text = build_wind_tunnel_sdf(cfg)
        sdf_path.write_text(sdf_text, encoding="utf-8")
        validate_sdf(sdf_path)
        sim_log = Path(tmpdir) / "sim.log"

        sim_proc = None
        imu_stream: Optional[TopicStream] = None
        st_stream: Optional[TopicStream] = None
        st_stdout = ""
        cur_step = 0
        stage_steps: Dict[str, int] = {}
        try:
            with open(sim_log, "w", encoding="utf-8") as f_sim:
                sim_proc = subprocess.Popen(
                    [GZ_BIN, "sim", "-s", str(sdf_path)],
                    env=env,
                    stdout=f_sim,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            _wait_for_ready(env, ["/wt/imu", WT_STATUS_TOPIC], timeout_s=12.0, sim_proc=sim_proc)
            imu_stream = TopicStream(env, "/wt/imu", is_status_msg=False)
            st_stream = TopicStream(env, WT_STATUS_TOPIC, is_status_msg=True)
            _wait_for_topic_streams(
                env,
                [imu_stream, st_stream],
                timeout_s=10.0,
                sim_proc=sim_proc,
                extra_sub_topics=[elev_topic, prop_topic, WT_VOLTAGE_TOPIC],
            )

            def _advance(n_steps: int, stage_name: str) -> None:
                nonlocal cur_step
                cur_step += n_steps
                _gz_step(env, n_steps)
                imu_stream.require_step(cur_step, timeout_s=12.0, context=f"[T15a/{stage_name}] ")
                st_stream.require_step(cur_step, timeout_s=12.0, context=f"[T15a/{stage_name}] ")

            # Stage 1: Valid commands (60 steps = 60 ms < 100 ms timeout)
            _gz_pub_double(env, elev_topic, 0.20, repeats=2)
            _gz_pub_double(env, prop_topic, 0.80, repeats=2)
            _gz_pub_double(env, WT_VOLTAGE_TOPIC, 11.5, repeats=2)
            time.sleep(0.06)
            _advance(60, "valid_init")
            stage_steps["valid_init"] = cur_step

            # Stage 2: Single NaN on all 3 inputs (20 steps -> elapsed ~79 ms < 100 ms timeout)
            _gz_pub_double(env, elev_topic, float("nan"), repeats=1)
            _gz_pub_double(env, prop_topic, float("nan"), repeats=1)
            _gz_pub_double(env, WT_VOLTAGE_TOPIC, float("nan"), repeats=1)
            time.sleep(0.06)
            _advance(20, "single_nan")
            stage_steps["single_nan"] = cur_step

            # Stage 3: Sustained NaN / +Inf / -Inf past timeout (+150 steps -> elapsed ~229 ms > 100 ms)
            for idx_bad, bad_val in enumerate((float("nan"), float("inf"), float("-inf"))):
                _gz_pub_double(env, elev_topic, bad_val, repeats=2)
                _gz_pub_double(env, prop_topic, bad_val, repeats=2)
                _gz_pub_double(env, WT_VOLTAGE_TOPIC, bad_val, repeats=2)
                time.sleep(0.05)
                _advance(50, f"sustained_bad_{idx_bad}")
            stage_steps["sustained_timeout"] = cur_step

            # Stage 4: Valid recovery (+90 steps -> elapsed < 90 ms < 100 ms timeout)
            _gz_pub_double(env, elev_topic, -0.18, repeats=2)
            _gz_pub_double(env, prop_topic, 0.60, repeats=2)
            _gz_pub_double(env, WT_VOLTAGE_TOPIC, 12.2, repeats=2)
            time.sleep(0.06)
            _advance(90, "valid_recovery")
            stage_steps["valid_recovery"] = cur_step
        finally:
            if imu_stream is not None:
                imu_stream.close()
            if st_stream is not None:
                st_stdout = st_stream.close()
            _kill_proc(sim_proc)

    status_by_step: Dict[int, Dict[str, Any]] = {}
    strict_json_errors = 0
    nonfinite_frames = 0
    for outer in _parse_json_stream(st_stdout):
        raw_inner = outer.get("data", "")
        try:
            inner = _strict_json_loads(raw_inner)
        except Exception:
            strict_json_errors += 1
            continue
        if not _all_finite(inner):
            nonfinite_frames += 1
        step = int(inner.get("sim_step", 0))
        if step >= 1:
            status_by_step[step] = inner

    for sname, snum in stage_steps.items():
        if snum not in status_by_step:
            raise AcquisitionError(
                f"[T15a] Missing status frame for stage {sname} at step {snum}"
            )

    def _get_cs(st: Dict[str, Any], name: str) -> Dict[str, Any]:
        for c in st.get("control_surfaces", []):
            if c.get("name") == name:
                return c
        raise RuntimeError(f"[T15a] Control surface {name!r} missing in status")

    s1 = status_by_step[stage_steps["valid_init"]]
    s2 = status_by_step[stage_steps["single_nan"]]
    s3 = status_by_step[stage_steps["sustained_timeout"]]
    s4 = status_by_step[stage_steps["valid_recovery"]]

    e1, e2, e3, e4 = (_get_cs(s, "servo_2") for s in (s1, s2, s3, s4))
    p1, p2, p3, p4 = (s["propellers"][0] for s in (s1, s2, s3, s4))

    checks = {
        "strict_json_valid": (strict_json_errors == 0 and nonfinite_frames == 0),
        "additive_fields_present": all(
            k in s1 for k in ("battery_rejected_count", "alpha_rad", "beta_rad", "q_inf_pa")
        ) and all(
            k in e1 for k in ("rejected_count", "has_cmd", "cmd_timed_out", "last_cmd_sim_time_s")
        ) and ("rejected_count" in p1),
        "stage1_valid": (
            e1["has_cmd"] is True and e1["cmd_timed_out"] is False
            and e1["rx_count"] > 0 and e1["rejected_count"] == 0 and e1["actual_rad"] > 0.10
            and p1["has_cmd"] is True and p1["cmd_timed_out"] is False
            and p1["rx_count"] > 0 and p1["rejected_count"] == 0 and p1["effective_thrust_N"] > 4.0
            and s1["battery_has_msg"] is True and s1["battery_rx_count"] > 0
            and s1["battery_rejected_count"] == 0 and abs(s1["battery_voltage"] - 11.5) < 1e-6
        ),
        "stage2_single_nan_rejected": (
            e2["rx_count"] == e1["rx_count"] and e2["rejected_count"] >= 1
            and abs(e2["last_cmd_sim_time_s"] - e1["last_cmd_sim_time_s"]) < 1e-9
            and e2["cmd_timed_out"] is False and e2["actual_rad"] > 0.14
            and p2["rx_count"] == p1["rx_count"] and p2["rejected_count"] >= 1
            and abs(p2["last_cmd_sim_time_s"] - p1["last_cmd_sim_time_s"]) < 1e-9
            and p2["cmd_timed_out"] is False and p2["effective_thrust_N"] > 5.0
            and s2["battery_rx_count"] == s1["battery_rx_count"]
            and s2["battery_rejected_count"] >= 1
            and abs(s2["battery_last_sim_time_s"] - s1["battery_last_sim_time_s"]) < 1e-9
            and abs(s2["battery_voltage"] - 11.5) < 1e-6
        ),
        "stage3_sustained_bad_timeout_preserved": (
            e3["rx_count"] == e1["rx_count"] and e3["rejected_count"] >= e2["rejected_count"] + 3
            and abs(e3["last_cmd_sim_time_s"] - e1["last_cmd_sim_time_s"]) < 1e-9
            and e3["cmd_timed_out"] is True and abs(e3["actual_rad"]) < 0.02
            and p3["rx_count"] == p1["rx_count"] and p3["rejected_count"] >= p2["rejected_count"] + 3
            and abs(p3["last_cmd_sim_time_s"] - p1["last_cmd_sim_time_s"]) < 1e-9
            and p3["cmd_timed_out"] is True and p3["effective_thrust_N"] < 0.25
            and s3["battery_rx_count"] == s1["battery_rx_count"]
            and s3["battery_rejected_count"] >= s2["battery_rejected_count"] + 3
            and abs(s3["battery_last_sim_time_s"] - s1["battery_last_sim_time_s"]) < 1e-9
            and abs(s3["battery_voltage"] - 11.5) < 1e-6
        ),
        "stage4_valid_recovery": (
            e4["rx_count"] > e1["rx_count"] and e4["rejected_count"] == e3["rejected_count"]
            and e4["cmd_timed_out"] is False and e4["actual_rad"] < -0.12
            and p4["rx_count"] > p1["rx_count"] and p4["rejected_count"] == p3["rejected_count"]
            and p4["cmd_timed_out"] is False and p4["effective_thrust_N"] > 4.0
            and s4["battery_rx_count"] > s1["battery_rx_count"]
            and s4["battery_rejected_count"] == s3["battery_rejected_count"]
            and abs(s4["battery_voltage"] - 12.2) < 1e-6
        ),
    }
    passed = all(checks.values())
    print(
        f"  [{'PASS' if passed else 'FAIL'}] [T15a] json_err={strict_json_errors}, "
        f"rej(e/p/b)={e4['rejected_count']}/{p4['rejected_count']}/{s4['battery_rejected_count']}, "
        f"checks={checks}"
    )
    return {
        "pass": passed,
        "strict_json_errors": strict_json_errors,
        "nonfinite_frames": nonfinite_frames,
        "checks": checks,
        "stage_steps": stage_steps,
        **_summarize_acquisition([("T15a_nonfinite", 1, [])]),
    }


def _run_t15b_subscription_errors() -> Dict[str, Any]:
    """T15b: (i) valid topic with zero messages loads & runs normally;
    (ii) explicit invalid topic '/invalid name' fails config cleanly across all 4 input paths."""
    print("  -- [T15b] Valid silent topics vs explicit invalid subscription failure --")
    all_pass = True

    # (i) Valid topics with zero messages published
    p_ext = PropConfig(name="ext_silent", mode="external_thrust", thrust_topic="/wt/t15b/silent_thrust")
    p_bi = PropConfig(name="bi_silent", mode="builtin", cmd_topic="/wt/t15b/silent_throttle", max_thrust=10.0)
    act_s = ActuatorSpec(mode="builtin_actuator", cmd_topic="/wt/t15b/silent_elev", delay=0.0, time_constant=0.0, max_rate=0.0)
    r_silent = run_single_condition(
        RunConfig(
            label="T15b_valid_silent",
            use_propwash_plugin=True,
            v_inf=16.0,
            alpha_deg=2.0,
            propellers=[p_ext, p_bi],
            surf_overrides={"servo_2": SurfOverride(actuator=act_s)},
            battery_voltage=12.6,
            nominal_voltage=12.6,
            enable_status_topic=True,
            status_rate_hz=0.0,
            measure_step=10,
            check_joint_tol=False,
            suppress_topic_publish=True,
        ),
        validate=True,
    )
    st_sil = r_silent["measured"]["status"]
    cs_sil = next((c for c in st_sil["control_surfaces"] if c["name"] == "servo_2"), {})
    silent_ok = (
        isinstance(st_sil, dict)
        and all(
            (p["has_cmd"] is False and p["rx_count"] == 0 and p["effective_thrust_N"] == 0.0)
            for p in st_sil["propellers"]
        )
        and cs_sil.get("has_cmd") is False
        and cs_sil.get("rx_count") == 0
        and st_sil.get("battery_has_msg") is False
        and st_sil.get("battery_rx_count") == 0
        and float(np.linalg.norm(r_silent["measured"]["a_meas_frd"])) > 1.0
    )
    all_pass = all_pass and silent_ok
    print(f"  [{'PASS' if silent_ok else 'FAIL'}] [T15b_valid_silent] zero-msg topics load & apply baseline aero")

    # (ii) Invalid topic "/invalid name" for all 4 input paths
    bad_topic = "/invalid name"
    invalid_cases: List[Tuple[str, RunConfig, bool]] = [
        (
            "external_thrust",
            RunConfig(
                label="T15b_bad_ext",
                use_propwash_plugin=True,
                v_inf=16.0,
                alpha_deg=2.0,
                propellers=[PropConfig(name="p0", mode="external_thrust", thrust_topic=bad_topic)],
                enable_status_topic=True,
                status_rate_hz=0.0,
                check_joint_tol=False,
            ),
            False,
        ),
        (
            "builtin_throttle",
            RunConfig(
                label="T15b_bad_builtin",
                use_propwash_plugin=True,
                v_inf=16.0,
                alpha_deg=2.0,
                propellers=[PropConfig(name="p0", mode="builtin", cmd_topic=bad_topic, max_thrust=10.0)],
                enable_status_topic=True,
                status_rate_hz=0.0,
                check_joint_tol=False,
            ),
            False,
        ),
        (
            "builtin_actuator",
            RunConfig(
                label="T15b_bad_actuator",
                use_propwash_plugin=True,
                v_inf=16.0,
                alpha_deg=2.0,
                surf_overrides={
                    "servo_2": SurfOverride(
                        actuator=ActuatorSpec(mode="builtin_actuator", cmd_topic=bad_topic)
                    )
                },
                enable_status_topic=True,
                status_rate_hz=0.0,
                check_joint_tol=False,
            ),
            False,
        ),
        (
            "battery_voltage",
            RunConfig(
                label="T15b_bad_battery",
                use_propwash_plugin=True,
                v_inf=16.0,
                alpha_deg=2.0,
                battery_voltage=12.6,
                nominal_voltage=12.6,
                enable_status_topic=True,
                status_rate_hz=0.0,
                check_joint_tol=False,
            ),
            True,
        ),
    ]

    invalid_recs: List[Dict[str, Any]] = []
    for name, cfg_bad, patch_batt in invalid_cases:
        sdf_text = build_wind_tunnel_sdf(cfg_bad)
        if patch_batt:
            sdf_text = sdf_text.replace(
                f"<voltage_topic>{WT_VOLTAGE_TOPIC}</voltage_topic>",
                f"<voltage_topic>{bad_topic}</voltage_topic>",
            )
        partition = f"wt-t15b-{name}-{os.getpid()}-{uuid.uuid4().hex[:6]}"
        _, env = resolve_plugin_env(base_env=os.environ, required=True)
        env["GZ_PARTITION"] = partition
        with tempfile.TemporaryDirectory(prefix=f"ap_wt_t15b_{name}_") as tmpdir:
            sdf_path = Path(tmpdir) / f"bad_{name}.sdf"
            sdf_path.write_text(sdf_text, encoding="utf-8")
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
                _wait_for_ready(env, ["/wt/imu"], timeout_s=12.0, sim_proc=sim_proc)
                imu_stream = TopicStream(env, "/wt/imu", stop_step=10, is_status_msg=False)
                st_stream = TopicStream(env, WT_STATUS_TOPIC, is_status_msg=True)
                _wait_for_topic_streams(env, [imu_stream], timeout_s=10.0, sim_proc=sim_proc)
                _gz_step(env, 12)
                imu_stream.require_step(10, timeout_s=10.0, context=f"[T15b/{name}] ")
                time.sleep(0.15)
            finally:
                if imu_stream is not None:
                    imu_stdout = imu_stream.close()
                if st_stream is not None:
                    st_stdout = st_stream.close()
                _kill_proc(sim_proc)
            log_text = sim_log.read_text(encoding="utf-8", errors="replace")

        imu_msgs = _parse_json_stream(imu_stdout)
        st_msgs = _parse_json_stream(st_stdout)
        max_a = max(
            (
                max(
                    abs(float(m.get("linearAcceleration", {}).get(ax, 0.0)))
                    for ax in ("x", "y", "z")
                )
                for m in imu_msgs
            ),
            default=float("nan"),
        )
        max_w = max(
            (
                max(
                    abs(float(m.get("angularVelocity", {}).get(ax, 0.0)))
                    for ax in ("x", "y", "z")
                )
                for m in imu_msgs
            ),
            default=float("nan"),
        )
        low_log = log_text.lower()
        has_err_log = ("failed to subscribe" in low_log) or ("invalid name" in low_log)
        no_status = len(st_msgs) == 0
        no_forces = math.isfinite(max_a) and max_a < 1e-5 and math.isfinite(max_w) and max_w < 1e-5
        ok_case = bool(has_err_log and no_status and no_forces and len(imu_msgs) >= 10)
        all_pass = all_pass and ok_case
        print(
            f"  [{'PASS' if ok_case else 'FAIL'}] [T15b_invalid_{name}] "
            f"err_log={has_err_log}, status_msgs={len(st_msgs)}, max_a={max_a:.2e}, max_w={max_w:.2e}"
        )
        invalid_recs.append({
            "case": name,
            "pass": ok_case,
            "has_err_log": has_err_log,
            "status_msgs": len(st_msgs),
            "max_a": max_a,
            "max_w": max_w,
        })

    acq_runs_b: List[Tuple[str, int, List[str]]] = []
    _record_acq(acq_runs_b, r_silent)
    for rec in invalid_recs:
        acq_runs_b.append((f"T15b_invalid_{rec['case']}", 1, []))
    return {
        "pass": all_pass,
        "valid_silent_pass": silent_ok,
        "invalid_cases": invalid_recs,
        **_summarize_acquisition(acq_runs_b),
    }


def _run_t15c_defaults_parity(max_acquisition_retries: int = 2) -> Dict[str, Any]:
    """T15c: Gazebo plugin vs aero_reference.py parity across all 6 SDF default/binding cases.

    Uses the same bounded empty-stream startup retry (`msgs=0` / startup topic
    timeout only, fresh `GZ_PARTITION`) as `run_single_condition`, recording
    per-case `acquisition_attempts` and `failed_partitions`. Never retries on
    partial stream drops, invalid JSON, or numerical mismatches.
    """
    print("  -- [T15c] SDF defaults & single-propeller auto-binding parity (6 cases) --")
    zephyr_sdf = REPO_ROOT / "models" / "zephyr_advanced_with_ardupilot" / "model.sdf"
    z_root = ET.parse(str(zephyr_sdf)).getroot()
    base_plugin = None
    for p in z_root.iter("plugin"):
        if "AdvancedLiftDrag" in p.attrib.get("filename", ""):
            base_plugin = p
            break
    if base_plugin is None:
        raise RuntimeError(f"Could not find AdvancedLiftDrag plugin in {zephyr_sdf}")

    def _set_el(parent: ET.Element, tag: str, text: str) -> ET.Element:
        el = parent.find(tag)
        if el is None:
            el = ET.SubElement(parent, tag)
        el.text = text
        return el

    cases = [
        "explicit",
        "implicit_single",
        "axis",
        "propeller_diameter",
        "max_thrust",
        "inherit_distance",
    ]
    thrust_topic = "/wt/t15c/thrust"
    left_topic = "/wt/t15c/left"
    recs: Dict[str, Dict[str, Any]] = {}
    acq_runs: List[Tuple[str, int, List[str]]] = []
    max_attempts = max(1, int(max_acquisition_retries) + 1)
    all_pass = True

    for idx, case in enumerate(cases):
        plugin = copy.deepcopy(base_plugin)
        _set_el(plugin, "link_name", "wing")
        _set_el(plugin, "status_topic", WT_STATUS_TOPIC)
        _set_el(plugin, "status_rate_hz", "0")
        batt = plugin.find("battery")
        if batt is not None:
            plugin.remove(batt)

        prop = plugin.find("propeller")
        assert prop is not None
        prop_name = (prop.findtext("name") or "pusher_prop").strip()
        _set_el(prop, "mode", "external_thrust")
        cmd_el = prop.find("cmd_topic")
        if cmd_el is not None:
            cmd_el.tag = "thrust_topic"
            cmd_el.text = thrust_topic
        else:
            _set_el(prop, "thrust_topic", thrust_topic)
        _set_el(prop, "downstream_distance", "0.12")

        cs_list = plugin.findall("control_surface")
        left = cs_list[0]
        left_name = (left.findtext("name") or "flap_left_joint").strip()
        for c_idx, cs_el in enumerate(cs_list):
            _set_el(cs_el, "joint_optional", "true")
            act_el = cs_el.find("actuator")
            if act_el is not None:
                _set_el(act_el, "delay", "0")
                _set_el(act_el, "time_constant", "0")
                _set_el(act_el, "max_rate", "0")
                _set_el(act_el, "cmd_timeout", "0")
                _set_el(act_el, "cmd_topic", left_topic if c_idx == 0 else f"/wt/t15c/unused_{c_idx}")
            if c_idx > 0:
                _set_el(cs_el, "propwash_factor", "0")
                pe_ref = cs_el.find("propeller")
                if pe_ref is not None:
                    cs_el.remove(pe_ref)

        _set_el(left, "propwash_factor", "1")
        if case != "implicit_single":
            _set_el(left, "propeller", prop_name)
        else:
            pe_ref = left.find("propeller")
            if pe_ref is not None:
                left.remove(pe_ref)
        if case == "inherit_distance":
            _set_el(left, "downstream_distance", "-1")
        if case in ("axis", "propeller_diameter", "max_thrust"):
            rem = prop.find(case)
            if rem is not None:
                prop.remove(rem)

        command_n = 26.0 if case == "max_thrust" else 6.0
        plugin_xml = ET.tostring(plugin, encoding="unicode")
        # Locked-wing 0g world with forward = (0, -1, 0), so wind_world = -8*forward = (0, +8, 0).
        world_sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="wind_tunnel">
    <physics name="1ms" type="ignore">
      <max_step_size>{DT}</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <gravity>0 0 0</gravity>
    <wind><linear_velocity>0 8 0</linear_velocity></wind>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <model name="zephyr_defaults_bench">
      <link name="wing">
        <inertial>
          <mass>1.901</mass>
          <inertia><ixx>0.2</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.2</iyy><iyz>0</iyz><izz>0.2</izz></inertia>
        </inertial>
      </link>
      <joint name="lock_wing" type="fixed">
        <parent>world</parent>
        <child>wing</child>
      </joint>
      {plugin_xml}
    </model>
  </world>
</sdf>
"""
        case_attempts = 0
        case_failed_partitions: List[str] = []
        st_stdout = ""
        for attempt in range(1, max_attempts + 1):
            case_attempts = attempt
            partition = f"wt-t15c-{case}-{os.getpid()}-{uuid.uuid4().hex[:6]}"
            _, env = resolve_plugin_env(base_env=os.environ, required=True)
            env["GZ_PARTITION"] = partition
            try:
                with tempfile.TemporaryDirectory(prefix=f"ap_wt_t15c_{case}_") as tmpdir:
                    sdf_path = Path(tmpdir) / f"defaults_{case}.sdf"
                    sdf_path.write_text(world_sdf, encoding="utf-8")
                    if idx == 0 and attempt == 1:
                        validate_sdf(sdf_path)
                    sim_log = Path(tmpdir) / "sim.log"
                    sim_proc = None
                    st_stream: Optional[TopicStream] = None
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
                        _wait_for_ready(env, [WT_STATUS_TOPIC], timeout_s=12.0, sim_proc=sim_proc)
                        st_stream = TopicStream(env, WT_STATUS_TOPIC, stop_step=10, is_status_msg=True)
                        _wait_for_topic_streams(
                            env,
                            [st_stream],
                            timeout_s=10.0,
                            sim_proc=sim_proc,
                            extra_sub_topics=[thrust_topic, left_topic],
                        )
                        _gz_pub_double(env, left_topic, 0.20, repeats=2)
                        _gz_pub_double(env, thrust_topic, command_n, repeats=2)
                        time.sleep(0.06)
                        _gz_step(env, 10)
                        st_stream.require_step(10, timeout_s=10.0, context=f"[T15c/{case}] ")
                    finally:
                        if st_stream is not None:
                            st_stdout = st_stream.close()
                        _kill_proc(sim_proc)
                # Confirm exact step 10 is present before exiting the acquisition loop.
                extract_status_record_for_step(st_stdout, 10, context=f"[T15c/{case}] ")
                break
            except AcquisitionError as exc:
                if attempt < max_attempts and _is_empty_stream_acquisition_error(exc):
                    case_failed_partitions.append(partition)
                    continue
                raise

        st10 = None
        for outer in _parse_json_stream(st_stdout):
            inner = _strict_json_loads(outer.get("data", "{}"))
            if int(inner.get("sim_step", 0)) == 10:
                st10 = inner
                break
        if st10 is None:
            raise AcquisitionError(f"[T15c/{case}] Missing status message at step 10")

        params = ar.load_aero_params_from_sdf(world_sdf)
        inertial = ar.InertialParams(1.0, params.cp, np.eye(3), np.eye(3))
        st_ref = ar.AeroState(
            wind_world=-8.0 * params.forward,
            joint_positions={c["name"]: float(c["actual_rad"]) for c in st10["control_surfaces"]},
            prop_thrusts={prop_name: command_n},
        )
        ref_res = ar.compute_aero(params, inertial, st_ref)
        ref_diag = ref_res.prop_diagnostics[prop_name]

        rt = st10["propellers"][0]
        p_thrust = float(rt["effective_thrust_N"])
        p_dvs = float(rt["dv_s_mps"])
        p_my = float(st10["ctrl_slip_torque_frd"][1])
        r_thrust = float(ref_diag["thrust_eff"])
        r_dvs = float(ref_diag["dV_s"])
        r_my = float(ref_res.ctrl_slip_torque_frd[1])

        err_thrust = abs(p_thrust - r_thrust)
        err_dvs = abs(p_dvs - r_dvs)
        err_my = abs(p_my - r_my)
        ok_case = (
            int(rt["rx_count"]) > 0
            and err_thrust < 1e-4
            and err_dvs < 1e-4
            and err_my < 1e-4
        )
        if case == "propeller_diameter":
            ok_case = ok_case and abs(p_my) < 1e-9 and abs(r_my) < 1e-9
        if case == "max_thrust":
            ok_case = ok_case and abs(p_thrust - 26.0) < 1e-6 and p_my > 9.5
        all_pass = all_pass and ok_case
        print(
            f"  [{'PASS' if ok_case else 'FAIL'}] [T15c/{case}] "
            f"T={p_thrust:.3f}/{r_thrust:.3f}N, dV_s={p_dvs:.4f}/{r_dvs:.4f}, "
            f"slip_My={p_my:.5f}/{r_my:.5f} Nm (|err|={err_my:.2e})"
        )
        acq_runs.append((f"T15c/{case}", case_attempts, case_failed_partitions))
        recs[case] = {
            "pass": ok_case,
            "acquisition_attempts": case_attempts,
            "failed_partitions": case_failed_partitions,
            "plugin_thrust_N": p_thrust,
            "ref_thrust_N": r_thrust,
            "plugin_dv_s_mps": p_dvs,
            "ref_dv_s_mps": r_dvs,
            "plugin_slip_My_Nm": p_my,
            "ref_slip_My_Nm": r_my,
            "abs_err_My_Nm": err_my,
        }

    # Cross-case equivalence: implicit_single, axis, inherit_distance == explicit
    exp_my = recs["explicit"]["plugin_slip_My_Nm"]
    equiv_ok = all(
        abs(recs[c]["plugin_slip_My_Nm"] - exp_my) < 1e-4
        for c in ("implicit_single", "axis", "inherit_distance")
    )
    all_pass = all_pass and equiv_ok
    return {
        "pass": all_pass,
        "equiv_ok": equiv_ok,
        "cases": recs,
        **_summarize_acquisition(acq_runs),
    }


def _run_t15d_dynamic_reference() -> Dict[str, Any]:
    """T15d: wt_bench.run_single_condition dynamic propulsion matches plugin, IMU & analytical solution."""
    print("  -- [T15d] Single-point wind-tunnel dynamic propulsion reference (3 cases) --")
    all_pass = True
    recs: List[Dict[str, Any]] = []
    acq_runs: List[Tuple[str, int, List[str]]] = []
    for idx, (delay, tau) in enumerate(((0.0, 0.0), (0.0, 0.04), (0.010, 0.04))):
        prop = PropConfig(
            mode="builtin",
            name="test",
            cmd_topic="/wt/t15d/cmd_throttle",
            max_thrust=10.0,
            delay=delay,
            time_constant_up=tau,
            time_constant_down=tau,
        )
        cfg = RunConfig(
            label=f"T15d_d{delay:g}_t{tau:g}",
            use_propwash_plugin=True,
            v_inf=0.0,
            alpha_deg=0.0,
            propellers=[prop],
            prop_cmds={"test": 0.8},
            area_override=0.0,
            enable_status_topic=True,
            status_rate_hz=0.0,
            measure_step=80,
            check_joint_tol=False,
        )
        res = run_single_condition(cfg, validate=(idx == 0))
        _record_acq(acq_runs, res)
        s1 = res["step1"]
        s2 = res["step2"]
        sm = res["measured"]

        p1 = s1["status"]["propellers"][0]
        pm = sm["status"]["propellers"][0]
        n_step = int(sm["status"]["sim_step"])
        expected_n = (
            8.0 * (1.0 - math.exp(-max(0.0, n_step * DT - delay) / tau))
            if tau > 0.0
            else 8.0
        )
        plugin_n = float(pm["effective_thrust_N"])
        imu_n = float(sm["force_meas_frd"][0])
        ref_n = float(sm["ref_fixed"].force_frd[0])

        step1_ok = (
            int(p1["rx_count"]) > 0
            and abs(float(p1["cmd_value"]) - 0.8) < 1e-9
            and abs(float(p1["effective_thrust_N"]) - float(s1["ref_fixed"].force_frd[0])) < 1e-4
        )
        step2_ok = abs(
            float(s2["status"]["propellers"][0]["effective_thrust_N"])
            - float(s2["ref_fixed"].force_frd[0])
        ) < 1e-4
        err_plugin_ref = abs(plugin_n - ref_n)
        err_imu_ref = abs(imu_n - ref_n)
        err_ana_ref = abs(expected_n - ref_n)
        ok_case = (
            step1_ok
            and step2_ok
            and err_plugin_ref < 1e-4
            and err_imu_ref < 1e-4
            and err_ana_ref < 1e-4
        )
        all_pass = all_pass and ok_case
        print(
            f"  [{'PASS' if ok_case else 'FAIL'}] [T15d] delay={delay*1e3:.0f}ms tau={tau*1e3:.0f}ms: "
            f"plugin={plugin_n:.5f}N, imu={imu_n:.5f}N, ref={ref_n:.5f}N, ana={expected_n:.5f}N"
        )
        recs.append({
            "delay_s": delay,
            "tau_s": tau,
            "step": n_step,
            "plugin_N": plugin_n,
            "imu_N": imu_n,
            "ref_N": ref_n,
            "analytical_N": expected_n,
            "max_err_N": max(err_plugin_ref, err_imu_ref, err_ana_ref),
            "acquisition_attempts": int(res.get("acquisition_attempts", 1)),
            "failed_partitions": list(res.get("failed_partitions", [])),
            "pass": ok_case,
        })
    return {"pass": all_pass, "cases": recs, **_summarize_acquisition(acq_runs)}


def run_t15_robustness() -> Dict[str, Any]:
    """T15: Input robustness, subscription failure handling, SDF defaults parity & dynamic reference."""
    print("\n=== [T15] Robustness, Subscription Errors, SDF Defaults & Dynamic Reference ===")
    t15a = _run_t15a_nonfinite_inputs()
    t15b = _run_t15b_subscription_errors()
    t15c = _run_t15c_defaults_parity()
    t15d = _run_t15d_dynamic_reference()
    all_pass = bool(t15a["pass"] and t15b["pass"] and t15c["pass"] and t15d["pass"])
    combined_attempts: Dict[str, int] = {}
    combined_retried: List[Dict[str, Any]] = []
    combined_failed_parts: List[str] = []
    for sub in (t15a, t15b, t15c, t15d):
        combined_attempts.update(sub.get("acquisition_attempts", {}))
        combined_retried.extend(sub.get("retried_cases", []))
        combined_failed_parts.extend(sub.get("failed_partitions", []))
    return {
        "suite": "t15_robustness",
        "pass": all_pass,
        "t15a_nonfinite_inputs": t15a,
        "t15b_subscription_errors": t15b,
        "t15c_defaults_parity": t15c,
        "t15d_dynamic_reference": t15d,
        "acquisition_attempts": combined_attempts,
        "max_acquisition_attempts": max(combined_attempts.values(), default=1),
        "retried_cases": combined_retried,
        "failed_partitions": combined_failed_parts,
    }


SUITE_MAP = {
    "p0": run_p0,
    "t1": run_t1,
    "t2": run_t2,
    "t3": run_t3,
    "t4": run_t4,
    "t5": run_t5,
    "t6": run_t6,
    "t7": run_t7,
    "t8": run_t8,
    "t9_swirl": run_t9_swirl,
    "t9_full": run_t9_full,
    "t10": run_t10,
    "t10_sync": run_t10_sync,
    "t11": run_t11,
    "t12": run_t12,
    "t13": run_t13,
    "t14": run_t14,
    "t15_robustness": run_t15_robustness,
    "ci_smoke": run_ci_smoke,
}

P3_SUITES = ["t8", "t9_full", "t10", "t10_sync", "t11", "t12", "t13"]
P5_SUITES = ["t14", "t15_robustness"]
ALL_SUITES = [k for k in SUITE_MAP if k != "ci_smoke"]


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


def main() -> int:
    parser = argparse.ArgumentParser(description="0g Gazebo virtual wind-tunnel test bench")
    parser.add_argument(
        "--mode",
        choices=list(SUITE_MAP.keys()) + ["p3", "p5", "all"],
        default="p0",
        help="Test suite(s) to run",
    )
    parser.add_argument("--json-out", type=Path, default=None, help="Optional JSON report path")
    args = parser.parse_args()

    if args.mode == "all":
        modes = list(ALL_SUITES)
    elif args.mode == "p3":
        modes = list(P3_SUITES)
    elif args.mode == "p5":
        modes = list(P5_SUITES)
    else:
        modes = [args.mode]

    needs_propwash = any(m != "p0" for m in modes)
    if needs_propwash:
        try:
            _check_propwash_plugin_built()
        except FileNotFoundError as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return 2

    t0 = time.monotonic()
    summary: Dict[str, Any] = {"mode": args.mode, "gz_bin": GZ_BIN, "suites": {}, "overall_pass": True}
    for m in modes:
        res = SUITE_MAP[m]()
        summary["suites"][m] = res
        summary["overall_pass"] = summary["overall_pass"] and bool(res["pass"])

    summary["wall_time_s"] = round(time.monotonic() - t0, 2)
    suite_max_attempts = [
        int(s.get("max_acquisition_attempts", 1))
        for s in summary["suites"].values()
        if isinstance(s, dict) and "max_acquisition_attempts" in s
    ]
    suite_retried: List[Dict[str, Any]] = []
    suite_failed_parts: List[str] = []
    for s_name, s_val in summary["suites"].items():
        if not isinstance(s_val, dict):
            continue
        for rc in s_val.get("retried_cases", []):
            suite_retried.append({"suite": s_name, **rc})
        suite_failed_parts.extend(s_val.get("failed_partitions", []))
    summary["acquisition_summary"] = {
        "max_acquisition_attempts": max(suite_max_attempts, default=1),
        "retried_cases": suite_retried,
        "failed_partitions": suite_failed_parts,
    }
    print(f"\n=== Wind-Tunnel Summary: {'PASS' if summary['overall_pass'] else 'FAIL'} ({summary['wall_time_s']} s) ===")

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(summary, indent=2, default=_json_default), encoding="utf-8")
        print(f"Wrote JSON report to {args.json_out}")

    return 0 if summary["overall_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
