#!/usr/bin/env python3
"""Unit tests for `tests/aero/aero_reference.py` (Review §2 & §3).

Covers:
  1. Frame-general `R_frd_from_link` for angular velocity and inertia tensor:
     Zephyr `-Y` forward vs identical configuration rotated to `+X` forward at
     `V = 16 m/s`, `omega_body_x = 1.0 rad/s` -> exact FRD roll/pitch/yaw moment
     delta `(-1.8136461423231, 0.0, -0.192656) N*m` (tol 1e-9), plus non-trivial
     attitude rotation invariance and inertia tensor transformation.
  2. Recursive `<include>` resolution in `load_composite_inertial_from_sdf`:
     resolves `models/zephyr_advanced_with_ardupilot/model.sdf` (`model://zephyr`
     + `launch_skid`) -> total mass `1.901 kg` (tol 1e-6), composite FRD CG
     `x = +0.06770 m` (tol 1e-4), transformed FRD inertia diagonal, and raises
     `FileNotFoundError` on an unresolvable `<include>` URI.
  3. Full-envelope small-`M` reverse-flow continuity (`M in {3, 5, 15}` across
     `V_air = (-10, 0, +-1e-8)`): matches C++ `FixedWingAero.cc` (`|dFz| < 1e-9`,
     `|dMy| < 1e-7`) for both `compute_aero` and `_wing_static_wrench`.
"""

from __future__ import annotations

import copy
import json
import math
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

import aero_reference as ar  # noqa: E402
import run_wind_tunnel as wt_runner  # noqa: E402
import wt_bench  # noqa: E402

ADV_PLANE_SDF = REPO_ROOT / "models" / "advanced_plane_with_ardupilot" / "model.sdf"
GLIDER_SDF = REPO_ROOT / "models" / "glider_advanced_with_ardupilot" / "model.sdf"
ZEPHYR_SDF = REPO_ROOT / "models" / "zephyr_advanced_with_ardupilot" / "model.sdf"


class TestAeroReference(unittest.TestCase):
    def test_1_frame_general_roll_damping_and_inertia(self) -> None:
        """Zephyr (-Y forward) and +X-rotated twin produce identical FRD roll damping."""
        p_zephyr = ar.load_aero_params_from_sdf(ZEPHYR_SDF)

        rot_z90 = np.array(
            [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], dtype=float
        )
        p_x_fwd = copy.deepcopy(p_zephyr)
        for attr in ("cp", "forward", "upward"):
            setattr(p_x_fwd, attr, rot_z90 @ getattr(p_x_fwd, attr))
        for prop in p_x_fwd.propellers:
            for attr in ("axis", "position", "immersed_cp"):
                val = getattr(prop, attr)
                if val is not None:
                    setattr(prop, attr, rot_z90 @ val)

        def roll_delta(params: ar.AeroParams, quat_wxyz: np.ndarray) -> np.ndarray:
            R_w_l = ar.rot_matrix_from_quat(quat_wxyz)
            fwd_w = R_w_l @ params.forward
            inertial = ar.InertialParams(1.0, params.cp, np.eye(3), np.eye(3))

            def torque(rate: float) -> np.ndarray:
                st = ar.AeroState(
                    pose_quat_wxyz=quat_wxyz,
                    wind_world=-16.0 * fwd_w,
                    world_ang_vel=rate * fwd_w,
                )
                return ar.compute_aero(params, inertial, st).torque_cg_frd

            return torque(1.0) - torque(0.0)

        expected = np.array([-1.8136461423231, 0.0, -0.192656], dtype=float)
        q_ident = np.array([1.0, 0.0, 0.0, 0.0], dtype=float)
        q_tilted = ar.quat_from_rpy(0.35, -0.22, 1.17)

        for q in (q_ident, q_tilted):
            d_zeph = roll_delta(p_zephyr, q)
            d_xfwd = roll_delta(p_x_fwd, q)
            np.testing.assert_allclose(d_zeph, expected, atol=1e-9, rtol=0.0)
            np.testing.assert_allclose(d_xfwd, expected, atol=1e-9, rtol=0.0)

        # Verify FRD inertia tensor uses R_frd_from_link (not fixed diag(1,-1,-1)).
        # In Zephyr link frame: bx=(0,-1,0), by=(-1,0,0), bz=(0,0,-1), so
        # I_xx_frd == I_yy_link (roll about -Y) and I_yy_frd == I_xx_link (pitch about -X).
        iner = ar.load_composite_inertial_from_sdf(ZEPHYR_SDF)
        R_frd = ar.frd_rotation_from_link(p_zephyr.forward, p_zephyr.upward)
        np.testing.assert_allclose(
            iner.inertia_frd, R_frd @ iner.inertia_flu @ R_frd.T, atol=1e-12
        )
        self.assertAlmostEqual(
            float(iner.inertia_frd[0, 0]), float(iner.inertia_flu[1, 1]), places=12
        )
        self.assertAlmostEqual(
            float(iner.inertia_frd[1, 1]), float(iner.inertia_flu[0, 0]), places=12
        )
        # Wing has larger inertia about link Y (roll axis, ~0.39) than link X (pitch axis)
        self.assertGreater(float(iner.inertia_frd[0, 0]), float(iner.inertia_frd[1, 1]))

    def test_2_recursive_include_composite_inertial(self) -> None:
        """load_composite_inertial_from_sdf resolves model://zephyr + launch_skid and fails loudly on bad URIs."""
        iner = ar.load_composite_inertial_from_sdf(ZEPHYR_SDF)
        self.assertAlmostEqual(iner.mass, 1.901, delta=1e-6)
        self.assertIsNotNone(iner.cg_frd)
        assert iner.cg_frd is not None
        self.assertAlmostEqual(float(iner.cg_frd[0]), 0.06770, delta=1e-4)
        self.assertAlmostEqual(float(iner.cg_frd[1]), 0.0, delta=1e-6)
        # Verify explicit forward/upward override matches auto-detected plugin basis
        iner_explicit = ar.load_composite_inertial_from_sdf(
            ZEPHYR_SDF, forward=[0.0, -1.0, 0.0], upward=[0.0, 0.0, 1.0]
        )
        np.testing.assert_allclose(iner.cg_frd, iner_explicit.cg_frd, atol=1e-12)
        np.testing.assert_allclose(iner.inertia_frd, iner_explicit.inertia_frd, atol=1e-12)

        # Unresolvable <include> URI must raise FileNotFoundError naming the URI
        bad_uri = "model://nonexistent_test_aircraft_xyz"
        bad_sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="broken_wrapper">
    <include>
      <uri>{bad_uri}</uri>
    </include>
    <link name="dummy">
      <inertial>
        <mass>0.001</mass>
        <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz></inertia>
      </inertial>
    </link>
  </model>
</sdf>
"""
        with self.assertRaises(FileNotFoundError) as ctx:
            ar.load_composite_inertial_from_sdf(bad_sdf)
        self.assertIn(bad_uri, str(ctx.exception))

        # All shipped fixed-wing models satisfy the explicit inertial scope cleanly.
        for label, model_sdf, expected_mass in [
            ("advanced_plane_with_ardupilot", ADV_PLANE_SDF, 1.005),
            ("glider_advanced_with_ardupilot", GLIDER_SDF, 1.500),
            ("zephyr_advanced_with_ardupilot", ZEPHYR_SDF, 1.901),
        ]:
            with self.subTest(model=label):
                m_iner = ar.load_composite_inertial_from_sdf(model_sdf)
                self.assertAlmostEqual(m_iner.mass, expected_mass, delta=1e-3)
                self.assertTrue(np.all(np.isfinite(m_iner.inertia_frd)))
                self.assertTrue(np.all(np.diag(m_iner.inertia_frd) > 0.0))

    def test_3_full_envelope_small_m_reverse_flow_continuity(self) -> None:
        """full_envelope_mode=True at M in {3, 5, 15} is C0-continuous across V_air=(-10, 0, +-1e-8)."""
        p_base = ar.load_aero_params_from_sdf(ZEPHYR_SDF)
        R_frd = ar.frd_rotation_from_link(p_base.forward, p_base.upward)
        body_x, body_y, body_z = R_frd[0], R_frd[1], R_frd[2]
        span = float(np.sqrt(p_base.area * p_base.AR))
        mac = p_base.mac
        eps = 1.0e-8

        for m_val in (3.0, 5.0, 15.0):
            params = copy.deepcopy(p_base)
            params.full_envelope_mode = True
            params.M = m_val
            inertial = ar.InertialParams(1.0, params.cp, np.eye(3), np.eye(3))

            # V_air_frd = (-10, 0, +-eps) -> v_air_world = R_frd.T @ v_air_frd -> wind_world = -v_air_world
            v_pos_world = R_frd.T @ np.array([-10.0, 0.0, +eps], dtype=float)
            v_neg_world = R_frd.T @ np.array([-10.0, 0.0, -eps], dtype=float)

            res_pos = ar.compute_aero(
                params, inertial, ar.AeroState(wind_world=-v_pos_world), enable_extensions=True
            )
            res_neg = ar.compute_aero(
                params, inertial, ar.AeroState(wind_world=-v_neg_world), enable_extensions=True
            )
            dfz = abs(float(res_pos.force_frd[2] - res_neg.force_frd[2]))
            dmy = abs(float(res_pos.torque_cg_frd[1] - res_neg.torque_cg_frd[1]))
            self.assertLess(
                dfz, 1e-9, f"compute_aero M={m_val}: |dFz|={dfz:.3e} >= 1e-9"
            )
            self.assertLess(
                dmy, 1e-7, f"compute_aero M={m_val}: |dMy|={dmy:.3e} >= 1e-7"
            )

            # Also verify _wing_static_wrench uses identical alpha_linear formulation
            fw_pos, tw_pos = ar._wing_static_wrench(
                v_pos_world, params, span, mac, body_x, body_y, body_z
            )
            fw_neg, tw_neg = ar._wing_static_wrench(
                v_neg_world, params, span, mac, body_x, body_y, body_z
            )
            dfz_w = abs(float((R_frd @ (fw_pos - fw_neg))[2]))
            dmy_w = abs(float((R_frd @ (tw_pos - tw_neg))[1]))
            self.assertLess(
                dfz_w, 1e-9, f"_wing_static_wrench M={m_val}: |dFz|={dfz_w:.3e} >= 1e-9"
            )
            self.assertLess(
                dmy_w, 1e-7, f"_wing_static_wrench M={m_val}: |dMy|={dmy_w:.3e} >= 1e-7"
            )

    def test_4_sdf_defaults_and_single_prop_autobinding(self) -> None:
        """All 6 SDF default & single-propeller auto-binding cases match Sdf.cc 1:1."""
        zephyr_root = ET.parse(str(ZEPHYR_SDF)).getroot()
        base_plugin = None
        for p in zephyr_root.iter("plugin"):
            if "AdvancedLiftDrag" in p.attrib.get("filename", ""):
                base_plugin = p
                break
        self.assertIsNotNone(base_plugin)
        assert base_plugin is not None

        def _set_or_add(parent: ET.Element, tag: str, text: str) -> ET.Element:
            el = parent.find(tag)
            if el is None:
                el = ET.SubElement(parent, tag)
            el.text = text
            return el

        def _eval_case(case: str) -> tuple[ar.AeroParams, ar.AeroResult, dict]:
            plugin = copy.deepcopy(base_plugin)
            prop = plugin.find("propeller")
            assert prop is not None
            _set_or_add(prop, "mode", "external_thrust")
            cmd_el = prop.find("cmd_topic")
            if cmd_el is not None:
                cmd_el.tag = "thrust_topic"
            _set_or_add(prop, "downstream_distance", "0.12")
            left = plugin.find("control_surface")
            assert left is not None
            _set_or_add(left, "propwash_factor", "1")
            if case != "implicit_single":
                _set_or_add(left, "propeller", prop.findtext("name") or "")
            if case == "inherit_distance":
                _set_or_add(left, "downstream_distance", "-1")
            if case in ("axis", "propeller_diameter", "max_thrust"):
                el = prop.find(case)
                if el is not None:
                    prop.remove(el)
            cmd_n = 26.0 if case == "max_thrust" else 6.0

            root = ET.fromstring("<sdf><model/></sdf>")
            model_el = root.find("model")
            assert model_el is not None
            model_el.append(plugin)
            params = ar.load_aero_params_from_sdf(root)
            inertial = ar.InertialParams(1.0, params.cp, np.eye(3), np.eye(3))
            pname = prop.findtext("name") or ""
            lname = left.findtext("name") or ""
            st = ar.AeroState(
                wind_world=-8.0 * params.forward,
                joint_positions={lname: 0.2},
                prop_thrusts={pname: cmd_n},
            )
            res = ar.compute_aero(params, inertial, st)
            return params, res, res.prop_diagnostics[pname]

        p_exp, r_exp, d_exp = _eval_case("explicit")
        my_exp = float(r_exp.ctrl_slip_torque_frd[1])
        self.assertGreater(my_exp, 2.0)

        for case in ("implicit_single", "axis", "inherit_distance"):
            with self.subTest(case=case):
                p_c, r_c, d_c = _eval_case(case)
                self.assertAlmostEqual(
                    float(r_c.ctrl_slip_torque_frd[1]), my_exp, places=12
                )
                self.assertAlmostEqual(d_c["dV_s"], d_exp["dV_s"], places=12)
                if case == "implicit_single":
                    self.assertEqual(p_c.control_surfaces[0].propeller_index, 0)
                    self.assertEqual(p_c.control_surfaces[0].propeller, p_c.propellers[0].name)
                if case == "axis":
                    np.testing.assert_allclose(p_c.propellers[0].axis, p_c.forward, atol=1e-12)

        with self.subTest(case="propeller_diameter"):
            p_d, r_d, d_d = _eval_case("propeller_diameter")
            self.assertEqual(p_d.propellers[0].propeller_diameter, 0.0)
            self.assertEqual(p_d.propellers[0].radius, 0.0)
            self.assertEqual(p_d.propellers[0].propulsion_config.prop_radius, 0.0)
            self.assertEqual(d_d["dV_s"], 0.0)
            self.assertEqual(float(r_d.ctrl_slip_torque_frd[1]), 0.0)

        with self.subTest(case="max_thrust"):
            p_m, r_m, d_m = _eval_case("max_thrust")
            self.assertEqual(p_m.propellers[0].max_thrust, 1e6)
            self.assertEqual(p_m.propellers[0].propulsion_config.max_thrust, 0.0)
            self.assertAlmostEqual(d_m["thrust_eff"], 26.0, places=12)
            # Must not clamp at 20 N: slipstream torque at 26 N is substantially larger than at 6 N
            self.assertGreater(float(r_m.ctrl_slip_torque_frd[1]), 9.5)

        # Verify minimal propeller defaults match Sdf.cc
        minimal_sdf = """<sdf version="1.9"><model name="m">
          <plugin name="a" filename="AdvancedLiftDragPropwashPlugin">
            <link_name>base_link</link_name>
            <forward>0 -1 0</forward>
            <upward>0 0 1</upward>
            <propeller><mode>builtin</mode></propeller>
          </plugin>
        </model></sdf>"""
        p_min = ar.load_aero_params_from_sdf(minimal_sdf)
        prop0 = p_min.propellers[0]
        self.assertEqual(prop0.name, "prop_0")
        self.assertEqual(prop0.min_thrust, 0.0)
        self.assertEqual(prop0.max_thrust, 1e6)
        self.assertEqual(prop0.propulsion_config.max_thrust, 0.0)
        self.assertEqual(prop0.propeller_diameter, 0.0)
        self.assertEqual(prop0.propulsion_config.prop_radius, 0.0)
        self.assertEqual(prop0.downstream_distance, 0.0)
        self.assertEqual(prop0.wake_efficiency, 1.0)
        self.assertIsNone(prop0.immersed_cp)
        self.assertEqual(prop0.turning_direction, "ccw")
        self.assertEqual(prop0.dir_sign, 1.0)
        np.testing.assert_allclose(prop0.axis, [0.0, -1.0, 0.0], atol=1e-12)

        # Negative tests: ambiguous multi-propeller, zero-propeller, unknown prop, duplicate prop
        ambiguous_sdf = """<sdf version="1.9"><model name="m">
          <plugin name="a" filename="AdvancedLiftDragPropwashPlugin">
            <link_name>base_link</link_name>
            <propeller><name>p1</name></propeller>
            <propeller><name>p2</name></propeller>
            <control_surface><name>s0</name><propwash_factor>0.5</propwash_factor></control_surface>
          </plugin>
        </model></sdf>"""
        with self.assertRaises(ValueError):
            ar.load_aero_params_from_sdf(ambiguous_sdf)

        no_prop_sdf = """<sdf version="1.9"><model name="m">
          <plugin name="a" filename="AdvancedLiftDragPropwashPlugin">
            <link_name>base_link</link_name>
            <control_surface><name>s0</name><propwash_factor>0.5</propwash_factor></control_surface>
          </plugin>
        </model></sdf>"""
        with self.assertRaises(ValueError):
            ar.load_aero_params_from_sdf(no_prop_sdf)

        unknown_prop_sdf = """<sdf version="1.9"><model name="m">
          <plugin name="a" filename="AdvancedLiftDragPropwashPlugin">
            <link_name>base_link</link_name>
            <propeller><name>p1</name></propeller>
            <control_surface>
              <name>s0</name><propeller>missing</propeller><propwash_factor>0.5</propwash_factor>
            </control_surface>
          </plugin>
        </model></sdf>"""
        with self.assertRaises(ValueError):
            ar.load_aero_params_from_sdf(unknown_prop_sdf)

        dup_prop_sdf = """<sdf version="1.9"><model name="m">
          <plugin name="a" filename="AdvancedLiftDragPropwashPlugin">
            <link_name>base_link</link_name>
            <propeller><name>p1</name></propeller>
            <propeller><name>p1</name></propeller>
          </plugin>
        </model></sdf>"""
        with self.assertRaises(ValueError):
            ar.load_aero_params_from_sdf(dup_prop_sdf)

    def test_5_equivalent_sdf_frames_and_composite_inertial(self) -> None:
        """Equivalent SDFs (explicit, relative frame, translated/rotated target link) agree."""
        inertia_xml = (
            "<inertial><mass>1</mass>"
            "<inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>"
        )
        cases = [
            ("explicit", "", "<pose>1 0 0 0 0 0</pose>"),
            ("relative", "", '<pose relative_to="station">0 0 0 0 0 0</pose>'),
            ("translated_link", "<pose>2 0 0 0 0 0</pose>", "<pose>3 0 0 0 0 0</pose>"),
            (
                "rotated_and_translated_link",
                '<pose degrees="true">2 0 0 0 0 90</pose>',
                '<pose degrees="true">2 1 0 0 0 90</pose>',
            ),
            (
                "multi_hop_frame",
                "",
                '<pose relative_to="station_child">0 0 0 0 0 0</pose>',
            ),
        ]
        for case, pose0, pose1 in cases:
            with self.subTest(case=case):
                sdf_str = (
                    '<sdf version="1.9"><model name="pair">'
                    '<frame name="station"><pose>1 0 0 0 0 0</pose></frame>'
                    '<frame name="station_child" attached_to="station">'
                    "<pose>0 0 0 0 0 0</pose></frame>"
                    f'<link name="part0">{pose0}{inertia_xml}</link>'
                    f'<link name="part1">{pose1}{inertia_xml}</link>'
                    '<joint name="fix" type="fixed"><parent>part0</parent><child>part1</child></joint>'
                    '<plugin name="a" filename="AdvancedLiftDragPropwashPlugin">'
                    "<link_name>part0</link_name></plugin>"
                    "</model></sdf>"
                )
                ref = ar.load_composite_inertial_from_sdf(sdf_str)
                self.assertAlmostEqual(ref.mass, 2.0, places=12)
                np.testing.assert_allclose(ref.cg_flu, [0.5, 0.0, 0.0], atol=1e-12)
                np.testing.assert_allclose(np.diag(ref.inertia_flu), [2.0, 2.5, 2.5], atol=1e-12)
                np.testing.assert_allclose(np.diag(ref.inertia_frd), [2.0, 2.5, 2.5], atol=1e-12)

        # Negative tests: unsupported/unknown/cyclic relative_to must raise ValueError
        for bad_label, bad_xml in [
            (
                "unknown_frame",
                '<sdf version="1.9"><model name="m">'
                f'<link name="part0">{inertia_xml}</link>'
                f'<link name="part1"><pose relative_to="unknown_frame">0 0 0 0 0 0</pose>{inertia_xml}</link>'
                "</model></sdf>",
            ),
            (
                "world_frame",
                '<sdf version="1.9"><model name="m">'
                f'<link name="part0"><pose relative_to="__world__">1 0 0 0 0 0</pose>{inertia_xml}</link>'
                "</model></sdf>",
            ),
            (
                "cyclic_frame",
                '<sdf version="1.9"><model name="m">'
                '<frame name="fa"><pose relative_to="fb">0 0 0 0 0 0</pose></frame>'
                '<frame name="fb"><pose relative_to="fa">0 0 0 0 0 0</pose></frame>'
                f'<link name="part0"><pose relative_to="fa">0 0 0 0 0 0</pose>{inertia_xml}</link>'
                "</model></sdf>",
            ),
            (
                "inertial_unknown_frame",
                '<sdf version="1.9"><model name="m">'
                '<link name="part0"><inertial>'
                '<pose relative_to="unknown_frame">0 0 0 0 0 0</pose>'
                "<mass>1</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia>"
                "</inertial></link></model></sdf>",
            ),
        ]:
            with self.subTest(bad=bad_label):
                with self.assertRaises(ValueError):
                    ar.load_composite_inertial_from_sdf(bad_xml)

    def test_6_dynamic_propulsion_step_response_and_static_guard(self) -> None:
        """Dynamic propulsion step-by-step response matches 8*(1-exp(-(t-delay)/tau)); static guard rejects dynamic configs."""
        dt = 0.001
        steps = 80
        for delay, tau in [(0.0, 0.0), (0.0, 0.04), (0.010, 0.04)]:
            with self.subTest(delay=delay, tau=tau):
                cfg = ar.PropulsionConfig(
                    max_thrust=10.0,
                    delay=delay,
                    time_constant_up=tau,
                    time_constant_down=tau,
                )
                st = ar.PropulsionState()
                out = ar.PropulsionOutput()
                for s in range(1, steps + 1):
                    out = ar.step_propulsion(
                        cfg=cfg,
                        state=st,
                        cmd_throttle=0.8,
                        has_new_cmd=(s == 1),
                        battery_voltage=12.6,
                        rho=1.2041,
                        v_disk_frd=np.zeros(3),
                        axis_frd=np.array([1.0, 0.0, 0.0]),
                        disk_pos_frd=np.zeros(3),
                        cp_frd=np.zeros(3),
                        sim_time_s=s * dt,
                        dt_s=dt,
                    )
                    if delay > 0.0 and s * dt <= delay + 1e-12:
                        self.assertEqual(out.effective_thrust, 0.0)

                expected = (
                    8.0 * (1.0 - math.exp(-max(0.0, steps * dt - delay) / tau))
                    if tau > 0.0
                    else 8.0
                )
                self.assertAlmostEqual(out.effective_thrust, expected, delta=1e-9)

        # Static single-step evaluator works for stateless configs and rejects every dynamic parameter.
        static_cfg = ar.PropulsionConfig(max_thrust=10.0)
        static_out = ar.eval_static_propulsion(
            static_cfg, 0.8, 12.6, 1.2041, np.zeros(3), np.array([1.0, 0.0, 0.0]),
            np.zeros(3), np.zeros(3),
        )
        self.assertAlmostEqual(static_out.effective_thrust, 8.0, places=12)

        for field_name, val in [
            ("delay", 0.01),
            ("time_constant_up", 0.04),
            ("time_constant_down", 0.04),
            ("slew_max", 5.0),
            ("cmd_timeout", 0.1),
            ("rotor_inertia", 1e-5),
        ]:
            with self.subTest(dynamic_param=field_name):
                dyn_cfg = ar.PropulsionConfig(max_thrust=10.0, **{field_name: val})
                self.assertTrue(ar.has_dynamic_propulsion(dyn_cfg))
                with self.assertRaises(ValueError):
                    ar.eval_static_propulsion(
                        dyn_cfg, 0.8, 12.6, 1.2041, np.zeros(3), np.array([1.0, 0.0, 0.0]),
                        np.zeros(3), np.zeros(3),
                    )

    def test_7_sdf_inertial_scope_and_frames_more(self) -> None:
        """All 4 frames_more cases: rotated_station passes; missing inertial/mass/inertia fail loudly."""
        unit = (
            "<inertial><mass>1</mass>"
            "<inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>"
        )

        def _make_pair(station_xml: str, aux_inertial_xml: str) -> str:
            return (
                '<sdf version="1.9"><model name="pair">'
                f'<link name="base">{unit}</link>{station_xml}'
                f'<link name="aux"><pose relative_to="station">1 0 0 0 0 0</pose>'
                f"{aux_inertial_xml}</link>"
                '<joint name="fixed" type="fixed"><parent>base</parent><child>aux</child></joint>'
                '<plugin name="a" filename="AdvancedLiftDragPropwashPlugin">'
                "<link_name>base</link_name></plugin>"
                "</model></sdf>"
            )

        # 1. rotated_station: station yaw=+90 deg places aux at (0, 1, 0) => CG=(0, 0.5, 0),
        #    I = diag(2 + 2*0.25, 2, 2 + 2*0.25) = diag(2.5, 2.0, 2.5) (matches native SDFormat).
        rot_sdf = _make_pair(
            '<frame name="station" attached_to="base">'
            '<pose degrees="true">0 0 0 0 0 90</pose></frame>',
            unit,
        )
        ref_rot = ar.load_composite_inertial_from_sdf(rot_sdf)
        self.assertAlmostEqual(ref_rot.mass, 2.0, places=12)
        np.testing.assert_allclose(ref_rot.cg_flu, [0.0, 0.5, 0.0], atol=1e-12)
        np.testing.assert_allclose(np.diag(ref_rot.inertia_flu), [2.5, 2.0, 2.5], atol=1e-12)
        np.testing.assert_allclose(np.diag(ref_rot.inertia_frd), [2.5, 2.0, 2.5], atol=1e-12)

        # 2-4. Implicit-default inertial cases + partial diagonal + auto="true" must raise ValueError
        #      explicitly naming link "aux" and the missing/unsupported field.
        invalid_cases = [
            ("no_inertial", "", "inertial"),
            ("mass_only", "<inertial><mass>1</mass></inertial>", "inertia"),
            ("default_mass", unit.replace("<mass>1</mass>", ""), "mass"),
            (
                "missing_iyy",
                "<inertial><mass>1</mass><inertia><ixx>1</ixx><izz>1</izz></inertia></inertial>",
                "iyy",
            ),
            (
                "auto_inertial",
                '<inertial auto="true"><mass>1</mass>'
                "<inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial>",
                "auto",
            ),
        ]
        for label, load_xml, expected_field in invalid_cases:
            with self.subTest(case=label):
                sdf_bad = _make_pair('<frame name="station"/>', load_xml)
                with self.assertRaises(ValueError) as ctx:
                    ar.load_composite_inertial_from_sdf(sdf_bad)
                msg = str(ctx.exception)
                self.assertIn("aux", msg)
                self.assertIn(expected_field, msg)

    def test_8_exact_step_lookup_and_acquisition_audit(self) -> None:
        """Exact-step status lookup rejects missing step 170 even when 169/171 exist, and never retries partial drops."""

        def _stream_for_steps(steps: list[int]) -> str:
            lines = []
            for s in steps:
                inner = json.dumps({"sim_step": s, "battery_voltage": 10.71})
                lines.append(json.dumps({"data": inner}))
            return "\n".join(lines) + "\n"

        # Exact hit returns the requested step record
        rec_170 = wt_bench.extract_status_record_for_step(
            _stream_for_steps([168, 169, 170]), 170, context="[test] "
        )
        self.assertEqual(rec_170["sim_step"], 170)

        # Missing step 170 with 1..169 present (reset_gap.py scenario) raises AcquisitionError
        # and is NOT classified as a retryable empty-stream error (msgs=169 > 0).
        with self.assertRaises(wt_bench.AcquisitionError) as ctx_drop:
            wt_bench.extract_status_record_for_step(
                _stream_for_steps(list(range(1, 170))), 170, context="[T10_sync/before_reset] "
            )
        self.assertIn("170", str(ctx_drop.exception))
        self.assertIn("msgs=169", str(ctx_drop.exception))
        self.assertFalse(wt_bench._is_empty_stream_acquisition_error(ctx_drop.exception))

        # Even if step 171 arrives after step 169, missing exact step 170 still raises AcquisitionError
        with self.assertRaises(wt_bench.AcquisitionError) as ctx_gap:
            wt_bench.extract_status_record_for_step(
                _stream_for_steps([168, 169, 171]), 170, context="[T10_sync/before_reset] "
            )
        self.assertFalse(wt_bench._is_empty_stream_acquisition_error(ctx_gap.exception))

        # Empty stream (msgs=0) IS classified as retryable cold-start empty-stream error
        with self.assertRaises(wt_bench.AcquisitionError) as ctx_empty:
            wt_bench.extract_status_record_for_step("", 170, context="[T10_sync/before_reset] ")
        self.assertTrue(wt_bench._is_empty_stream_acquisition_error(ctx_empty.exception))

        # Acquisition summary helper cleanly distinguishes 0-retry vs retried suites
        clean_sum = wt_runner._summarize_acquisition([("c1", 1, []), ("c2", 1, [])])
        self.assertEqual(clean_sum["max_acquisition_attempts"], 1)
        self.assertEqual(clean_sum["retried_cases"], [])
        self.assertEqual(clean_sum["failed_partitions"], [])

        retried_sum = wt_runner._summarize_acquisition([
            ("c1", 1, []),
            ("c2", 2, ["wt-part-bad"]),
        ])
        self.assertEqual(retried_sum["max_acquisition_attempts"], 2)
        self.assertEqual(len(retried_sum["retried_cases"]), 1)
        self.assertEqual(retried_sum["retried_cases"][0]["case"], "c2")
        self.assertEqual(retried_sum["failed_partitions"], ["wt-part-bad"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
