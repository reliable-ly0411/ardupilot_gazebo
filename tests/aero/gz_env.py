#!/usr/bin/env python3
"""Shared portable Gazebo, SDF validation, plugin, and ArduPlane discovery.

Used by both the wind-tunnel bench (`wt_bench.py`) and the SITL runner
(`run_sitl_abc.py`) so prechecks, `scripts/check_sdf.sh`, and runtime
`gz sim` processes always resolve the exact same Gazebo binary and plugin
search path with zero hardcoded personal paths.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
CHECK_SDF_SH = REPO_ROOT / "scripts" / "check_sdf.sh"

DEFAULT_PROPWASH_PLUGIN = "libAdvancedLiftDragPropwashPlugin.so"
DEFAULT_ARDUPILOT_PLUGIN = "libArduPilotPlugin.so"


def resolve_gz_bin(base_env: Optional[Dict[str, str]] = None) -> str:
    """Resolve Gazebo CLI portably: GZ_BIN -> gz-jetty -> gz.

    Raises RuntimeError if no Gazebo executable can be found.
    """
    env = base_env if base_env is not None else os.environ
    search_path = env.get("PATH", "")

    gz_env_val = env.get("GZ_BIN", "").strip()
    if gz_env_val:
        cand_path = Path(gz_env_val)
        if cand_path.is_file() and os.access(cand_path, os.X_OK):
            return str(cand_path)
        found = shutil.which(gz_env_val, path=search_path)
        if found:
            return found
        raise RuntimeError(
            f"GZ_BIN={gz_env_val!r} does not point to an executable file."
        )

    for cand in ("gz-jetty", "gz"):
        found = shutil.which(cand, path=search_path)
        if found:
            return found

    raise RuntimeError(
        "Gazebo CLI not found (checked GZ_BIN, 'gz-jetty', and 'gz' in PATH). "
        "Set GZ_BIN or add your Gazebo bin directory to PATH."
    )


def resolve_sdf_check_env(
    gz_bin: Optional[str] = None,
    base_env: Optional[Dict[str, str]] = None,
    extra_resource_dirs: Optional[Sequence[Path]] = None,
    shim_dir: Optional[Path] = None,
) -> Dict[str, str]:
    """Build environment so `scripts/check_sdf.sh` runs the same Gazebo binary.

    - Preserves `GZ_CONFIG_PATH` and `CONDA_PREFIX` if present.
    - If `gz_bin` is named `gz`, prepends `Path(gz_bin).parent` to `PATH`.
    - If `gz_bin` is a wrapper (e.g. `gz-jetty`) and `shim_dir` is provided,
      creates a `gz` symlink in `shim_dir` pointing to `gz_bin` and prepends
      `shim_dir` to `PATH` so `check_sdf.sh`'s `gz sdf --check` executes the
      exact same Gazebo installation.
    """
    env = dict(base_env) if base_env is not None else os.environ.copy()
    resolved_gz = gz_bin if gz_bin is not None else resolve_gz_bin(env)
    gz_path = Path(resolved_gz)

    path_parts = [p for p in env.get("PATH", "").split(os.pathsep) if p]
    if gz_path.name == "gz":
        bin_dir = str(gz_path.parent)
        if bin_dir and (not path_parts or path_parts[0] != bin_dir):
            path_parts = [bin_dir] + [p for p in path_parts if p != bin_dir]
    elif shim_dir is not None:
        shim_dir.mkdir(parents=True, exist_ok=True)
        link_path = shim_dir / "gz"
        if link_path.exists() or link_path.is_symlink():
            link_path.unlink()
        link_path.symlink_to(gz_path.resolve())
        sdir = str(shim_dir)
        path_parts = [sdir] + [p for p in path_parts if p != sdir]
    else:
        bin_dir = str(gz_path.parent)
        if bin_dir and bin_dir not in path_parts:
            path_parts = [bin_dir] + path_parts

    env["PATH"] = os.pathsep.join(path_parts)

    if extra_resource_dirs:
        res_prefix = os.pathsep.join(str(p) for p in extra_resource_dirs)
        for key in ("SDF_PATH", "GZ_SIM_RESOURCE_PATH"):
            existing = env.get(key, "").strip()
            env[key] = f"{res_prefix}{os.pathsep}{existing}" if existing else res_prefix

    return env


def run_check_sdf(
    sdf_path: Path,
    gz_bin: Optional[str] = None,
    base_env: Optional[Dict[str, str]] = None,
    extra_resource_dirs: Optional[Sequence[Path]] = None,
    timeout_s: float = 20.0,
) -> None:
    """Validate an SDF file via `scripts/check_sdf.sh` using the resolved Gazebo."""
    resolved_gz = gz_bin if gz_bin is not None else resolve_gz_bin(base_env)
    needs_shim = Path(resolved_gz).name != "gz"

    if needs_shim:
        with tempfile.TemporaryDirectory(prefix="ap_gz_shim_") as td:
            env = resolve_sdf_check_env(
                gz_bin=resolved_gz,
                base_env=base_env,
                extra_resource_dirs=extra_resource_dirs,
                shim_dir=Path(td),
            )
            res = subprocess.run(
                [str(CHECK_SDF_SH), str(sdf_path)],
                env=env,
                capture_output=True,
                text=True,
                timeout=timeout_s,
            )
    else:
        env = resolve_sdf_check_env(
            gz_bin=resolved_gz,
            base_env=base_env,
            extra_resource_dirs=extra_resource_dirs,
        )
        res = subprocess.run(
            [str(CHECK_SDF_SH), str(sdf_path)],
            env=env,
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )

    if res.returncode != 0:
        raise RuntimeError(
            f"check_sdf.sh failed for {sdf_path} (gz_bin={resolved_gz}):\n"
            f"STDOUT: {res.stdout}\nSTDERR: {res.stderr}"
        )


def _plugin_search_dirs(env: Dict[str, str]) -> List[Path]:
    """Compute ordered, deduplicated plugin search directories.

    Search rules:
      1. If `ARDUPILOT_GAZEBO_BUILD_DIR` is set, prepend it.
      2. If `GZ_SIM_SYSTEM_PLUGIN_PATH` is explicitly set (non-empty), search
         ONLY `[ARDUPILOT_GAZEBO_BUILD_DIR (if set)] + GZ_SIM_SYSTEM_PLUGIN_PATH`.
      3. Otherwise (unset/empty `GZ_SIM_SYSTEM_PLUGIN_PATH`), default to
         `[ARDUPILOT_GAZEBO_BUILD_DIR (if set), REPO_ROOT / "build"]`.
    """
    dirs: List[Path] = []
    seen: set[str] = set()

    def _add(raw: str) -> None:
        s = raw.strip()
        if not s:
            return
        if s not in seen:
            seen.add(s)
            dirs.append(Path(s))

    build_override = env.get("ARDUPILOT_GAZEBO_BUILD_DIR", "").strip()
    if build_override:
        _add(build_override)

    explicit_pp = env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").strip()
    if explicit_pp:
        for entry in explicit_pp.split(os.pathsep):
            _add(entry)
    else:
        _add(str(REPO_ROOT / "build"))

    return dirs


def resolve_plugin_env(
    plugin_filename: str = DEFAULT_PROPWASH_PLUGIN,
    base_env: Optional[Dict[str, str]] = None,
    required: bool = True,
) -> Tuple[Optional[Path], Dict[str, str]]:
    """Unified precheck and runtime `GZ_SIM_SYSTEM_PLUGIN_PATH` resolution.

    Guarantees both precheck and `gz sim` search the exact same directory list
    in the exact same order.
    """
    env = dict(base_env) if base_env is not None else os.environ.copy()
    search_dirs = _plugin_search_dirs(env)
    effective_pp = os.pathsep.join(str(d) for d in search_dirs)
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = effective_pp

    found_path: Optional[Path] = None
    for d in search_dirs:
        cand = d / plugin_filename
        if cand.is_file():
            found_path = cand
            break

    if found_path is None and required:
        searched_str = ", ".join(str(d) for d in search_dirs) or "<empty>"
        raise FileNotFoundError(
            f"Required Gazebo plugin '{plugin_filename}' not found in searched "
            f"directories: [{searched_str}]. "
            f"Build the plugin or set GZ_SIM_SYSTEM_PLUGIN_PATH / "
            f"ARDUPILOT_GAZEBO_BUILD_DIR to the directory containing {plugin_filename}."
        )

    return found_path, env


def resolve_arduplane_bin(base_env: Optional[Dict[str, str]] = None) -> Path:
    """Resolve ArduPlane SITL binary portably.

    Order:
      1. `ARDUPLANE_BIN` env var
      2. `$ARDUPILOT_HOME/build/sitl/bin/arduplane` (if `ARDUPILOT_HOME` set)
      3. `<repo_parent>/ardupilot/build/sitl/bin/arduplane`
      4. `shutil.which("arduplane")`
    """
    env = base_env if base_env is not None else os.environ
    env_bin = env.get("ARDUPLANE_BIN", "").strip()
    if env_bin:
        return Path(env_bin)

    ap_home = env.get("ARDUPILOT_HOME", "").strip()
    if ap_home:
        cand = Path(ap_home) / "build" / "sitl" / "bin" / "arduplane"
        if cand.is_file():
            return cand

    sibling = REPO_ROOT.parent / "ardupilot" / "build" / "sitl" / "bin" / "arduplane"
    if sibling.is_file():
        return sibling

    which_ap = shutil.which("arduplane", path=env.get("PATH", ""))
    if which_ap:
        return Path(which_ap)

    # Return expected sibling path so caller's error message is informative
    if ap_home:
        return Path(ap_home) / "build" / "sitl" / "bin" / "arduplane"
    return sibling
