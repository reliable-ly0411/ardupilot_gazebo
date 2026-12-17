#!/usr/bin/env bash
set -euo pipefail

# Launch Gazebo (AdvancedLiftDrag runway world) + ArduPlane SITL + QGroundControl
#
# Options:
#   --headless   Run Gazebo server only (no GUI)
#   --no-qgc     Do not launch QGroundControl
#   --en-gz      Ignore GZ_GUI_CMD and use "${GZ_CMD} sim" for the GUI
#   --wipe       Wipe SITL EEPROM before starting
#
# Environment variables (all optional):
#   ARDUPILOT_HOME  ArduPilot source tree (default: ../ardupilot next to this repo)
#   ARDUPLANE_BIN   ArduPlane SITL binary (default: ${ARDUPILOT_HOME}/build/sitl/bin/arduplane)
#   GZ_CMD          Gazebo CLI with AdvancedLiftDrag support, e.g. Jetty (default: gz)
#   GZ_GUI_CMD      Alternative GUI launcher invoked as "${GZ_GUI_CMD} -r <world>"
#   QGC_BIN         QGroundControl executable or AppImage (default: QGroundControl in PATH)
#   QGC_LANG        LANG used for QGroundControl (default: zh_CN.UTF-8)
#   SITL_WORKDIR    SITL working directory (default: ~/.cache/ardupilot-sitl-advanced-plane)

AP_GZ="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
AP_ROOT="${ARDUPILOT_HOME:-$(cd "${AP_GZ}/.." && pwd)/ardupilot}"
ARDUPLANE_BIN="${ARDUPLANE_BIN:-${AP_ROOT}/build/sitl/bin/arduplane}"
PLANE_PARM="${AP_ROOT}/Tools/autotest/models/plane.parm"
ADV_PARM="${AP_GZ}/config/gazebo-advanced-plane.parm"
WORLD_SDF="${AP_GZ}/worlds/advanced_plane_runway.sdf"
GZ_CMD="${GZ_CMD:-gz}"
GZ_GUI_CMD="${GZ_GUI_CMD:-}"
QGC_BIN="${QGC_BIN:-$(command -v QGroundControl || true)}"
QGC_LANG="${QGC_LANG:-zh_CN.UTF-8}"
SITL_WORKDIR="${SITL_WORKDIR:-${HOME}/.cache/ardupilot-sitl-advanced-plane}"

HEADLESS=0
NO_QGC=0
EN_GZ=0
WIPE=0

for arg in "$@"; do
  case "$arg" in
    --headless) HEADLESS=1 ;;
    --no-qgc)   NO_QGC=1 ;;
    --en-gz)    EN_GZ=1 ;;
    --wipe)     WIPE=1 ;;
    *)
      echo "Unknown argument: $arg" >&2
      exit 1
      ;;
  esac
done

if [ ! -x "${ARDUPLANE_BIN}" ]; then
  echo "ERROR: ArduPlane SITL binary not found at ${ARDUPLANE_BIN}" >&2
  echo "Set ARDUPILOT_HOME or ARDUPLANE_BIN, or build it first:" >&2
  echo "  cd \"${AP_ROOT}\" && ./waf configure --board sitl && ./waf plane" >&2
  exit 1
fi

# Make the plugin and the models/worlds of this repository visible to Gazebo
export GZ_SIM_RESOURCE_PATH="${AP_GZ}/models:${AP_GZ}/worlds${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"
if [ -d "${AP_GZ}/build" ]; then
  export GZ_SIM_SYSTEM_PLUGIN_PATH="${AP_GZ}/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:${GZ_SIM_SYSTEM_PLUGIN_PATH}}"
fi

mkdir -p "${SITL_WORKDIR}"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]:-}"; do
    pkill -TERM -P "${pid}" 2>/dev/null || true
    kill -TERM "${pid}" 2>/dev/null || true
  done
  sleep 0.5
  for pid in "${PIDS[@]:-}"; do
    pkill -KILL -P "${pid}" 2>/dev/null || true
    kill -KILL "${pid}" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

# 1. Start Gazebo with the AdvancedLiftDrag runway world
if [ "${HEADLESS}" -eq 1 ]; then
  "${GZ_CMD}" sim -s -r "${WORLD_SDF}" &
elif [ "${EN_GZ}" -eq 1 ] || [ -z "${GZ_GUI_CMD}" ]; then
  "${GZ_CMD}" sim -r "${WORLD_SDF}" &
else
  "${GZ_GUI_CMD}" -r "${WORLD_SDF}" &
fi
PIDS+=($!)

sleep 2

# 2. Start ArduPlane SITL connected to the Gazebo JSON bridge (127.0.0.1:9002)
#    SERIAL0 -> tcp:0 (port 5760 for MAVProxy/scripts)
#    SERIAL1 -> udpclient:127.0.0.1:14550 (direct MAVLink2 link to QGC)
SITL_ARGS=(
  --model JSON
  --speedup 1
  --defaults "${PLANE_PARM},${ADV_PARM}"
  --home "-35.363262,149.165237,584,0"
  --serial0 tcp:0
  --serial1 udpclient:127.0.0.1:14550
)
if [ "${WIPE}" -eq 1 ]; then
  SITL_ARGS+=(--wipe)
fi

(
  cd "${SITL_WORKDIR}"
  exec "${ARDUPLANE_BIN}" "${SITL_ARGS[@]}"
) &
PIDS+=($!)

# 3. Start QGroundControl
if [ "${NO_QGC}" -eq 0 ]; then
  if [ -n "${QGC_BIN}" ] && [ -x "${QGC_BIN}" ]; then
    LANG="${QGC_LANG}" "${QGC_BIN}" &
    PIDS+=($!)
  else
    echo "WARNING: QGroundControl not found, set QGC_BIN or use --no-qgc" >&2
  fi
fi

echo "Started Gazebo + ArduPlane SITL (AdvancedLiftDrag) + QGC (PIDs: ${PIDS[*]}). Press Ctrl+C to stop."
wait
