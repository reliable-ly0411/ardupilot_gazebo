# Fixed-wing simulation checks

Run these commands from the repository root after building the plugins.
Use the Gazebo distribution that matches the build. The Python reference and
the headless wind tunnel require NumPy. The SITL runners also need pymavlink,
ArduPilot parameter files and an ArduPlane SITL build.

```sh
export GZ_BIN=gz
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build"
python3 -B tests/aero/test_aero_reference.py -v
python3 -Bu tests/aero/run_wind_tunnel.py --mode ci_smoke --json-out /tmp/aero-smoke.json
```

For a separate build, replace `$PWD/build` with the directory containing both
plugin libraries. Select the ArduPilot checkout and the executable explicitly
when working in a linked Git checkout.

```sh
export ARDUPILOT_HOME="$PWD/../ardupilot"
export ARDUPLANE_BIN="$ARDUPILOT_HOME/build/sitl/bin/arduplane"
python3 -B tests/aero/run_sitl_abc.py --groups A B C --json-out /tmp/aero-abc.json
```

Run one SITL runner at a time. Use `--help` on
`run_zephyr_advanced_test.py`, `run_glider_advanced_test.py` or
`run_vtail_advanced_test.py` to select an airframe experiment. Each airframe
has matching files in `models/`, `worlds/` and `config/`.

Check the flight and propwash results separately. The short CI test compares
two simulated operating points with a reference. It does not validate
airframe parameters, the full flight envelope or VTOL transitions.
