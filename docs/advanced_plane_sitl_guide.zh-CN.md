# 开启带有高级气动（`AdvancedLiftDrag`）的 ArduPilot 固定翼 + Gazebo Jetty + 汉化版 QGC SITL 完整流程讲解

本文档记录启动、操控与排错 **ArduPlane SITL + Gazebo Jetty 10.7.0（`AdvancedLiftDrag` 六自由度气动插件）+ 汉化版 QGroundControl 5.0.8（`reliable-ly0411/qgc-ly`）** 完整闭环仿真的标准流程。

下文命令均假设当前目录为 `ardupilot_gazebo` 仓库根目录，并使用以下环境变量（请按本机实际路径设置）：

```bash
export ARDUPILOT_HOME=/path/to/ardupilot        # ArduPilot 源码目录
export GZ_CMD=gz                               # 支持 AdvancedLiftDrag 的 Gazebo Jetty 命令行
export QGC_BIN=/path/to/QGroundControl         # QGC 可执行文件或 AppImage
```

---

## 1. 系统架构与数据流

整个仿真由三个独立进程协同运行，彼此通过本地环回端口解耦：

```mermaid
flowchart LR
    subgraph GZ["Gazebo Jetty 10.7.0 (gz-jetty-zh)"]
        World["worlds/advanced_plane_runway.sdf<br/>CMAC 跑道 + advanced_plane_0"]
        Aero["AdvancedLiftDrag 插件<br/>AVL 气动/阻尼/舵面/失速"]
        Thrust["Thruster + 4x JointPositionController<br/>推力 0~10N + 副翼/升降舵/方向舵"]
        APPlugin["ArduPilotPlugin<br/>UDP 9002 (JSON Lock-Step)"]
        World --> Aero
        World --> Thrust
        World --> APPlugin
    end

    subgraph AP["ArduPlane SITL"]
        SITL["arduplane --model JSON<br/>plane.parm + gazebo-advanced-plane.parm"]
    end

    subgraph GCS["地面站与脚本"]
        QGC["汉化版 QGC 5.0.8<br/>(简体中文增强)"]
        Script["MAVProxy / pymavlink 脚本"]
    end

    APPlugin <-- "UDP 127.0.0.1:9002<br/>(FDM 传感器 / PWM 舵量)" --> SITL
    SITL <-- "SERIAL1: UDP 127.0.0.1:14550<br/>(MAVLink2)" --> QGC
    SITL <-- "SERIAL0: TCP 127.0.0.1:5760<br/>(MAVLink2)" --> Script
```

### 关键文件位置总览

| 组件 | 文件路径 | 说明 |
|---|---|---|
| 高级气动固定翼模型 | [model.sdf](../models/advanced_plane_with_ardupilot/model.sdf) | 含 `AdvancedLiftDrag`、`Thruster`、4 通道舵机、前三点起落架、离线 Cessna 网格与 `ArduPilotPlugin` |
| 跑道仿真世界 | [advanced_plane_runway.sdf](../worlds/advanced_plane_runway.sdf) | CMAC 跑道，实例名为 `advanced_plane_0`（自动命中 Gazebo Jetty 机尾环绕跟随规则） |
| ArduPlane 调参文件 | [gazebo-advanced-plane.parm](../config/gazebo-advanced-plane.parm) | 4 通道舵面映射、空速巡航 `16 m/s`、平飞油门 `18%`、姿态角速率前馈与起飞盘旋参数 |
| 一键启动脚本 | [launch_advanced_plane_sim.sh](../scripts/launch_advanced_plane_sim.sh) | 按序拉起 Gazebo Jetty、ArduPlane SITL 与汉化版 QGC，退出时统一回收子进程 |
| ArduPlane 可执行文件 | `$ARDUPILOT_HOME/build/sitl/bin/arduplane` | 由 ArduPilot 源码编译的 SITL 二进制 |
| Gazebo Jetty 命令行 | `$GZ_CMD`（可选 `$GZ_GUI_CMD`，如本地汉化包装器 `gz-jetty-zh`） | 需能加载 `gz-sim-advanced-lift-drag-system` 与 `ardupilot_gazebo/build` 中的 `ArduPilotPlugin` |
| 汉化版 QGC | `$QGC_BIN` | `qgc-ly` 5.0.8 AppImage 或其修复后的解包目录 `AppRun`（见 Issue `#18`） |

---

## 2. 启动前环境检查（一次性准备）

### 2.1 确认 Gazebo Jetty 与 `ArduPilotPlugin`

> **注意**：若系统默认的 `gz` 为 Gazebo Harmonic，而 `ardupilot_gazebo/build/libArduPilotPlugin.so` 是面向 **Gazebo Jetty `10.7.0`** 编译的，**切勿混用两个版本，务必将 `GZ_CMD` 指向 Jetty 的 `gz`（或设置好 Jetty 环境的包装脚本）**。

检查包装器与 SDF 合法性：

```bash
"$GZ_CMD" sim --versions
scripts/check_sdf.sh \
  models/advanced_plane_with_ardupilot/model.sdf \
  worlds/advanced_plane_runway.sdf
```

### 2.2 编译 ArduPlane SITL（如尚未编译或修改了飞控源码）

```bash
cd "$ARDUPILOT_HOME"
CCACHE_DISABLE=1 ./waf configure --board sitl
CCACHE_DISABLE=1 ./waf plane
```

> 若宿主机正常可写 `~/.cache/ccache` 可省略 `CCACHE_DISABLE=1`；在受限沙箱或无 ccache 写权限环境中加上 `CCACHE_DISABLE=1` 可直接成功构建。

### 2.3 准备汉化版 QGC 5.0.8

- 从 [qgc-ly Releases](https://github.com/reliable-ly0411/qgc-ly/releases) 下载 `QGroundControl-5.0.8-zh-CN-1.0.0-alpha.19-ubuntu-x86_64.AppImage`。
- 因 `alpha.19` 存在已知打包缺陷（[qgc-ly#18](https://github.com/reliable-ly0411/qgc-ly/issues/18)：20 个指向构建机绝对路径的 Qt 6.8.3 失效符号链接，影响 XCB、SQLite 地图缓存、JPEG、HTTPS/TLS、QtMultimedia 与 TTS），可将其解包（`--appimage-extract`）并由同版本官方 `QGroundControl-x86_64v5.0.8stable.AppImage` 补齐对应 20 个实体文件，再以解包目录中的 `AppRun` 作为 `QGC_BIN`。
- 待上游修复 `#18` 并发布新版本后，可直接将 `QGC_BIN` 指回 AppImage。

---

## 3. 启动方式一：一键脚本（推荐日常使用）

直接执行：

```bash
scripts/launch_advanced_plane_sim.sh --wipe
```

### 可选参数说明

| 参数 | 作用 | 适用场景 |
|---|---|---|
| `--wipe` | 清空 `~/.cache/ardupilot-sitl-advanced-plane/eeprom.bin` 并重新载入参数文件 | 首次启动、修改 `gazebo-advanced-plane.parm` 后 |
| `--headless` | 仅启动无头 Gazebo 服务端（`$GZ_CMD sim -s -r`），不渲染 3D 界面 | 自动化脚本测试、低资源后台验证 |
| `--no-qgc` | 不自动启动 QGroundControl | 仅用 MAVProxy 或自定义 Python 脚本控制 |
| `--en-gz` | 忽略 `GZ_GUI_CMD`（如汉化版 `gz-jetty-zh`），使用 `$GZ_CMD sim` 启动界面 | 对照英文原版 Gazebo UI |

脚本会自动把本仓库的 `models`、`worlds` 加入 `GZ_SIM_RESOURCE_PATH`，并把 `build` 目录加入 `GZ_SIM_SYSTEM_PLUGIN_PATH`。

按 `Ctrl+C` 时脚本会自动通过 `trap cleanup` 清理 Gazebo、ArduPlane 与 QGC 三个进程，不会残留占用 `9002` / `5760` / `14550` 端口的僵尸进程。

---

## 4. 启动方式二：三终端手动启动（适合调试单组件）

若需要在不重启 Gazebo 的情况下反复重启飞控，或分别查看三端日志，可拆分为 3 个终端：

### 终端 1：启动 Gazebo Jetty（含汉化与机尾环绕）

```bash
export GZ_SIM_RESOURCE_PATH="$PWD/models:$PWD/worlds:${GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build:${GZ_SIM_SYSTEM_PLUGIN_PATH}"
"$GZ_CMD" sim -r worlds/advanced_plane_runway.sdf
```

- 世界中将飞机实体命名为 `advanced_plane_0`，与 Gazebo Jetty 的 **Tail Orbit（机尾环绕）** 自动匹配正则 `advanced_plane_[0-9]+` 一致，启动后相机即自动锁定机尾视角。
- 启动后 Gazebo 处于 `lock_step=1` 状态，等待 ArduPlane 连入 `127.0.0.1:9002` 后开始步进物理时间。

### 终端 2：启动 ArduPlane SITL

```bash
AP_GZ="$PWD"
mkdir -p ~/.cache/ardupilot-sitl-advanced-plane
cd ~/.cache/ardupilot-sitl-advanced-plane

"$ARDUPILOT_HOME/build/sitl/bin/arduplane" \
  --model JSON \
  --speedup 1 \
  --defaults "$ARDUPILOT_HOME/Tools/autotest/models/plane.parm,$AP_GZ/config/gazebo-advanced-plane.parm" \
  --home "-35.363262,149.165237,584,0" \
  --serial0 tcp:0 \
  --serial1 udpclient:127.0.0.1:14550 \
  --wipe
```

参数说明：
- `--model JSON`：启用 ArduPilot 的 JSON FDM 后端，自动与 `ArduPilotPlugin` 的 `127.0.0.1:9002` 握手。
- `--home "-35.363262,149.165237,584,0"`：与 `advanced_plane_runway.sdf` 中的 `<spherical_coordinates>` 坐标及朝向（正北 0°）完全一致。
- `--serial0 tcp:0`：开放 `TCP 5760` 供 MAVProxy / `pymavlink` 脚本接入。
- `--serial1 udpclient:127.0.0.1:14550`：主动向 QGC 默认监听的 `UDP 14550` 推送 MAVLink2 遥测，QGC 打开即可自动连上。

### 终端 3：启动汉化版 QGC 5.0.8

```bash
LANG=zh_CN.UTF-8 "$QGC_BIN"
```

> **重要提示（增强汉化切换）**：`qgc-ly` 5.0.8 首次以 `System` 启动时会进入未完成的上游原版 `简体中文` 目录。请在 QGC 中点击左上角 **Q 图标 → 应用设置 → 常规 → 语言 → 选择 `简体中文（增强）`**，然后重启 QGC，即可启用增强汉化与离线晓晓语音。

---

## 5. 起飞、盘旋与仿真控制流程

### 5.1 通过 QGC 界面起飞盘旋

1. **等待 EKF 就绪**：约 10–15 秒后，QGC 顶部状态栏显示 **准备就绪（Ready To Fly）**，机身位于 CMAC 跑道起点，朝向正北（Heading ≈ `0°`），静置俯仰角约 `+1.0°`。
2. **切换起飞模式**：在顶栏模式下拉中选择 **`TAKEOFF（起飞）`**（或在左侧动作栏点击起飞）。
3. **解锁（Arm）**：点击顶栏解锁或滑动确认解锁。
4. **自动滑跑与拉起**：
   - 飞控以 `TKOFF_THR_MAX=60%`（约 `6.0 N` 推力）沿跑道直线加速；
   - 空速达到 `TKOFF_ROTATE_SPD=10 m/s` 后，约在 `11.5~12.0 m/s` 抬轮离地，以 `+12°` 俯仰角爬升；
   - 爬升过 `TKOFF_ALT=40 m` 后自动转入 **`LOITER（盘旋）`** 模式，以半径 `WP_LOITER_RAD=60 m`、空速 `16.0 m/s`、坡度约 `22°`、油门约 `15~18%` 稳定绕飞。

### 5.2 随时暂停 / 恢复 Gazebo 物理仿真

无需关闭窗口即可通过 Gazebo 服务暂停或恢复仿真：

```bash
# 暂停仿真
"$GZ_CMD" service -s /world/advanced_plane_runway/control \
  --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'pause: true'

# 恢复仿真
"$GZ_CMD" service -s /world/advanced_plane_runway/control \
  --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'pause: false'
```

### 5.3 实时查看舵面与推力指令（确认高级气动链路存活）

```bash
# 实时查看 ArduPilotPlugin 下发到 Gazebo 的推力（N）与升降舵偏角（rad）
"$GZ_CMD" topic -e -t /model/advanced_plane/joint/rotor_puller_joint/cmd_thrust
"$GZ_CMD" topic -e -t /advanced_plane/cmd_servo_2
```

---

## 6. 高级气动生效核验摘要

经过独立的源码审计与无头 Gazebo Jetty（`GZ_PARTITION=ap-aero-audit`）对照实验，确认 `AdvancedLiftDrag` 气动已真实生效且物理行为一致（完整工程原理与数据见 [advanced_aero_discovery_and_design.zh-CN.md](advanced_aero_discovery_and_design.zh-CN.md)）：

- **A/B 跑道升力对照（同为 `6.0 N` 推力 + `+0.10 rad` 抬头升降舵，仿真 `7.0 s`）**：
  - **启用 `AdvancedLiftDrag`**：`t ≈ 4.0 s`（`12.14 m/s`）抬轮离地，`7.0 s` 爬升至 **`z = 20.34 m`**。
  - **移除 `AdvancedLiftDrag`**：全程紧贴跑道 **`z = 0.1556 m`**（`vz = 0.000 m/s`，俯仰角死锁 `-1.01°`），永不离地。
- **四舵面控制力矩与符号（`V_air = 16.0 m/s` 零重力风洞）**：右压副翼产生 `+33.83 rad/s²` 右滚角加速度、拉杆产生 `+30.61 rad/s²` 抬头角加速度、右蹬舵产生 `+13.39 rad/s²` 右偏角加速度，与解析公式及 ArduPilot 通道极性完全一致。
- **高攻角非线性失速**：攻角超过 `α_stall = 19.43°` 后（`14.53° → 24.06°`），升力系数 `CL` 从 `1.141` 下降至 `0.752`，阻力系数 `CD` 从 `0.094` 跃升至 `0.199`。

---

## 7. 常见问题排查

| 现象 | 原因 | 解决方法 |
|---|---|---|
| 启动 Gazebo 报 `Unable to find library [ArduPilotPlugin]` 或 `gz-sim-advanced-lift-drag-system` | 调用了系统 `gz`（Harmonic 8）而非 Jetty 10，或未设置插件路径 | 将 `GZ_CMD` 指向 Jetty，并把 `ardupilot_gazebo/build` 加入 `GZ_SIM_SYSTEM_PLUGIN_PATH` |
| `arduplane` 一直停在 `Waiting for Gazebo...` 或启动报端口占用 | 旧 Gazebo/SITL 进程仍占用 UDP `9002` 或 TCP `5760` | 检查 `ss -ulnp \| grep 9002` 清理残留进程；多实例并行需另设 `fdm_port_in` 和 `GZ_PARTITION` |
| QGC 未自动连接飞机 | 1) 前台已有另一个 QGC 占用了 UDP `14550`；2) QGC 自动连接 UDP 关闭 | 确保只有一个 QGC 监听 `14550`，或在 QGC「应用设置 → 常规 → 自动连接」勾选 UDP |
| QGC 启动报错 `Could not load Qt platform plugin "xcb"` 或地图空白/无声音 | 直接运行了存在 Issue `#18` 失效符号链接的原版 `alpha.19` AppImage | 将 `QGC_BIN` 指向补齐文件后的解包目录 `AppRun` |
| 飞机在跑道滑跑加速偏慢 | 起落架小轮子（`r=0.03m`）关节阻尼 `0.0005` 在高转速下产生额外滚阻 | 当前 `60%` 起飞油门可正常 `4 s` 离地；如需更真实自由滑跑，可将 `model.sdf` 三轮关节 `<damping>` 降至 `1e-5` |
| `./waf configure` 提示 ccache 权限失败 | 沙箱或环境禁止写 `~/.cache/ccache` | 编译命令前加 `CCACHE_DISABLE=1` |
