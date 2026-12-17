# 如何从零寻找、选型并配置 ArduPilot + Gazebo Jetty 高级气动（`AdvancedLiftDrag`）固定翼——完整工程思路与验证实录

本文档复盘从接到“检查飞机模型，将带有高级气动的 ArduPilot 固定翼-Gazebo-QGC 飞起来”需求开始，到完成跨生态模型移植、坐标系/控制导数极性校核、闭环试飞与独立风洞物理复核的完整思考过程与排坑细节。

---

## 1. 阶段一：摸底现有资产与核心问题定义

### 1.1 先查 `ardupilot_gazebo` 自带固定翼为什么“不够高级”

首先排查 `ardupilot_gazebo/models/`，现有的固定翼模型只有 `zephyr` / `zephyr_with_ardupilot`：
- 它使用的是 Gazebo 基础 **`gz-sim-lift-drag-system`**（为左右翼面、副翼分别挂多个简单二维薄翼片插件）。
- 基础 `LiftDrag` 只有简单的分段线性 `CL(α)` / `CD(α)`，**缺少**完整六自由度固定翼气动导数体系：
  - 无侧滑导数（`CYb`, `Cellb` 上反角效应, `Cenb` 风标静稳定性）；
  - 无三轴旋转阻尼与耦合导数（`Cellp`, `Cemq`, `Cenr`, `CLq`, `Cenp`, `Cellr` 等）；
  - 无 Sigmoid 平滑失速过渡与平板高攻角失速升/阻力模型；
  - 无基于 AVL（Athena Vortex Lattice）导出的完整舵面 6 分量气动导数矩阵（`CD/CY/CL/Cell/Cem/Cen_ctrl`）。

### 1.2 寻找真正支持高级气动的引擎、源码与飞机参数

接着对本机环境做全局检索，得到三块最关键的拼图：

1. **引擎与高级气动插件确认**：
   - 系统自带 `gz` 是 Harmonic `8.16.0`，但开发机另外安装了 **Gazebo Jetty `10.7.0`**（本地 Pixi 环境，配有包装器 `gz-jetty` / `gz-jetty-zh`、中文界面与 **Tail Orbit 机尾环绕**插件），且 `ardupilot_gazebo/build/libArduPilotPlugin.so` 正是针对 Jetty 10.7.0 编译的。
   - 在 gz-sim 上游源码（`src/systems/advanced_lift_drag/`）中，直接找到了 **`AdvancedLiftDrag.cc` / `AdvancedLiftDrag.hh` 完整 C++ 源码**——这使得我们可以做到“按源码逐行校验公式与符号”，而不靠猜文档！
2. **现成的 AVL 高级气动固定翼参数来源**：
   - 在 PX4 官方模型仓库 [PX4/PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models)（PX4-Autopilot 中的 `Tools/simulation/gz` 子模块，BSD-3-Clause）的 `models/` 中，找到了 `advanced_plane` 与 `rc_cessna` 模型：
     - `advanced_plane` 已经针对 `gz-sim-advanced-lift-drag-system` 给出了经 AVL 气动软件计算好的全套 30+ 项无量纲气动/阻尼/舵面导数；
     - `rc_cessna/meshes/` 提供了机身、左/右副翼、左/右襟翼、升降舵、方向舵与螺旋桨的本地 `.dae` 网格。
3. **结论与工程路线**：
   - **不修改原有 `zephyr_with_ardupilot` 也不污染 `ardupilot` 主仓库**；
   - 在 `ardupilot_gazebo` 中新建独立模型 `models/advanced_plane_with_ardupilot/`、独立跑道世界 `worlds/advanced_plane_runway.sdf`、独立调参文件 `config/gazebo-advanced-plane.parm` 与一键脚本 `scripts/launch_advanced_plane_sim.sh`。

---

## 2. 阶段二：为什么不能直接拿 PX4 的 `advanced_plane` 给 ArduPilot 飞？—— 5 大核心移植改造

把 PX4 的 Gazebo 模型迁移给 ArduPilot，绝不只是改个名字，需要逐一打通 5 个工程环节：

### 2.1 替换通信与执行器架构（`ArduPilotPlugin` + `JointPositionController` + `Thruster`）

- PX4 使用内置 `gz_bridge` 直接读写 Gazebo Transport 话题；
- ArduPilot 的 `SIM_JSON` 后端通过 `ArduPilotPlugin`（UDP `9002`，`lock_step=1`）交换传感器状态与 PWM 通道输出：
  - 添加独立 `imu_link` + `imu_sensor`（`update_rate=1000 Hz`，`<pose degrees="true">0 0 0 180 0 0</pose>` 转为机体系 FRD）；
  - 在 `ArduPilotPlugin` 中配置标准坐标映射：
    - `<modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>`（Gazebo 机体系 FLU → ArduPilot 机体系 FRD）；
    - `<gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>`（Gazebo 世界系 ENU → ArduPilot 世界系 NED）；
  - 为 `servo_0..3` 分别挂载 `gz-sim-joint-position-controller-system`，由 `ArduPilotPlugin` 以 `<type>COMMAND</type>` 推送目标偏角（rad）；
  - 推力端采用 `gz-sim-thruster-system`（`0~10 N`），直接接收通道 2 油门指令。

### 2.2 排查并解决 `Thruster` 插件的 Topic 拼接陷阱

在首次联调时发现油门拉满但飞机原地不动。检查 Gazebo 活跃话题列表后定位根因：
- 当 `gz-sim-thruster-system` 同时保留默认模型命名空间并手动指定 `<topic>/advanced_plane/cmd_thrust</topic>` 时，插件内部会将两者直接拼接为 `advanced_plane_0advanced_plane/cmd_thrust`（连斜杠都没补），导致与 `ArduPilotPlugin` 发布的话题不匹配。
- **修复方案**：在 `Thruster` 中显式设置 `<namespace>advanced_plane</namespace>` 且**不写 `<topic>` 标签**，使其严格按照标准规则监听：
  `/model/advanced_plane/joint/rotor_puller_joint/cmd_thrust`，然后在 `ArduPilotPlugin` 的 `channel="2"` 精确指向同一路径。

### 2.3 按 C++ 源码逐通道校核四舵面符号与极性（最容易飞翻车的环节）

很多移植失败（一起飞就倒扣或反向发散）都是因为没核对 **Gazebo 关节转轴 × `AdvancedLiftDrag` 导数符号 × `ArduPilotPlugin` 乘子** 三重符号。

通过直接阅读 `AdvancedLiftDrag.cc` 与 `ArduPilotPlugin.cc`，确认两个关键公式：
1. **`ArduPilotPlugin.cc:1689-1692`**：
   $$\text{cmd} = \text{multiplier} \times \left(\text{clamp}\left(\frac{\text{pwm} - \text{min}}{\text{max} - \text{min}}, 0, 1\right) + \text{offset}\right)$$
2. **`AdvancedLiftDrag.cc:524-526, 629-653`**：
   - 机体系自动从 `<forward>1 0 0</forward>` 与 `<upward>0 0 1</upward>` 构造右手 FRD 坐标系（`+X` 前、`+Y` 右翼、`+Z` 下）；
   - 读取关节角后会**乘以 $180/\pi$ 转为角度（deg）**，再乘以 `<direction>` 与各 `C*_ctrl` 累加：
     $$\Delta C = \sum_i \left(\theta_i \cdot \frac{180}{\pi}\right) \cdot \text{direction}_i \cdot C_{\text{ctrl},i}$$

由此推导出全部 4 通道与 ArduPlane 常规固定翼标准（`SERVO1=4` 副翼、`SERVO2=19` 升降舵、`SERVO3=70` 油门、`SERVO4=21` 方向舵，全 `REVERSED=0`）的严格符号对应：

| ArduPlane 通道 | 含义（PWM > 1500 预期动作） | Gazebo 关节与转轴（FLU） | `ArduPilotPlugin` `mult / off` | `PWM=1750` 时偏角 | `AdvancedLiftDrag` `dir` 与主导导数 | 产生气动效应 |
|---|---|---|---|---|---|---|
| `ch=0` (`SERVO1=4`) | 副翼右压（**右滚 `+p`**） | `servo_0` 左副翼 (`0 1 0`) | `-0.70 / -0.5` | `-0.175 rad` (`-10.03°`) | `dir=+1`, `Cell_ctrl=-0.003331`, `CL_ctrl=-0.011940` | `ΔCell=+0.0334`, `ΔCL=+0.1197`（左翼升力增） |
| `ch=0` (`SERVO1=4`) | 副翼右压（**右滚 `+p`**） | `servo_1` 右副翼 (`0 1 0`) | `+0.70 / -0.5` | `+0.175 rad` (`+10.03°`) | `dir=+1`, `Cell_ctrl=+0.003331`, `CL_ctrl=-0.011940` | `ΔCell=+0.0334`, `ΔCL=-0.1197`（右翼升力减，净升力抵消） |
| `ch=1` (`SERVO2=19`) | 升降舵拉杆（**抬头 `+q`**） | `servo_2` 升降舵 (`0 1 0`) | `+0.70 / -0.5` | `+0.175 rad` (`+10.03°`) | `dir=-1`, `Cem_ctrl=-0.025798`, `CL_ctrl=+0.010696` | `ΔCem=+0.2587`（强抬头力矩）, `ΔCL=-0.1072` |
| `ch=2` (`SERVO3=70`) | 油门增大（**向前推力**） | `rotor_puller_joint` (`0 0 1`) | `+10.0 / 0.0` | `0~10 N` 推力 | `Thruster` (`namespace=advanced_plane`) | 沿机头向前推力 `0..10 N` |
| `ch=3` (`SERVO4=21`) | 方向舵右蹬（**右偏 `+r`**） | `servo_3` 方向舵 (`0 0 1`) | `+0.88 / -0.5` | `+0.220 rad` (`+12.61°`) | `dir=+1`, `Cen_ctrl=+0.001613`, `CY_ctrl=-0.003913` | `ΔCen=+0.0203`（右偏力矩）, `ΔCY=-0.0493`（尾翼向左推） |

### 2.4 离线网格打包、前三点起落架与机尾环绕命名

- **完全离线化**：将 PX4-gazebo-models 中 `rc_cessna/meshes/` 下用到的 `.dae`（机身、副翼、襟翼、升降舵、方向舵）与 `quadtailsitter/meshes/iris_prop_ccw.dae` 原样拷贝到 `models/advanced_plane_with_ardupilot/meshes/` 并全部改为本地 `model://advanced_plane_with_ardupilot/meshes/...` 引用，避免无网或 Gazebo Fuel 不可达时模型变空壳。
- **前三点起落架几何设计**：PX4 原版 `advanced_plane` 缺少适用于 ArduPlane 跑道滑跑的三轮起落架。我们在机腹下方增加了主轮（`x=-0.035, y=±0.13, z=-0.125, r=0.030m`）与前轮（`x=+0.135, y=0, z=-0.125, r=0.033m`）：
  - 前轮半径比主轮大 `3 mm`，使机身在跑道静止时自带约 **`+1.01°` 正抬头迎角**，滑跑加速时自然建立正升力并利于抬轮，且避免螺旋桨打地；
  - 跑道生成高度设为 `z = 0.165 m`，朝向 `yaw = 90°`（ENU 下朝正北 `+Y`，与 CMAC 跑道及 ArduPilot `--home ...,0` 对齐）。
- **自动触发 Gazebo Jetty 机尾环绕（Tail Orbit）**：检查本机 Jetty 扩展发现其自动跟随正则匹配 `advanced_plane_[0-9]+`，因此在 `advanced_plane_runway.sdf` 中特意将 `<include>` 实例命名为 `advanced_plane_0`。

---

## 3. 阶段三：从气动参数反推 ArduPlane 初始控制参数

拿到 `AdvancedLiftDrag` 参数后，不靠盲调，而是先做物理量级估算：
- **整机质量与翼面积**：主机身 `0.81 kg` + 起落架/IMU/桨/舵面总质量 **`m = 1.005 kg`**（重力 `W ≈ 9.86 N`），参考翼面积 `S = 0.34 m²`，展弦比 `AR = 6.5`，平均气动弦长 `mac = 0.22 m`，空气密度 `ρ = 1.2041 kg/m³`。
- **巡航配平估算（`V = 16 m/s`）**：
  - 动压 $\bar{q} = \frac{1}{2}\rho V^2 \approx 154.1\text{ Pa}$，参考气动力基准 $\bar{q}S \approx 52.4\text{ N}$；
  - 所需平飞升力系数 $C_L \approx W / (\bar{q}S) \approx 0.188$，对应极小配平迎角 $\alpha \approx 0.4^\circ$（因为 $C_{L0} = 0.15188$）；
  - 对应阻力系数 $C_D \approx C_{D0} + \frac{C_L^2}{\pi \cdot AR \cdot e} \approx 0.029 + 0.0018 \approx 0.031$，平飞阻力 $D \approx 1.62\text{ N}$；
  - 最大推力 `10 N` 下，平飞油门约 **`16%~18%`** → 因此将 `TRIM_THROTTLE` 设为 **`18`**（而非默认 `45`，避免大油门超速震荡），起飞最大油门 `TKOFF_THR_MAX=60`（推重比 `~0.6` 稳健滑跑抬轮），`THR_MAX=80`。
- **操纵效能与角速率前馈**：
  - 在 `16 m/s` 下，满舵滚转/俯仰角加速度均在 `~30 rad/s²` 量级，舵效非常充沛；因此把 `RLL_RATE_FF` 设到 **`0.15`**、`PTCH_RATE_FF` 设到 **`0.20`**（配合 `RLL_RATE_P=0.08, PTCH_RATE_P=0.08`），防止过增益高频抖动。
- **闭环试飞实测结果**（`test_flight.py` 自动跑道起飞进盘旋）：
  - 跑道直线滑跑无偏航（`roll=-0.00°, pitch=+1.01°, yaw=0.00°`），`11.9 m/s` 平滑抬轮；
  - 爬升至 `40 m` 后切入 `LOITER`，稳定盘旋在 **`alt = 44.1 m`, `Airspeed = 16.0 m/s`, `Roll = +22.2°`, `Pitch = +0.9°`, `Throttle = 15%`**——与理论估算的 `16%` 几乎分毫不差！

---

## 4. 阶段四：独立复核——源码逐标签审计 + 无头物理对照实验

“飞机能飞起来”本身不足以证明高级气动的每一项都在按预期工作（例如是否有标签拼错导致参数回退为 0、失速模型是否生效等）。因此我们专门执行了独立的源码审计与隔离无头物理实验（`GZ_PARTITION=ap-aero-audit`，剥离 `ArduPilotPlugin` 直接用 Gazebo 物理求解器测量）。

### 4.1 源码标签审计（`model.sdf` vs `AdvancedLiftDrag.cc`）

逐行核对 gz-sim 源码 `src/systems/advanced_lift_drag/AdvancedLiftDrag.cc`（`gz-sim10_10.7.0`）的所有 `_sdf->Get<...>` 调用后确认：
- **核心气动标签全部生效且零告警加载**：`CL0`, `CD0`, `Cem0`, `CLa`, `Cema`, `CYb`, `Cellb`, `Cenb`, `CDp..Cenr`（全部 18 项旋转阻尼与交叉导数）, `alpha_stall`, `Cema_stall`, `cp`, `AR`, `mac`, `eff`, `air_density`, `area`, `forward`, `upward`, `link_name`, `num_ctrl_surfaces`，以及 4 个 `<control_surface>` 内的 `name`, `direction`, `CD/CY/CL/Cell/Cem/Cen_ctrl`。
- **发现 4 个历史遗留的“死标签”（存在于 PX4 原始 SDF 与本模型中，但 `AdvancedLiftDrag.cc` 从不读取）**：
  1. `<a0>`（普通 `LiftDrag` 遗留，`AdvancedLiftDrag` 直接用 `CL0`）；
  2. `<CLa_stall>`（`AdvancedLiftDrag.cc:616` 改用 Sigmoid 混合的平板公式 $2\operatorname{sgn}(\alpha)\sin^2\alpha\cos\alpha$，不读线性失速斜率）；
  3. `<CDa_stall>`（`AdvancedLiftDrag.cc:693-694` 改用平板阻力公式 $|C_{D,\text{fp}}(0.5 - 0.5\cos 2\alpha)|$）；
  4. `<control_surface>` 内的 `<index>`（源码按 XML 出现顺序 `push_back` 到数组，不按 `<index>` 排序）。
- **源码文档小陷阱**：`AdvancedLiftDrag.hh` 注释里写的 `<rho>`, `<alphaStall>`, `<CemaStall>` 与 `.cc` 实际读取的 `<air_density>`, `<alpha_stall>`, `<Cema_stall>` 名字不同；我们的 `model.sdf` 与 `.cc` 实际标签完全一致。

### 4.2 实验 A：A/B 跑道升力起飞对照

相同跑道、相同 `6.0 N` 拉力与 `+0.10 rad` 抬头升降舵，仿真 `7.0 s`：

| 仿真时间 `t (s)` | A1（**有** `AdvancedLiftDrag`）`z (m)` | A1 速度 `(m/s)` | A1 俯仰角 (FLU) | A2（**无** `AdvancedLiftDrag`）`z (m)` | A2 速度 `(m/s)` | A2 俯仰角 (FLU) |
|---:|---:|---:|---:|---:|---:|---:|
| `0.00` | `0.1650` | `0.000` | `0.00°` | `0.1650` | `0.000` | `0.00°` |
| `3.00` | `0.1556` | `8.961` | `-1.01°` | `0.1556` | `8.610` | `-1.01°` |
| `4.00` | `0.1564`（抬轮瞬间） | `12.142` | `-2.53°` | `0.1556` | `11.026` | `-1.01°` |
| `4.50` | **`0.3620`**（离地） | `14.389` | `-6.51°` | `0.1556` | `12.253` | `-1.01°` |
| `5.00` | **`1.5386`** | `15.981` | `-15.70°` | `0.1556` | `13.436` | `-1.01°` |
| `6.00` | **`8.7055`** | `16.106` | `-41.74°` | `0.1556` | `15.854` | `-1.01°` |
| `7.00` | **`20.3381`** | `13.011` | `-68.66°` | **`0.1556`**（全程未离地） | `18.275` | `-1.01°` |

### 4.3 实验 B：0g 风洞四舵面导数与失速曲线定量核验（`V_air = 16.0 m/s`）

在 `<gravity>0 0 0</gravity>` + 迎面均匀风 `-16.0 m/s` 环境下，将 Gazebo IMU 实测加速度/角加速度与 `AdvancedLiftDrag.cc` 解析公式逐项比对（组合总质量 `1.0050 kg`，组合惯量 `Ixx=0.2080, Iyy=0.1596, Izz=0.1671 kg·m²`）：

| 工况（舵角 `[s0, s1, s2, s3]` rad） | 理论气动系数 | 实测 IMU 加速度 FRD `(m/s²)` | 解析预测 `(m/s²)` | 实测角加速度 `dω/dt` `(rad/s²)` | 解析预测 `(rad/s²)` |
|---|---|---|---|---|---|
| **B0 中立配平** (`α=-0.21°`, `[0,0,0,0]`) | `CL=0.132, CD=0.030, Cem=+0.077` | `(-1.569, 0.000, -6.959)` | `(-1.569, 0.000, -6.850)` | `(0.00, +0.50, 0.00)` | `(0.00, +0.82, 0.00)` |
| **B1 右滚副翼** (`[-0.25,+0.25,0,0]`) | `Cell=+0.0954, Cen=+0.0017` | `(-1.581, +0.417, -6.735)` | `(-1.574, +0.369, -6.627)` | **`(+33.83, +0.69, +0.85)`** | **`(+32.65, +1.00, +0.58)`** |
| **B2a 抬头升降舵** (`[0,0,+0.25,0]`) | `CL=0.016, Cem=+0.443` | `(-1.850, 0.000, -1.555)` | `(-1.793, 0.000, -1.954)` | **`(0.00, +30.61, 0.00)`** | **`(0.00, +28.85, 0.00)`** |
| **B2b 低头升降舵** (`[0,0,-0.25,0]`) | `CL=0.239, Cem=-0.289` | `(-1.450, 0.000, -11.915)` | `(-1.501, 0.000, -11.314)` | **`(0.00, -29.22, 0.00)`** | **`(0.00, -26.86, 0.00)`** |
| **B2c 原厂舵机 `p_gain=10`** (`25ms`, `s2=+0.0555`) | `CL=0.082, Cem=+0.160` | `(-1.637, 0.000, -4.615)` | `(-1.621, 0.000, -4.591)` | **`(0.00, +7.819, 0.00)`** | **`(0.00, +7.831, 0.00)`** |
| **B3 右偏方向舵** (`[0,0,0,+0.25]`) | `CY=-0.0551, Cen=+0.0227` | `(-1.575, -2.820, -6.737)` | `(-1.574, -2.720, -6.635)` | **`(-1.30, +0.69, +13.39)`** | **`(-1.24, +1.00, +12.22)`** |
| **B4 失速前** (`α=+7.01°`) | `CL=0.738, CD=0.055` | `(+2.446, 0.000, -38.631)` | `(+2.249, 0.000, -37.710)` | `(0.00, -28.47, 0.00)` | `(0.00, -24.73, 0.00)` |
| **B4b 失速前峰值** (`α=+14.53°`) | **`CL=1.141, CD=0.094`** | `(+11.097, 0.000, -58.001)` | `(+10.740, 0.000, -57.394)` | `(0.00, -48.83, 0.00)` | `(0.00, -43.36, 0.00)` |
| **B5 失速后** (`α=+24.06° > 19.43°`) | **`CL=0.752, CD=0.199`** | `(+6.662, 0.000, -38.862)` | `(+6.799, 0.000, -38.832)` | `(0.00, -36.46, 0.00)` | `(0.00, -33.03, 0.00)` |

结果完全符合预期：所有通道极性与幅值均与解析公式高度一致（`B2c` 误差仅 `0.15%`），且高攻角下明确出现了升力骤降与阻力翻倍的失速特征。

---

## 5. 复核中发现的两个深层物理细节与后续优化建议

1. **上游 Gazebo `AdvancedLiftDrag.cc:616` 的 `α == 0.0` 除零 NaN 奇点（上游 Bug）**：
   - 源码第 616 行写成 `2*(this->alpha/abs(this->alpha))*sinAlpha*sinAlpha*cosAlpha`。当某一步长攻角**精确等于 `0.0`** 时，`0.0 / 0.0` 产生 `NaN`，进而污染 `CL` 和 `CD`（第 692 行 `CL*CL`），最终被第 776 行 `force.Correct()` 整向量清零。
   - **对实际飞行的影响**：正常起飞与飞行中，因为机身有起落架 `+1.01°` 初始仰角及 `Cem0=0.075` 扰动，几乎不会停留在精确 `0.0`，所以实飞正常；但在纯零重力水平风洞或精确水平初始化步长会偶发单步气动力归零。若未来自编译 Gazebo 插件，建议将 `this->alpha / abs(this->alpha)` 改为 `std::copysign(1.0, this->alpha)`。
2. **小轮子起落架的关节阻尼偏大（可按需调优）**：
   - 当前三轮关节半径 `0.030~0.033 m`，`<damping>0.0005</damping>` 在滑跑 `18 m/s`（`ω ≈ 600 rad/s`）时折算到轮缘阻力达 `~10 N`，超过轮胎静摩擦上限，导致跑道加速率约 `2.42 m/s²`（显著低于自由空间 `5.97 m/s²`）。若希望更逼真的低滚阻跑道滑跑，可将 `model.sdf` 三轮关节 `<damping>` 降至 `1e-5`（并视情况把 `TKOFF_THR_MAX` 微调至 `45~50%`）。
3. **清理冗余 XML 标签（可选整洁项）**：
   - `model.sdf` 中的 `<a0>`, `<CLa_stall>`, `<CDa_stall>`, `<index>` 4 个标签不会被 `AdvancedLiftDrag.cc` 读取，后续整理模型时可直接删除或注释说明，避免误导调参者以为修改 `CLa_stall` 会改变失速斜率。
