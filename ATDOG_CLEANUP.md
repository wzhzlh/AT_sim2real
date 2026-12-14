# ATDog 工作区清理、构建与部署契约

本文档是部署契约基线：`policy`、MJCF、ros2_control、实机入口任何一侧改动，都必须同步回写这里；`docs/dog_w1_real.md`、`docs/dog_w1_sim2sim.md`、`docs/sim2sim_ros2_control.md` 从属于本基线。

## 一、部署契约（2026-12-05）

### 1. `robot_name` 索引契约

`robot_name` 是唯一索引，四处必须同名：`policy/<robot>`、`<robot>_description` 包、FSM 工厂注册名、`rl_real_*` / launch 的 `robot_name`。缺任一项，`FSMManager` 建状态机或策略路径解析会直接失败。

当前支持 `atdog`、`atdog2`、`atdog3`、`dog_w1`。

### 2. 参数与文件契约

| 契约项 | 位置 | 约束 |
|---|---|---|
| 控制/推理周期 | `policy/<robot>/base.yaml`：`dt`、`decimation` | 控制 `1/dt`，推理 `dt×decimation`；四款均为 `dt=0.005`、`decimation=4`（200 Hz 控制 / 50 Hz 推理） |
| 关节契约 | `base.yaml`：`joint_names`、`num_of_dofs` | `joint_names` 必须唯一、长度等于 `num_of_dofs`；该顺序同时是策略、MJCF、实机、ros2_control 的 DOF 顺序 |
| 增益 | `rl_kp/rl_kd`、`fixed_kp/fixed_kd`、`passive_kp/passive_kd`、`check_kd`、`safety_kd` | 长度 = `num_of_dofs`；轮子位置增益恒为 0，轮子只做速度控制 |
| 力矩/轮速限幅 | `base.yaml`：`torque_limits`；实机参数 `wheel_velocity_limit` | 逻辑力矩限幅；实机再按 23.5 N·m、MJCF `ctrlrange` 限幅，轮速默认 ±30 rad/s |
| 任务策略 | `policy/<robot>/<config_name>/config.yaml` + `model_name` 指向的 `policy.pt`/`policy.onnx` | `config_name` 默认 `robot_lab`；文件缺失即加载失败并退回被动 |
| 观测契约 | `observations`、`observations_history`、`observations_history_priority`、`clip_obs`、`expected_policy_input_dim` | 加载前校验输入维度与历史帧布局，不匹配拒绝启动 |
| 动作契约 | `expected_num_actions`、`action_scale`、`clip_actions_lower/upper`、`wheel_indices` | 腿 DOF 解释为位置增量；`wheel_indices` 标记的 DOF 解释为速度目标（rad/s） |
| 相位契约 | `gait_clock`（首选）或 `cycle_time`（回退） | 有 `gait_clock` 按命令驱动时钟推进；无则回退 episode-time 正弦，并在日志打出 WARNING |
| 默认姿态 | `base.yaml`：`default_dof_pos` | 起立终点、动作零点、观测零点 |

四款机器人的当前取值：

| robot | DOF | 观测 / 策略输入 | 轮子 | 相位 |
|---|---|---|---|---|
| atdog | 16 | 57 / 57（无历史帧，ONNX 推理） | 4（`wheel_indices=[12..15]`） | episode-time 正弦 |
| atdog2 | 12 | 47×6 / 282（HIM 历史帧） | 无 | `gait_clock` 0.5 s |
| atdog3 | 12 | 45 / 45（无历史帧） | 无 | 无 |
| dog_w1 | 16 | 59×6 / 354（HIM 历史帧） | 4（`wheel_indices=[12..15]`） | `gait_clock` command_reset，0.5 s |

### 3. 实机契约

- 入口：`rl_real_atdog`（LoopFunc 线程，独立运行）；`rl_real_atdog2`、`rl_real_atdog3`、`rl_real_dog_w1`（ROS 节点）。
- 严格串行：键盘/遥控读取与状态机、控制、推理在同一执行序列，禁止在回调里直接改 `robot_state`。
- 下行：腿 `q, dq, tau, kp, kd`（下位机执行 PD）；dog_w1 轮子 `rad, omega, torque, kp, kd`（`dog_w1_hardware::Write`）。
- 上行：`q / dq / tau_est` + IMU 四元数、角速度（机体系）、加速度；全部做 `isfinite` 检查，非有限值一律拒绝。
- dog_w1 映射：策略腿序固定 FR/FL/RR/RL，`hardware_leg_order`（默认 `[0,1,2,3]`）把策略腿映射到下位机 leg 索引，四个轮子跟随所在腿；`imu_source` 可选 `serial`（atdog2 串口 IMU）或 `leg`（atdog USB 回包 IMU）。代码不能自动识别左右腿，必须按实际接线配置。
- 轮子控制只有速度环：`kd×(dq_target − omega)`，位置目标 `q=0`、`kp=0`。原驻车弹簧链路（`brake_*`：`clamp(K·e, ±8) − D·ω̂`，含死区、力矩斜率、锁存）已从参数、`ApplyWheelBrake`、实机/仿真调用点与测试中删除，不得以任何名称重新引入。
- 上层命令：`/robot_move_cmd`（`robot_msgs/msg/Cmd`），mode=0 键盘、mode=1 起立、mode=2 策略，vx/vy/vz 对应前进/横移/偏航；`remote_timeout` 默认 0.5 s，超时速度归零。dog_w1 的 `wheel_vel` 不得覆盖策略四轮输出。
- 失败处理：驱动错误、反馈丢失、命令非有限值 → 发零轮速 + 腿阻尼，停定时器并退出。

### 4. 仿真契约

#### 4.1 sim2sim（`mujoco_ros2_control`）

```bash
ros2 launch rl_sar sim2sim_ros2_control.launch.py robot_name:=<robot> [scene_name:=scene] [headless:=true] [keyboard:=false]
```

- launch 按 `base.yaml` 的 `joint_names`、`dt` 生成 `ros2_control` 标签与 `update_rate`；控制器 `rl_sar/RLSimController` 只经 `<joint>/{effort,position,velocity}` 与 `imu/{orientation.*,angular_velocity.*,linear_acceleration.*}` 交互，不读 `mjData`。
- 输入话题：`/cmd_vel`（`geometry_msgs/Twist`）与 `/rl_sim/keyboard`（`std_msgs/String`），可在 `src/rl_sar/config/sim2sim_ros2_control.yaml` 改。
- 反馈：进入 `RLFSMStateRLLocomotion` 后按 0.5 s 节流输出 `RL Controller [<config_name>] x: y: yaw:`。FSM 里的 `\r` 刷新型输出只适用于终端，`ros2 launch` 会 pipe 子进程 stdout 且只显示换行结尾的行，因此 sim2sim 的速度反馈必须走 ROS logger。

#### 4.2 独立 MuJoCo（`rl_sim_mujoco`）

- 该入口直接按 `mj_data->sensordata` 索引，契约：`jointpos`/`jointvel`/`jointactuatorfrc` 每组各含 `num_of_dofs` 个、顺序与 `joint_mapping` 一致，IMU 的 5 个传感器排在其后，即 `q[i] / dq[i+N] / tau[i+2N]`，IMU 从 `3N` 开始。
- dog_w1（N=16）此前每组只有 12 个腿关节，导致轮子与 IMU 全部错位；现已补齐四个轮关节传感器，`nsensor=53`、`nsensordata=64`、IMU 起始地址 48。
- 新增机器人或新增 DOF 时必须同步补 MJCF 传感器定义，否则只能走 sim2sim（sim2sim 不依赖 `sensordata` 布局）。

### 5. 输入、状态与日志契约

- 按键：`0` 起立、`1` RL locomotion、`2`–`8` FSM 技能、`9` 趴下、`P` 被动；`W/S/A/D/Q/E` 以 0.1 步长增减 vx/vy/yaw，空格速度归零。
- 状态集：atdog = passive/getup/getdown/locomotion/stairs/sand/bar；atdog2 另加 slope/bridge/check；atdog3 另加 slope/bridge（无 check）；dog_w1 = passive/getup/getdown/check/locomotion。
- 日志：`[FSM] Switch from A to B`、`当前关节角:...`、`<描述> completed` 插值进度、`RL Controller [<config_name>] x: y: yaw:`；实机为终端原地刷新，sim2sim 为 ROS logger。

### 6. 策略文件现状

| robot | 可用任务 | 缺失 |
|---|---|---|
| atdog | robot_lab（ONNX） | stairs、sand、bar 只有 `config.yaml`，模型文件不存在 |
| atdog2 | robot_lab、bar、sand、slope、stairs | bridge |
| atdog3 | robot_lab、bar、bridge、sand、slope、stairs | —— |
| dog_w1 | robot_lab（TorchScript + ONNX） | —— |

### 7. 已移除能力（禁止回归）

- 轮子驻车弹簧（`brake_translation_threshold`、`brake_yaw_threshold`、`brake_stiffness`、`brake_damping`、`brake_effort_limit`、`brake_deadband`、`brake_slew_rate`、`brake_stop_velocity`、`brake_dq_alpha` 及 `ApplyWheelBrake`、`wheel_brake_*` 成员、实机/仿真调用点与测试）。
- Gazebo 仿真 `rl_sim`、其头文件/launch/world/专用配置/示例/下载脚本与 Docker 依赖。
- ROS1 构建分支、启动文件与串口库旧打包接口。

## 二、构建与运行

ROS2（实机入口 + sim2sim 控制器）：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select rl_sar dog_w1_description
source install/setup.bash
ros2 run rl_sar rl_real_atdog2
# 其他实机入口：rl_real_atdog / rl_real_atdog3 / rl_real_dog_w1
```

完整重建（含 `mujoco_ros2_control` 与各 `*_description`）：

```bash
colcon build --symlink-install --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
```

独立 MuJoCo 仿真（不装 ROS2 也可用 cmake 路径）：

```bash
./build.sh -mj
./cmake_build/bin/rl_sim_mujoco atdog2 scene
# 机器人：atdog / atdog2 / atdog3 / dog_w1
# 场景：scene / scene_terrain；atdog2、atdog3 另有 scene_tag；dog_w1 只有 scene
```

ROS2 构建中的独立 MuJoCo 需要显式打开：`-DUSE_MUJOCO=ON`；再叠加 ROS2 相机/速度/AprilTag 桥接：

```bash
cmake -S src/rl_sar -B cmake_build -DUSE_CMAKE=ON -DUSE_MUJOCO=ON -DMUJOCO_ROS2=ON
cmake --build cmake_build -j2
AT_MUJOCO_ROS2=1 ./cmake_build/bin/rl_sim_mujoco atdog2 scene_tag
```

`./build.sh -m` 仅构建公共库；实机入口需要 ROS2 构建。其余遥控与 AprilTag 说明见 `remote.md`、`src/apriltag_localization/teach.md`。

## 三、清理范围（2026-11-21 历史记录）

保留 ATDog / ATDog2 / ATDog3 的 MuJoCo 仿真、ROS2 实机入口、状态机、全部动作及切换、URDF/MJCF/网格、现有策略与轨迹，以及公共推理库、TorchScript/ONNX、步态时钟、键盘与手柄、遥控、AprilTag 接口、动作数据加载、CSV、绘图、执行器网络及转换脚本、测试和第三方 SDK。

删除 Gazebo 控制程序 `rl_sim` 及其world、专用配置、示例、下载脚本与 Docker 依赖；删除 ROS1 构建分支与串口库旧打包接口；模型库仅保留 ATDog 系列和共享场景资源；构建统一走 ROS2 colcon。补齐三个地形场景缺失的 `unitree_hfield.png`；`obstacle_game` 的 launch 目录在清理前已删除，安装规则允许目录不存在。

FSM、策略文件与原机器人几何/动力学未修改；公共控制代码只改过一处过时坐标系注释。

## 四、验证与限制

2026-12-05：

- dog_w1 MJCF 补齐四个轮关节的 `jointpos/jointvel/jointactuatorfrc`，MuJoCo 3.2.7 原生加载 `scene.xml` 通过（`nq=23`、`nu=16`、`nsensor=53`、`nsensordata=64`、IMU 起始地址 48），`dog_w1_description` 已重新安装。
- sim2sim 无头实测 `robot_name:=dog_w1`：起立、进入策略、`/cmd_vel` 下发后日志出现 `RL Controller [robot_lab] x:0.20 y:0.00 yaw:0.10`。
- 轮子驻车弹簧删除核实：源码、参数、测试中已无 `brake_*` / `ApplyWheelBrake` / `wheel_brake_*` 残留；`rl_sar` 编译通过。

2026-11-21 历史验证：9 个包编译与安装通过（含三个 ATDog 实机入口）；独立 MuJoCo、带 ROS2 桥接的 MuJoCo、串口库独立构建通过；8 个 ATDog 场景经 MuJoCo 原生加载器通过；XML/URDF/Python/Shell 语法检查与步态时钟测试通过；对保留文件做 SHA256 对比，FSM、策略、原 MJCF、URDF、网格一致；验证产物在 `/tmp/atdog-cleanup-*`，未启动实机或交互仿真窗口。

限制：

- 未在实机上运行或驱动电机；dog_w1 下位机轮速环增益、实机步态稳定性未验证。
- `install/` 可能残留清理前的旧目标（如 `rl_sim`、其他机器人入口），以源码 `src/` 与本次构建结果为准，需要干净重建时另行处理。
- 缺失策略文件的状态无法部署，必须先补齐模型。
- 只清理工作区源码与引用，未卸载系统软件，未修改 Git 历史；第三方 SDK 的历史变更日志保留原文。
| 按键 | 功能 | 策略目录 |
|---|---|---|
| 0 | 站立 | — |
| 1 | 默认行走 | robot_lab |
| 2 | 沙地 | sand |
| 3 | 独木桥 | bridge |
| 4 | 沟壑 | gap |
| 5 | 梅花桩 | stones |
| 6 | 轮胎 | tires |
| 7 | 矮墙 | wall |
| 8 | 斜坡 | slope |
| 9 | 横杆 | bar |