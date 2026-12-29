# dog_w1 ros2_control sim2sim

## 雷达定位闭环

`sim2sim_ros2_control.launch.py` 的 `localization_source` 默认为 `sim`，使用仿真位姿。指定 `stones` 或 `gap` 时需由外部定位节点提供对应里程计，失效时退出障碍策略。独立 MuJoCo 程序的 `--lio` 则直接生成仿真雷达和 IMU 数据，联调步骤和实际结果见[闭环验收记录](../artifacts/dog_w1_lio/REPORT.md)。


实机入口与硬件映射见 [dog_w1 实机部署](dog_w1_real.md)。

## 启动

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to rl_sar dog_w1_description
source install/setup.bash
ros2 launch rl_sar sim2sim_ros2_control.launch.py robot_name:=dog_w1 scene_name:=scene
```

## 固定六桩残差策略（Residual）

所有出生点共用 `scene.xml`，朝向 +X。`scene` 对应启动区 1，`scene_gap` 对应沟前平台，`scene_stone`（兼容 `scene_stones`）对应梅花桩起台。起台中心为 (3.18, 1.90)，在策略坐标系中 x = 0.20 m。单独复测六桩可运行

```bash
ros2 launch rl_sar sim2sim_ros2_control.launch.py robot_name:=dog_w1 scene_name:=scene_stone
```

按 `0` 起立，站稳后按 `5`，确认加载 `policy/dog_w1/stones/policy.pt` 后按 `W`。控制器只在 `x > 0.05`、`|y| < 0.1`、`|yaw| < 0.1` 时推进里程。空格清零轮速并暂停，悬腿时暂停可能失稳。按 `0` 退出策略回站立。

模型和元数据取自 `AT_robot_lab/logs/rsl_rl/atdog_dog_w1_stones_ppo/2026-12-28_19-40-55_fixed_residual/exported/`，对应 `model_3400.pt`。TorchScript 内置 86 × 24 静态高程图和六个桩心，栅格分辨率为 0.05 m。两端共用以下输入顺序。

| 输入 | 形状 | 约定 |
| --- | --- | --- |
| `obs_history` | [1, 354] | 六帧本体历史，从旧到新。直行和停车时相位固定为 [0, 1] |
| `map_pose` | [1, 5] | 机身 x、y、z（m）、cos(yaw)、sin(yaw)。仿真从 `/simulator/floating_base_state` 减去策略原点偏移 (2.98, 1.90)，地面 z = 0 |
| `single_target` | [1, 8] | FL、FR、RL、RR 独热码，机身航向系相对落点 x、y、z，有效位。无目标时全零 |

控制器每 5 ms 更新轮端阻抗和载荷分配，每 4 步推理一次。16 维网络输出用于修正腿关节位置和轮速，残差限幅分别为 ±0.015 rad 和 ±0.2 rad/s。参考速度为 0.22 m/s。MuJoCo 按关节和机身状态重建轮心、雅可比矩阵和重力补偿，不读取接触力。16 步计划按参考里程和固定 12 帧等待推进，终台自动停车。

沿用训练工作区 `stones_residual.py` 的落点和换步表。部署端按三轮支撑重新标定移重、阻抗和预压。在 MuJoCo 中，起台前段额外提高机身参考 22 mm，参考里程从 0.80 m 到 1.00 m 时线性退回。共桩时，同侧轮心纵向距离小于 190 mm 会触发反向补偿，单轮修正量上限 25 mm。步序和目标表保持不变，终台机身参考 x 为 2.97 m。

移重命令随摆动进度平滑变化，200 Hz 一阶滤波系数为 0.16。对支撑轮，先由重力补偿和阻抗误差估计可用的竖向载荷，再分别限制前后、左右两个分力。控制器不使用接触传感器或仿真器的接触状态。

| 执行参数 | 梅花桩当前值 |
| --- | --- |
| 参考速度 | 0.22 m/s |
| 前轮、后轮摆动高度参考增量 | 68、55 mm |
| 后轮起步横移、左后轮登台附加横移 | 40、8 mm |
| 摆动窗口内前轮、后轮附加横移 | 24、44 mm |
| 轮端阻抗刚度 X、Y、Z | 1000、930、1425 N/m |
| 竖向速度反馈增益 | 10.5 N·s/m |
| 交接、前轮摆动、后轮摆动的预压参考 | 27、25.5、28 N |
| 水平分力单轴上限 | 估计竖向载荷的 30% |

独立动力学验收复用同一个程序。梅花桩使用 `ros2 run rl_sar dog_w1_gap --stones 1`，沟壑使用 `ros2 run rl_sar dog_w1_gap 1`。梅花桩按 500 Hz 核查 16 个指令窗口内的三只指定支撑轮，任一物理步失载即失败。给定轨迹文件时，额外保存 `.support.csv`，时刻对应积分起点。支撑力只用于验收。雷达闭环的原始里程计和策略输入分别记录在 `.odom.csv` 和 `.pose.csv`。详见[三轮支撑与横向定位验收](../artifacts/dog_w1_tripod/REPORT.md)。

同终端按 `0` 起立，站稳后按 `1` 默认 walk（robot_lab）、`2` sand、`3` bridge、`4` gap、`5` stones、`6` tires、`7` wall、`8` slope、`9` bar。策略间可直接切换，切换时重新加载模型并清零速度指令。其他可用策略使用单输入 HIM。站立时按 `K` 自检，`L` 趴下，`P` 被动模式。`W/S` 前后、`A/D` 横移、`Q/E` 转向，空格归零。

仿真默认实时运行。可加 `sim_speed_factor:=0.5` 或 `sim_speed_factor:=0.25` 减速，`headless:=true` 关闭窗口，`keyboard:=false` 关闭终端键盘。自动化测试可向 `/rl_sim/keyboard` 发布 `std_msgs/msg/String` 按键。

## 可选雷达栅格显示

内置 MID-360 插件默认关闭。加 `lidar:=true` 可查看雷达栅格，再加 `show_grid:=false` 可保留话题并隐藏色块。无界面模式不绘制色块。插件发布的 `/dog_w1/stones_elevation` 和 `/dog_w1/lidar_elevation` 只用于调试，固定六桩控制器不订阅这两路消息。

## 控制链路

控制链路为 `mujoco_ros2_control/MujocoSystemInterface → controller_manager → rl_sar/RLSimController → effort interfaces`。
关节顺序为 FR、FL、RR、RL 各 hip/thigh/calf，共 12 个腿关节，随后是 FR、FL、RR、RL 四个 foot 轮关节。
dog_w1 的仿真控制器管理器以 500 Hz 刷新腿部位置和轮速的比例微分控制（PD）力矩。状态机仍按 0.005 秒调度，普通 HIM 和梅花桩网络的推理周期均为 0.02 秒，梅花桩执行器周期为 0.005 秒。起立或切入普通策略时，用 0.25 秒平滑混合新旧 PD 对当前关节状态的响应。按 `P` 进入被动模式时取消过渡。

首次进入普通 HIM 时，用当前姿态和关节反馈填满六帧历史。普通 HIM 间直接切换时保留本体历史和上一帧动作，速度指令仍按原逻辑清零。

## 普通行走策略的导出模型

使用训练目录：

```
/home/zhangjiayi/RL/AT_robot_lab/logs/rsl_rl/atdog_dog_w1_flat_him/2026-11-24_04-37-31/exported/
```

将 `policy.pt`、`policy.onnx` 和 `policy_metadata.json` 复制到 `policy/dog_w1/robot_lab/`，默认运行 TorchScript。`source.json` 记录来源；没有重新导出或修改网络权重。
这套导出为 HIM，不等同于普通 PPO 配置中直接接单帧观测的 actor。

## 普通行走策略的 Actor 和 Critic 接口

以下索引均为从 0 开始、右端不含的切片。当前导出 metadata 与训练 `flat_env_cfg.py`、`agents/rsl_rl_him_cfg.py` 一致。

| Actor 单帧项 | 切片 | 维数 | 处理 |
|---|---|---|---|
| phase | [0,2) | 2 | sin/cos 相位 |
| base_ang_vel | [2,5) | 3 | 机体系角速度 × 0.25 |
| projected_gravity | [5,8) | 3 | 世界向下单位向量转换到机体系 |
| velocity_commands | [8,11) | 3 | vx、vy、wz，scale=1 |
| joint_pos | [11,27) | 16 | 减默认关节角，四个轮角置零 |
| joint_vel | [27,43) | 16 | 关节速度 × 0.05 |
| actions | [43,59) | 16 | 上一次原始策略输出 |

导出策略输入为 `[batch,354]`，即 6 帧 × 59，按最旧到当前拼接。输出为 `[batch,16]`。

HIM 内部：

- 历史估计器：354 → 128 → 64 → 19，隐藏层 ELU；19 = 3 维估计线速度 + 16 维 latent，latent 做 L2 归一化。
- actor MLP：78 → 512 → 256 → 128 → 16，隐藏层 ELU；78 = 当前帧 59 + 估计速度 3 + latent 16。
- critic MLP：62 → 512 → 256 → 128 → 1，隐藏层 ELU，输出状态价值。
- 训练 teacher encoder 输入 57 维，57 → 128 → 64 → 16；teacher 特征取角速度、重力、位置、速度、动作、机身线速度，不含命令和相位。
- 部署时只运行导出策略内的 estimator + actor，不需要 critic、teacher 或真实机身线速度。

| Critic 项 | 切片 | 维数 |
|---|---|---|
| base_lin_vel | [0,3) | 3 |
| base_ang_vel | [3,6) | 3 |
| projected_gravity | [6,9) | 3 |
| velocity_commands | [9,12) | 3 |
| joint_pos | [12,28) | 16 |
| joint_vel | [28,44) | 16 |
| actions | [44,60) | 16 |
| phase | [60,62) | 2 |

## 动作与相位

前 12 个输出转换为 `default_angle + action_scale × action`：hip scale=0.125，thigh/calf scale=0.25；腿关节 KP=25、KD=0.5。
后 4 个输出转换为 `wheel_velocity = action × 5`，轮关节 KP=0、KD=0.8。
默认 thigh 角为 FR/RR=-0.8，FL/RL=+0.8；其余关节角为零。最终力矩限制为 ±23.5 Nm。
不将连续轮角传入位置观测，不对轮子做位置锁定。

普通 HIM 相位按训练 `DogW1Phase` 实现：平移命令模长 ≥0.05 或 |wz|≥0.05 时，每个策略周期在构造观测前推进 `0.02/0.5`；停止时立即归零，相位观测为 `[0,1]`。不使用 atdog2 的迟滞/双支撑停步规则。

## 模型与验证范围

原 dog_w1 MJCF 只有 12 个腿电机，四个轮子是被动关节。本次添加四个轮电机，移除轮子原来额外的 damping=2，并保留轮速 PD；电机与关节力矩限幅调整为 23.5 Nm。初始机身高度设为训练的 0.35 m，关节 state interface 的 initial_value 设为训练默认角；关闭机器人内部自碰撞以匹配训练。启动时将展示 URDF 的固定 world_to_base 改为浮动连接，并启用 `/simulator/floating_base_state` 用于检查机身状态。

训练使用带 1–2 个物理步延迟的腿电机和方向相关的实测摩擦模型。当前 MuJoCo 关节已对齐为 `armature=0`、`damping=0.011`、`frictionloss=0.23`（对应训练 `armature=null` 与 `friction_a≈0.011 / friction_b≈0.23`），轮速环 KD 与腿 KP 均取自训练值；尚未复现训练的随机延迟与非对称摩擦。接口、网络和控制周期一致不代表跨引擎动态完全一致，步态表现仍需在可视化中检查。

验证包括现有机器人回归、354→16 的真实模型推理、估计器与 actor 层尺寸、轮角掩码、腿/轮动作缩放、轮速 PD，以及相位起停/纯转向行为。描述测试同时加载四种机器人的 MJCF，核对关节和 IMU，并确认 dog_w1 的 16 个关节均有电机。

六桩测试使用合成里程计验证三输入推理、航向变换、相位、里程换步和失效退出。场景描述测试核对两个场地与导出元数据的桩顶坐标。可在构建后运行

```bash
ctest --test-dir build/rl_sar -R test_rl_sim_controller --output-on-failure
python3 src/rl_sar/test/test_sim2sim_description.py
```

## 第 2400 轮六桩仿真复测

以下为旧版 1.2 m 平台的历史数据。无界面、实时、未开启雷达插件，两个场景各运行一次，按顺序发送 `0`、`5`、`W`。下表记录相对起台中心的终点位置，以及前进指令发出后的最低机身高度与最大横向偏移。

| 场景 | 终点 x | 最低 z | 最大绝对横移 |
| --- | --- | --- | --- |
| `scene_stones` | 3.045 m | 0.434 m | 0.098 m |
| `scene` | 3.046 m | 0.433 m | 0.098 m |

两次均驶入终台，结束时前向速度绝对值小于 0.001 m/s。此处只检查整程轨迹、停车和历史相位，未统计 Isaac Lab 的逐轮严格合格率。

## 普通行走策略历史记录

构建通过，8 项 C++ 测试与四机器人描述/MJCF 检查通过。无界面 ros2_control 联调中，joint_state_broadcaster 与 rl_sim_controller 均激活，16 个关节持续发布状态，真实 HIM 模型成功加载并响应前进、转向命令。

**动态步态尚未通过：前进/转向测试后出现侧翻。** 对齐初始角度、基座高度和自碰撞设置后，起立阶段机身约 0.27 m，但策略静止阶段已出现俯仰偏差，最终运动阶段仍失稳。因此目前交付的是可运行、可复查的 sim2sim 接口与模型适配，不能宣称已稳定行走。后续应检查 MJCF 几何/惯量、接触参数，以及训练电机延迟、实测摩擦和轮子隐式速度驱动与 MuJoCo effort PD 的动态差异，不宜仅修改网络输入尺度来掩盖物理偏差。
