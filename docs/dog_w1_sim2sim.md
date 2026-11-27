# dog_w1 ros2_control sim2sim

实机入口与硬件映射见 [dog_w1 实机部署](dog_w1_real.md)。

## 启动

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select rl_sar dog_w1_description
source install/setup.bash
ros2 launch rl_sar sim2sim_ros2_control.launch.py robot_name:=dog_w1 scene_name:=scene
```

直接在同一终端按 `0`，等待约 2 秒起立，再按 `1` 进入策略。`W/S` 调整前后速度，`A/D` 调整横移，`Q/E` 调整转向，空格归零，`P` 被动模式，`9` 趴下。当前接入平地策略，未给其他技能键绑定未经验证的模型。
无界面可加 `headless:=true`；无人值守运行加 `keyboard:=false`。

控制链路为 `mujoco_ros2_control/MujocoSystemInterface → controller_manager → rl_sar/RLSimController → effort interfaces`。
关节顺序为 FR、FL、RR、RL 各 hip/thigh/calf，共 12 个腿关节，随后是 FR、FL、RR、RL 四个 foot 轮关节。
控制周期 0.005 秒，策略周期 0.02 秒，动作由位置 PD 和轮速 PD 转为力矩。

## 使用的导出模型

使用训练目录：

```
/home/zhangjiayi/RL/AT_robot_lab/logs/rsl_rl/atdog_dog_w1_flat_him/2026-11-24_04-37-31/exported/
```

将 `policy.pt`、`policy.onnx` 和 `policy_metadata.json` 复制到 `policy/dog_w1/robot_lab/`，默认运行 TorchScript。`source.json` 记录来源；没有重新导出或修改网络权重。
这套导出为 HIM，不等同于普通 PPO 配置中直接接单帧观测的 actor。

## Actor 和 critic 的接口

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

相位按训练 `DogW1Phase` 实现：平移命令模长 ≥0.05 或 |wz|≥0.05 时，每个策略周期在构造观测前推进 `0.02/0.5`；停止时立即归零，相位观测为 `[0,1]`。不使用 atdog2 的迟滞/双支撑停步规则。

## 模型与验证范围

原 dog_w1 MJCF 只有 12 个腿电机，四个轮子是被动关节。本次添加四个轮电机，移除轮子原来额外的 damping=2，并保留轮速 PD；电机与关节力矩限幅调整为 23.5 Nm。初始机身高度设为训练的 0.35 m，关节 state interface 的 initial_value 设为训练默认角；关闭机器人内部自碰撞以匹配训练。启动时将展示 URDF 的固定 world_to_base 改为浮动连接，并启用 `/simulator/floating_base_state` 用于检查机身状态。

训练使用带 1–2 个物理步延迟的腿电机和方向相关的实测摩擦模型。当前 MuJoCo 使用原有 armature、腿关节 damping/frictionloss 近似，尚未逐项复现训练的随机延迟与非对称摩擦；接口、网络和控制周期一致不代表跨引擎动态完全一致，步态表现仍需在可视化中检查。

验证包括现有机器人回归、354→16 的真实模型推理、估计器与 actor 层尺寸、轮角掩码、腿/轮动作缩放、轮速 PD，以及相位起停/纯转向行为。描述测试同时加载四种机器人的 MJCF，核对关节和 IMU，并确认 dog_w1 的 16 个关节均有电机。

```bash
colcon test --packages-select rl_sar --event-handlers console_direct+
colcon test-result --verbose
```

## 本次实测结果与待调项

构建通过，8 项 C++ 测试与四机器人描述/MJCF 检查通过。无界面 ros2_control 联调中，joint_state_broadcaster 与 rl_sim_controller 均激活，16 个关节持续发布状态，真实 HIM 模型成功加载并响应前进、转向命令。

**动态步态尚未通过：前进/转向测试后出现侧翻。** 对齐初始角度、基座高度和自碰撞设置后，起立阶段机身约 0.27 m，但策略静止阶段已出现俯仰偏差，最终运动阶段仍失稳。因此目前交付的是可运行、可复查的 sim2sim 接口与模型适配，不能宣称已稳定行走。后续应检查 MJCF 几何/惯量、接触参数，以及训练电机延迟、实测摩擦和轮子隐式速度驱动与 MuJoCo effort PD 的动态差异，不宜仅修改网络输入尺度来掩盖物理偏差。
