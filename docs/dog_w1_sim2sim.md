# dog_w1 ros2_control sim2sim

另见 [Student 雷达栅格与双输入推理](dog_w1_student.md)。

实机入口与硬件映射见 [dog_w1 实机部署](dog_w1_real.md)。

## 启动

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select rl_sar dog_w1_description mujoco_ros2_control_plugins mujoco_ros2_control
source install/setup.bash
ros2 launch rl_sar sim2sim_ros2_control.launch.py robot_name:=dog_w1 scene_name:=scene
```

### 六桩学生复测

默认综合场地 `scene` 已采用与 `scene_stones` 相同的六桩布局，默认 `stones_residual:=true`，加载 `policy/dog_w1/stones_residual` 的固定六桩残差策略。如需单独测试六桩，可改用以下命令。

```bash
ros2 launch rl_sar sim2sim_ros2_control.launch.py robot_name:=dog_w1 scene_name:=scene_stones
```

残差模式只在本机临时目录生成一份 MJCF 副本，把机身出生点改到起点平台中心 `2.98 1.9 0.55`，原场景文件不变；实机的起台位置检查仍然保留。改用 `stones_residual:=false` 可回到旧的 708 维双历史学生 `policy/dog_w1/stones`。

按 `0` 起立，站稳后按 `5`，待高程图、起台定位和轮载均有效后再按 `W` 或给大于 0.05 m/s 的纯前进指令。残差模式只接受 `x>0.05` 且 `|y|<0.1`、`|yaw|<0.1` 的直行指令，其他指令下轮速目标为零且不推进里程。空格暂停并清零轮速目标，按 `0` 回到站立。悬腿时暂停无法保证平衡。

残差策略输入为 `[1,354]` 六帧本体历史、`[1,4,96,64]` 基座航向系局部高程图（四通道为相对机身高度、有效位、置信度、边缘分；内置旧 MID-360 48×48 栅格由控制器转换并标记未知格）、`[1,6,3]` 固定桩心（来自导出元数据 `fixed_tops_m`）和 `[1,8]` 当前单步落点（FL、FR、RL、RR 掩码与 x、y、z、valid），输出 16 维残差动作。控制器在 200 Hz 电机步运行，每 4 步推理一次；仿真端用同一份 MJCF 重建轮心、雅可比与四轮接触力，实机改为订阅外部轮载。16 步顺序为 FL、FR、RL、RR 轮换落点，目标变化需落稳后换步。

残差模式需在起始平台对正桩列后启动；仿真默认使用内置 MID-360 插件生成高程图，实机或外部建图端可发布 `/dog_w1/stones_elevation`（`32FC4`、96×64、`header.frame_id=base_yaw_forward_left_up`）。

旧 708 维学生说明保留如下：按 `0` 起立，站稳后按 `5` 清除旧速度请求，再按 `W` 或给大于 0.05 m/s 的前进指令。控制器把直行前进请求设为 0.39 m/s，后退、横移和转向可使用平地分支，学生直接输出 16 个电机目标。

按键 5 默认使用 `policy/dog_w1/stones_residual/`，设置 `stones_residual:=false` 时使用 `policy/dog_w1/stones/`；旁路节点仍读取 `stones`。

同终端按 `0` 起立，站稳后按 `1` 默认 walk（robot_lab）、`2` sand、`3` bridge、`4` gap、`5` stones、`6` tires、`7` wall、`8` slope、`9` bar。策略间可直接切换，切换时重新加载模型并清零速度指令。仅 gap 和 stones 需要雷达栅格，其他目录使用单输入 HIM。沟壑模型为[仿真实验版本](../policy/dog_w1/gap/README.md)。站立时按 `K` 自检，`L` 趴下，`P` 被动模式。`W/S` 前后、`A/D` 横移、`Q/E` 转向，空格归零。
梅花桩反馈测试可加 `sim_speed_factor:=0.5`，让仿真以半速运行，为雷达扫描与推理留出时间。默认 `1.0`，也支持 `0.25`。无界面可加 `headless:=true`；无人值守运行加 `keyboard:=false`。

## 雷达栅格显示

启动后，MuJoCo 窗口默认显示内置雷达插件发往 `/dog_w1/lidar_elevation` 的 48×48 栅格，不用先切换策略。每格间距 5 cm，随机身航向旋转。颜色按相对雷达中心高度从蓝色（−0.65 m 及以下）过渡到橙色（−0.15 m 及以上）。色块中心比测得的高程抬高 1.2 cm，减少地表遮挡。未知格不绘制，低于地表的回波也可能被遮挡。

加 `show_grid:=false` 可隐藏色块并保留雷达数据。`headless:=true` 时不生成色块。`lidar:=false` 会关闭内置雷达和显示，外部建图消息仍可供控制器使用。

![MuJoCo 梅花桩起点的雷达栅格](dog_w1_grid.png)

## 控制链路

控制链路为 `mujoco_ros2_control/MujocoSystemInterface → controller_manager → rl_sar/RLSimController → effort interfaces`。
关节顺序为 FR、FL、RR、RL 各 hip/thigh/calf，共 12 个腿关节，随后是 FR、FL、RR、RL 四个 foot 轮关节。
dog_w1 的仿真控制器管理器以 500 Hz 刷新腿部位置和轮速的比例微分控制（PD）力矩。状态机仍按 0.005 秒调度，普通 HIM 策略周期为 0.02 秒，梅花桩为 0.005 秒。起立或切入普通策略时，用 0.25 秒平滑混合新旧 PD 对当前关节状态的响应。按 `P` 进入被动模式时取消过渡。

首次进入普通 HIM 时，用当前姿态和关节反馈填满六帧历史。普通 HIM 间直接切换时保留本体历史和上一帧动作，速度指令仍按原逻辑清零。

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

普通 HIM 相位按训练 `DogW1Phase` 实现：平移命令模长 ≥0.05 或 |wz|≥0.05 时，每个策略周期在构造观测前推进 `0.02/0.5`；停止时立即归零，相位观测为 `[0,1]`。不使用 atdog2 的迟滞/双支撑停步规则。

## 模型与验证范围

原 dog_w1 MJCF 只有 12 个腿电机，四个轮子是被动关节。本次添加四个轮电机，移除轮子原来额外的 damping=2，并保留轮速 PD；电机与关节力矩限幅调整为 23.5 Nm。初始机身高度设为训练的 0.35 m，关节 state interface 的 initial_value 设为训练默认角；关闭机器人内部自碰撞以匹配训练。启动时将展示 URDF 的固定 world_to_base 改为浮动连接，并启用 `/simulator/floating_base_state` 用于检查机身状态。

训练使用带 1–2 个物理步延迟的腿电机和方向相关的实测摩擦模型。当前 MuJoCo 关节已对齐为 `armature=0`、`damping=0.011`、`frictionloss=0.23`（对应训练 `armature=null` 与 `friction_a≈0.011 / friction_b≈0.23`），轮速环 KD 与腿 KP 均取自训练值；尚未复现训练的随机延迟与非对称摩擦。接口、网络和控制周期一致不代表跨引擎动态完全一致，步态表现仍需在可视化中检查。

验证包括现有机器人回归、354→16 的真实模型推理、估计器与 actor 层尺寸、轮角掩码、腿/轮动作缩放、轮速 PD，以及相位起停/纯转向行为。描述测试同时加载四种机器人的 MJCF，核对关节和 IMU，并确认 dog_w1 的 16 个关节均有电机。

新增残差模式离线测试加载 `stones_residual/policy.pt`，用合成定位、四通道高程图和轮载检查四输入推理、换步目标、里程限幅以及传感器失效拒绝。无界面 `scene_stones` 联调中，残差策略从平台中心起立后按 `5`、`W` 可连续通过六桩并停在终点平台（x 约 0.04 m 至 3.02 m，机身高度保持约 0.44 m）；实机侧仅用合成传感器数据离线测试，未启动电机。旧学生结束判据对残差模式不生效，残差模式由内部里程限幅在终点自动停车。

```bash
colcon test --packages-select rl_sar --event-handlers console_direct+
colcon test-result --verbose
```

## 本次实测结果与待调项

构建通过，8 项 C++ 测试与四机器人描述/MJCF 检查通过。无界面 ros2_control 联调中，joint_state_broadcaster 与 rl_sim_controller 均激活，16 个关节持续发布状态，真实 HIM 模型成功加载并响应前进、转向命令。

**动态步态尚未通过：前进/转向测试后出现侧翻。** 对齐初始角度、基座高度和自碰撞设置后，起立阶段机身约 0.27 m，但策略静止阶段已出现俯仰偏差，最终运动阶段仍失稳。因此目前交付的是可运行、可复查的 sim2sim 接口与模型适配，不能宣称已稳定行走。后续应检查 MJCF 几何/惯量、接触参数，以及训练电机延迟、实测摩擦和轮子隐式速度驱动与 MuJoCo effort PD 的动态差异，不宜仅修改网络输入尺度来掩盖物理偏差。
