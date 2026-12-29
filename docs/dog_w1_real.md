# dog_w1 实机部署

入口为 `src/rl_sar/src/rl_real_dog_w1.cpp`，可执行文件为 `rl_real_dog_w1`。
参考 atdog 的 12 腿关节 + 4 轮协议，以及 atdog2 的串口 IMU 和 `robot_move_cmd` 通信。
复用 `policy/dog_w1/robot_lab` 下的 HIM 导出模型、354 维历史输入、16 维动作、dog_w1 FSM 和 command-reset 相位。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to rl_sar obstacle_game
source install/setup.bash
ros2 launch obstacle_game real_dog_w1.launch.py
```

## 外部激光惯性定位（LiDAR-Inertial Odometry）

先用 dogdingwei 加载对应的现场先验地图，检查诊断为 NORMAL、未锁存故障且位于起台包络内。两种模式默认关闭，`direct_gap` 与 `direct_stones` 互斥。仅在仿真完成过闭环测试，实机需另行标定外参并验证延迟和定位精度。

| 任务 | 定位启动参数 | 定位话题 | 参考系 | 按键 |
| --- | --- | --- | --- | --- |
| 沟壑 | `course:=gap` | `/dog_w1/gap_odom` | `gap_start → base` | 4 |
| 梅花桩 | `course:=stones` | `/dog_w1/stones_odom` | `stones_start → base` | 5 |

两路均为 200 Hz 目标频率的 `nav_msgs/msg/Odometry`。机身线速度与角速度均使用机身坐标，部署端补偿从估计时间到当前控制拍的运动。超前超过 2 ms、数据年龄或接收间隔超过 20 ms 时拒绝。策略运行中定位失效将撤销轮速并请求回站立，悬腿时仍有失稳风险。

### 沟壑

```bash
ros2 launch obstacle_game real_dog_w1.launch.py direct_gap:=true
```

起立站稳后按 `4`，再按 `W` 进入跨沟序列。以黄色启动区 2 中心地面投影为原点，+X 朝对岸，无额外 X 偏置。平台顶高 0.36 m，沟沿 X 为 0.40、0.76 m。使用[第 600 轮沟壑策略](../policy/dog_w1/gap/README.md)。

## 固定六桩残差模式（Residual）

默认关闭。使用以下启动命令启用按键 `5`，启动时会在打开硬件驱动前验证六桩和普通行走两个模型。

```bash
ros2 launch obstacle_game real_dog_w1.launch.py direct_stones:=true
```

`policy/dog_w1/stones/policy.pt` 是第 3400 轮导出模型。新版仅在仿真中验收，未验证实机。详见[三输入与执行参数](dog_w1_sim2sim.md#固定六桩残差策略residual)。模型内置固定地图和桩心，不能根据现场点云修正桩位。地面为 z = 0，起台、桩顶、终台均为 z = 0.20 m，桩顶边长为 0.20 m。外部定位 `stones_start` 以起台中心为水平原点，x 向前、y 向左。控制器将 x 加 0.20 m 转入策略坐标，发布端不要重复加偏移。策略坐标中，两端平台边长均为 0.80 m，中心 x 为 0.20 m 和 2.90 m，六桩中心依次为 (0.8, 0.2)、(1.1, −0.2)、(1.4, 0.2)、(1.7, −0.2)、(2.0, 0.2)、(2.3, −0.2) m。

除电机和惯性测量单元（IMU）反馈外，还需外部节点持续发布以下数据。部署程序不提供实机定位，也不需要轮载采集，不订阅 `/dog_w1/stones_elevation` 或 `/dog_w1/wheel_loads`。

| 话题 | 类型 | 约定 |
| --- | --- | --- |
| `/dog_w1/stones_odom` | `nav_msgs/msg/Odometry` | `header.frame_id=stones_start`。提供已补偿安装外参的机身原点位姿、单位四元数和机体系线速度。时间戳最多提前 2 ms，超过 20 ms 过期 |

按 `0` 起立，在起台中心对正桩列并站稳后按 `5`。定位或机身状态无效时无法进入，运行中失效时当帧清零速度目标并请求回站立。轮心、雅可比矩阵和重力补偿由本机 MJCF 与关节、机身状态计算，换步只按参考里程和固定 12 帧等待推进。

按 `W` 开始按 0.22 m/s 的参考速度过桩。仅当 `x > 0.05`、`|y| < 0.1`、`|yaw| < 0.1` 时推进里程。空格清零轮速并暂停，悬腿时暂停可能失稳。按 `0` 退出策略。普通行走使用按键 `1`，六桩模式不会自动识别平地或切换策略。

同终端按 `0` 起立，站稳后按 `1` 默认 walk（robot_lab）、`2` sand、`3` bridge、`4` gap、`5` stones、`6` tires、`7` wall、`8` slope、`9` bar。策略间可直接切换，切换时重新加载模型并清零速度指令。站立时按 `K` 自检，`L` 趴下，`P` 被动模式。`W/S` 前后、`A/D` 横移、`Q/E` 转向，空格归零。
初始为被动模式，策略推理要求有效的电机和 IMU 反馈。

## IMU 与硬件腿序

默认 `imu_source:=serial`，使用 atdog2 的 `IMUDriver`。使用 atdog 的 USB 回包 IMU 时：

```bash
ros2 run rl_sar rl_real_dog_w1 --ros-args -p imu_source:=leg
```

策略腿序固定为 FR、FL、RR、RL。`hardware_leg_order` 表示这四条策略腿各自对应的 USB 协议 leg 索引，默认 `[0,1,2,3]`，保持 atdog 当前代码的直通行为。
若下位机实际 leg 顺序为 LF、RF、LH、RH，则使用：

```bash
ros2 run rl_sar rl_real_dog_w1 --ros-args -p 'hardware_leg_order:=[1,0,3,2]'
```

必须按实际下位机接线选择，代码不能从协议字段自动识别左右腿。映射同时用于反馈和目标，四个轮子也跟随所在腿映射，不再错误地把 wheel DOF 用除以 3 的方式解析。
当前保持驱动返回的关节正负方向与零点；由下位机提供与模型一致的关节空间数据。

## 腿与轮控制

腿关节和轮子均发送位置、速度、前馈力矩、KP 和 KD。六桩行进时腿部 KP = 25、KD = 0.5，轮子 KP = 0、KD = 0.8。下位机对增益的解释及实际响应仍需实机核对。
六桩轮速目标限制为 ±12 rad/s。硬件发送端另有 `wheel_velocity_limit` 限制，默认 ±30 rad/s。前馈力矩限制为 ±23.5 Nm。

串行 ROS executor 统一执行键盘、FSM、控制和推理，200 Hz 控制、每 4 次控制推理一次，避免多线程策略重载与状态读写竞争。
输入和模型输出检查非有限值；驱动报告电机错误或有效反馈读取失败时退出，发送零轮速/腿阻尼命令。退出时停用驱动控制。
底层现有 get_state 接口返回缓存，不提供每种传感器的新鲜度判定；硬件断链超时仍依赖底层通信/固件机制。

## 上层控制

兼容 atdog2 的 `/robot_move_cmd`（`robot_msgs/msg/Cmd`）：mode=0 键盘，mode=1 起立，mode=2 普通行走（等同按键 1，会切出六桩模式）；vx/vy/vz 对应前进、横移和偏航速度。
起立完成后再发送 mode=2；持续发布命令以保持速度，默认超过 0.5 秒没有收到新的非零 mode 命令会将速度归零（`remote_timeout` 参数）。
`wheel_vel` 不直接覆盖策略的四轮输出。

## 验证范围

实机程序已编译，离线测试覆盖真实模型推理、合成定位、里程换步、失效退出、硬件协议腿轮映射和轮速限幅。无测力流程尚未经过实机验证；未启动实机驱动或电机，尚未验证现场定位误差、下位机轮速环和实机过桩稳定性。
