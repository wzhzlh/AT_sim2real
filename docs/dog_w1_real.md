# dog_w1 实机部署

另见 [Student 雷达栅格与双输入推理](dog_w1_student.md)。

入口为 `src/rl_sar/src/rl_real_dog_w1.cpp`，可执行文件为 `rl_real_dog_w1`。
参考 atdog 的 12 腿关节 + 4 轮协议，以及 atdog2 的串口 IMU 和 `robot_move_cmd` 通信。
复用 `policy/dog_w1/robot_lab` 下的 HIM 导出模型、354 维历史输入、16 维动作、dog_w1 FSM 和 command-reset 相位。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select rl_sar obstacle_game
source install/setup.bash
ros2 launch obstacle_game real_dog_w1.launch.py
```

**梅花桩按 5 即开始推进，零速度指令也会继续。空格仅清零指令，按 0 退出策略回站立。** 梅花桩直接接管电机步，进入时不使用普通策略的 0.25 秒混合。

同终端按 `0` 起立，站稳后按 `1` 默认 walk（robot_lab）、`2` sand、`3` bridge、`4` gap、`5` stones、`6` tires、`7` wall、`8` slope、`9` bar。策略间可直接切换，切换时重新加载模型并清零速度指令。仅 gap 和 stones 需要雷达栅格，其他目录使用单输入 HIM。当前缺少 gap 双输入权重，按 4 会提示并保持原状态。站立时按 `K` 自检，`L` 趴下，`P` 被动模式。`W/S` 前后、`A/D` 横移、`Q/E` 转向，空格归零。
启动先验证模型，再打开驱动；初始为被动模式，收到有效电机和 IMU 反馈后才执行 FSM。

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

12 个腿关节发送 q、dq、tau、KP、KD；下位机执行 PD。四个轮子发送 omega 和 torque。
`WheelTarget_t` 不包含 KP/KD，因此轮速闭环增益由下位机实现，不能通过该协议直接下发仿真中的 wheel KD=0.8。
轮速默认限制 ±30 rad/s，可通过 `wheel_velocity_limit` 参数调整。力矩前馈限制 ±23.5 Nm。

串行 ROS executor 统一执行键盘、FSM、控制和推理，200 Hz 控制、每 4 次控制推理一次，避免多线程策略重载与状态读写竞争。
输入和模型输出检查非有限值；驱动报告电机错误或有效反馈读取失败时退出，发送零轮速/腿阻尼命令。退出时停用驱动控制。
底层现有 get_state 接口返回缓存，不提供每种传感器的新鲜度判定；硬件断链超时仍依赖底层通信/固件机制。

## 上层控制

兼容 atdog2 的 `/robot_move_cmd`（`robot_msgs/msg/Cmd`）：mode=0 键盘，mode=1 起立，mode=2 策略；vx/vy/vz 对应前进、横移和偏航速度。
起立完成后再发送 mode=2；持续发布命令以保持速度，默认超过 0.5 秒没有收到新的非零 mode 命令会将速度归零（`remote_timeout` 参数）。
`wheel_vel` 不直接覆盖策略的四轮输出。

## 验证范围

新增入口编译通过，9 项离线测试通过，包括实际模型推理、HIM 尺寸、相位、仿真接口，以及硬件协议双向腿/轮映射、轮速限幅、非有限命令拒绝。
未运行实机程序或驱动电机。dog_w1 的 sim2sim 尚有侧翻问题，实机稳定步态和下位机轮速环增益尚未验证。
