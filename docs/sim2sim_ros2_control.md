# 通过 mujoco_ros2_control 运行 sim2sim

新增入口适用于 ROS 2 Humble，支持 `atdog`、`atdog2`、`atdog3`、`dog_w1`。dog_w1 的模型与网络说明见 [dog_w1 sim2sim](dog_w1_sim2sim.md)。

控制链路：

```text
MJCF → MujocoSystemInterface → controller_manager
                                  ↓ read joint/IMU state
                            rl_sar/RLSimController
                                  ↓ 原 FSM + 原策略 + PD
                               effort interfaces → MuJoCo
```

控制器复用 `policy/<robot>/base.yaml`、各技能的 `config.yaml` 和现有模型，不再直接读取 `mjData`。
关节按策略的 `joint_names` 绑定 state/command interface；不再用 MJCF 传感器数组偏移或硬件 `joint_mapping` 索引。
IMU 的 ROS 接口转换为策略使用的 `w,x,y,z` 四元数，角速度仍为机体系。

## 构建

工作区已有 ROS 2 和推理运行库后，在根目录执行：

```bash
source /opt/ros/humble/setup.bash
# 安装官方构建依赖与完整 MuJoCo vendor。
sudo apt-get install ros-humble-ros2-control-cmake ros-humble-mujoco-vendor
# 补齐其余依赖。
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --packages-up-to rl_sar atdog3_description --cmake-clean-cache \
  --cmake-args -DUSE_CMAKE=OFF -DUSE_MUJOCO=OFF -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

`mujoco_ros2_control` 使用官方 `mujoco_vendor`，不依赖仓库内供原独立仿真使用的 MuJoCo 3.2.7。
本地 `mujoco_vendor_shim` 已删除：其中的 3.2.7 缺少 `mjv_copyData`，且空 simulate target 无法提供仿真窗口所需实现。
如曾构建该 shim，应移走 `install/mujoco_vendor` 和 `build/mujoco_vendor`，并在只 source `/opt/ros/humble/setup.bash` 的新终端构建，避免残留的 shim 覆盖官方包。
无需开启 `USE_MUJOCO` 或 `MUJOCO_ROS2`。构建其他机器人时，把对应的 description 包加入 `--packages-up-to`。

## 启动与操作

```bash
ros2 launch rl_sar sim2sim_ros2_control.launch.py robot_name:=atdog3 scene_name:=scene
```

无界面运行加 `headless:=true`。`scene_name` 对应机器人 description 包的 `mjcf/<scene_name>.xml`。
启动文件在内存中为原 URDF 添加 ros2_control 配置，加载原 MJCF 场景，并依次启动 joint state broadcaster 和 RL 控制器。

默认在同一终端自动启动键盘控制，等待控制器激活后，直接在运行 launch 的终端按键即可，无需回车。
Ctrl+C 会关闭整套仿真并恢复终端设置。

无人值守运行时可加 `keyboard:=false`；没有交互终端时自动禁用键盘。
如需单独启动键盘，也可以运行 `ros2 run rl_sar sim2sim_keyboard.py`。

- `0`：起立；起立完成后按 `1`：进入原 locomotion 策略。
- `2`–`8`：原 FSM 支持的技能；`9`：趴下；`P`：被动模式。
- `W/S`：前后速度，`A/D`：横向速度，`Q/E`：转向，空格：速度归零。
- 暂停和重置使用 MuJoCo 自带窗口；终端的 Enter/R 不再直接控制物理引擎。
- 同一终端运行时，Ctrl+C 关闭 launch 和键盘进程。单独运行键盘节点时，Ctrl+C 只退出该节点。

也可以通过 ROS 话题控制：

```bash
ros2 topic pub --once /rl_sim/keyboard std_msgs/msg/String "{data: '0'}"
# 等待起立完成，再进入 locomotion
ros2 topic pub --once /rl_sim/keyboard std_msgs/msg/String "{data: '1'}"
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"
```

键盘输入和 `/cmd_vel` 都更新同一组速度命令，后到的输入生效；速度保持到下一条命令或空格清零。
新控制器的键盘、速度话题可在 `src/rl_sar/config/sim2sim_ros2_control.yaml` 中配置。

## 周期、重置与验证

controller_manager 的更新频率由 `base.yaml` 的 `dt` 推导（当前 200 Hz），策略按 `dt × decimation` 推理（当前 50 Hz）。
所有控制与推理都由 controller_manager 的仿真时间驱动；每次 update 使用最新关节状态计算 PD，并限制最终 effort。
仿真时钟回退时重建 FSM、清空策略输出队列，回到被动模式；停用控制器或出现非有限状态/力矩时输出清零。

```bash
colcon build --packages-select rl_sar --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select rl_sar --event-handlers console_direct+
colcon test-result --verbose
```

C++ 测试覆盖接口乱序、IMU 顺序、PD 与限幅、停用清零、仿真重置、异常状态，以及实际加载原 `atdog3` 模型并按仿真时间推理。
Python 测试检查三个机器人的关节与 IMU 配置；存在仓库内 MuJoCo 动态库时还会实际加载 MJCF，核对模型中的关节和传感器。

此次验证中，4 项 C++ 测试和三个机器人的描述、MJCF 校验通过。
使用下载到 `/tmp` 的官方 `ros2_control_cmake`、`mujoco_vendor` 完成了全工作区构建（16 个包），并通过 atdog3 无界面启动验证：两个控制器均激活，持续收到关节状态，起立流程后成功加载原 Torch 策略并运行。
由于系统安装需要 sudo 密码，官方依赖尚未写入系统；正常使用前仍需执行上面的 apt-get 安装命令。
