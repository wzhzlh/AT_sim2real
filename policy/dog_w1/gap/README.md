# DogW1 固定沟壑跨越

该任务从黄色启动区 2 中心沿 +X 跨至绿色平台，停在台面上。两个平台均为 800 × 800 mm，顶高 360 mm，沟宽 360 mm。20° 侧坡和后续台阶包含在场景内，本任务只验收跨沟及停车。实机默认关闭按键 4，仅在启用 `direct_gap` 且 `/dog_w1/gap_odom` 有效时开放，详见[部署说明](../../../docs/dog_w1_real.md)。

## 模型与执行

使用 AT_robot_lab 中 `logs/rsl_rl/atdog_dog_w1_gap/2026-12-28_19-44-07/exported` 的第 600 轮 TorchScript 策略和导出说明。模型内嵌 73 × 45 全局静态高程图及两条沟沿的位置，沟沿局部 x 分别为 0.40 m 和 0.76 m。更换场地布局时，须同步核对地图、起点和规划器。

- 网络以 50 Hz 接收六帧从旧到新的本体观测（354 维）、机身位置及航向余弦和正弦（5 维）、当前摆动腿及目标（8 维），输出 16 维动作残差。
- 足端规划与阻抗控制以 200 Hz 运行，沿用训练的时间表和落点。摆动顺序为左前、右前、左后、右后，电机顺序为右前、左前、右后、左后。首步增加机身高度参考并减小横移，末步加大前移量，降低后腿擦碰风险。约 6.725 秒后保持腿位并给零轮速。
- 以启动区中心为水平原点，地面为高度零点。MuJoCo 世界系原点偏移为 (-6, -2, 0) m。用仿真机身状态模拟定位输入，不使用动态高程图或轮端接触力阈值。
- 单进程验收加载完整的 `dog_w1_description/mjcf/scene.xml`，与控制器内部用于运动学计算的模型分离。重置后只向物理场景输入 16 路限幅力矩，单路上限 23.5 N·m。MuJoCo 以 500 Hz 积分并刷新比例微分控制（PD）力矩，控制目标每隔 2 或 3 个积分步交替更新。

## 独立动力学测试

以下命令适用于已构建好依赖的当前 ROS 2 Humble 工作区。测试本身不启动 ROS 节点或实机驱动。

```bash
cd /home/zhangjiayi/RL/AT_sim2real
source /opt/ros/humble/setup.bash
source install/local_setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select rl_sar --executor sequential --cmake-args -DBUILD_TESTING=ON
source install/local_setup.bash
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
ros2 run rl_sar dog_w1_gap 1 123 /tmp/dog_w1_gap.csv
ros2 run rl_sar dog_w1_gap 100 997
ros2 run rl_sar dog_w1_gap 100 721 --stress
ros2 run rl_sar dog_w1_gap 100 4103 --stress
ros2 run rl_sar dog_w1_gap 100 9122 --stress
ctest --test-dir build/rl_sar --output-on-failure
```

前两个参数是回合数和随机种子。单回合在起台中心开始，多回合在 x、y 各 ±20 mm、航向 ±3° 内均匀采样。默认摩擦系数 0.8。第三个参数可写轨迹路径，或用 `--stress` 在内存中把沟壑摩擦系数改为 0.70 至 1.00 均匀采样，并给三轴定位各加 ±5 mm 内的固定偏差，每回合重新采样。

每回合运行 8 秒。任何非轮部位接触沟壑、轮胎互碰、同侧两轮中心距低于 160 mm、轮心高度低于 406 mm、越界、明显倾覆或定位失效均判失败。最后至少连续 0.5 秒同时满足以下条件。

- 四轮与对岸顶面存在几何接触，轮心投影位于平台各边内侧至少 40 mm，轮心高度距 436.5 mm 小于 9 mm。
- 机身竖轴与世界竖轴夹角余弦大于 0.985，线速度小于 0.09 m/s，角速度小于 0.25 rad/s。

几何接触仅用于验收，不反馈给规划器。任一回合失败时程序返回非零。轨迹 CSV 无表头，依次为回合编号、秒、23 个世界系广义位置 qpos、按左前至右后排列的四组起台系轮心 xyz。回放需要 Python 的 mujoco、numpy 和系统 ffmpeg，视频只读取仿真记录。

```bash
MUJOCO_GL=egl python3 src/rl_sar/scripts/render_dog_w1_gap.py /tmp/dog_w1_gap.csv /tmp/dog_w1_gap.mp4
```

## ROS 2 交互检查

```bash
ros2 launch rl_sar sim2sim_ros2_control.launch.py robot_name:=dog_w1 scene_name:=scene_gap
```

在启动终端按 0 站立，等待至少 3 秒且站立完成，按 4 进入沟壑策略，确认加载成功后按 W 启动。空格清零速度指令。每次重新测试前重置场景和控制器。此入口有定位时效和起点检查，独立测试直接提供本步定位。仿真通过率不能外推到实机、定位延迟或不同宽度的沟壑。
