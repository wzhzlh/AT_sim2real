# dog_w1 梅花桩 Student 双输入推理

模型来自 AT_robot_lab 的 `2026-12-13_11-28-00_feedback200/exported/student_4200`，部署副本位于 `policy/dog_w1/stones`。节点使用 CPU 推理，默认选 ONNX，只有 LibTorch 时使用 TorchScript。可用 ROS 参数 `model_path` 指定另一份兼容模型的绝对路径。

## 实机和 ros2_control 闭环

按 `0` 站稳后，`5` 加载 `stones/policy.pt`，`4` 预留给 `gap/student.pt`。两者均在控制器内运行，输出进入关节控制并写入下一帧动作历史。其余七项只输入 HIM 历史。独立节点 `dog_w1_student` 用于可选的旁路对照，launch 的 `student` 开关只控制旁路节点。

沟壑目录目前仅有原始平地占位文件 `policy.pt`，不会加载它。将沟壑训练导出的直接动作 TorchScript 存为 `policy/dog_w1/gap/student.pt`，并放入对应的 `policy_metadata.json` 或 `metadata.yaml`。要求 `requires_stones_controller=false` 和 `action_mode=direct_joint_targets_normalized`。缺少模型、元数据或新鲜栅格时拒绝切换。运行中栅格失效会退出双输入策略并请求站立，需重新按键进入。全未知但格式有效的帧与训练时一样可输入模型。

梅花桩使用 `stones_motor_feedback_v1`。每 5 ms 读取最新电机反馈并在同一步下发动作。进入时将历史和积分清零，模型只使用最新帧。前 44 步每步结束后进度增加 0.295/44 m，此后按前向指令乘 0.005 s 积分，指令不大于 0.1 m/s 时用 0.39 m/s。航向通道积分机身陀螺仪 z 轴原始角速度。雷达栅格仍为 50 Hz。

每帧依次为指令进度、积分航向、机身角速度 3、投影重力 3、速度指令 3、关节位置 16、速度 16、上一动作 16。六帧按从旧到新组成 `[1,354]`。第二输入为 `[1,2,32,20]`，原始相对高度和有效掩码分通道存放，归一化由模型完成。

新版 Student 独立产生关节目标，不需要足端规划器。前 12 维按 `stones/config.yaml` 中的 `default_dof_pos + action_scale × action` 还原为 rad，末 4 维按 `action_scale × action` 还原为 rad/s。旁路节点只发布归一化动作。

节点读取模型同目录的 `metadata.yaml` 或 `policy_metadata.json` 区分动作格式。闭环与旁路共用同一个 stones 目录。更换模型时请一同更新元数据。

## 外部 ROS 2 建图项目需要发布的消息

| 字段 | 约定 |
| --- | --- |
| 话题 | `/dog_w1/lidar_elevation` |
| 类型 | `sensor_msgs/msg/Image` |
| 服务质量（QoS） | 订阅端 Best Effort、Volatile、Keep Last 1，发布端可使用 SensorDataQoS |
| header.frame_id | `base_yaw`，原点为 base，随航向旋转，消除横滚与俯仰，x 前、y 左、z 上 |
| header.stamp | 栅格配准到的当前机身位姿时刻，使用 ROS 时钟。仿真双方开启 use_sim_time，跨机需同步时钟和 ROS_DOMAIN_ID |
| height / width | 32 行沿 x，20 列沿 y。不要按普通图像的上下左右翻转 |
| encoding / is_bigendian | `32FC2` / 0，小端 float32，逐格交错存放高程和有效位 |
| step / data | 通常每行 160 字节，整帧 5120 字节。支持行尾补齐，长度须等于 32 × step |

分辨率 0.05 m，覆盖 x ∈ [−0.40, 1.20) m、y ∈ [−0.50, 0.50) m。格心为 (−0.375 + 0.05 ix, −0.475 + 0.05 iy) m。偏移 `ix * step + iy * 8` 处先写相对 base 原点的米制高度，再写 0 或 1。低于机身的地面高度为负。未知格写 [0, 0]，有效等高格写 [0, 1]。无效格高度会清零，全未知栅格可以推理。

MID-360 训练近似为 10 Hz 扫描、4 秒历史配准。建议建图端按当前机身位姿重新裁剪局部图并以 50 Hz 发布。订阅端不做点云建图、姿态补偿或历史重投影。不要给未更新的旧图反复加新时间戳。

下面是发布端的消息打包示例，假设已有 `publisher`、配准时刻 `stamp`、形状均为 (32, 20) 的高程数组和布尔掩码。

```python
import numpy as np
from sensor_msgs.msg import Image

mask = np.asarray(valid, dtype=bool) & np.isfinite(height_m)
grid = np.stack((np.where(mask, height_m, 0), mask), axis=-1).astype("<f4")
msg = Image(height=32, width=20, encoding="32FC2", is_bigendian=0, step=160)
msg.header.frame_id = "base_yaw"
msg.header.stamp = stamp
msg.data = grid.tobytes(order="C")
publisher.publish(msg)
```

## 旁路推理与故障处理

- 新版旁路只接受 `/dog_w1/policy_history` 中 `layout.dim[0].label` 为 `stones_motor_feedback_v1` 的电机步历史。类型为 `std_msgs/msg/Float32MultiArray`，QoS 同栅格，354 个有限值，按时间由旧到新排列，每帧 59 维。消息无时间戳，按回调时刻匹配最近栅格。
- 网络输入为 `history[1,354]` 和 `lidar_elevation[1,2,32,20]`，节点负责把交错数据转换为高程、掩码两个连续通道。
- 输出 `/dog_w1/student_joint_actions` 使用 `std_msgs/msg/Float32MultiArray`，Reliable、Volatile、Keep Last 1。前 12 维按 FR、FL、RR、RL 各 hip/thigh/calf 排列，后 4 维为同顺序轮关节。
- 栅格未到、格式错误、有效格非有限值、掩码非法、时间戳为零、明显超前（超过 50 ms）或过期时暂停发布。默认 `grid_timeout_s` 为 0.30，分别检查 ROS 时间戳和本机单调时钟收包间隔。恢复有效数据后按下一帧历史继续。暂停期间不会发布零动作。

## 启动和检查

在 AT_sim2real 工作区编译。更新 policy 文件后需重新安装。

```bash
cd ~/RL/AT_sim2real
source /opt/ros/humble/setup.bash
colcon build --packages-select rl_sar dog_w1_description mujoco_ros2_control_plugins
source install/setup.bash
```

dog_w1 仿真默认启用 MuJoCo 雷达插件，独立于 Student 开关。接外部建图时加 `lidar:=false` 并让建图端使用仿真时钟，避免同名话题有两个发布者。

插件沿用训练端 stones_lidar.py 的几何。在 base 原点绕 Y 轴下倾 35° 后随完整姿态扫描，水平 360°、俯仰 −7° 到 52°，每秒 10 帧，每帧 20000 条射线，量程 0.1–5 m。使用当前 MJCF 场景，组 1 保留给机器人自身。每次扫描按世界网格取最高回波，保留 4 秒，按 50 Hz 仿真时间投影到 base_yaw。实机外部建图应按实际雷达安装外参配准到 base_yaw。

```bash
ros2 launch rl_sar sim2sim_ros2_control.launch.py robot_name:=dog_w1 student:=true
```

实机侧可独立启动推理节点。该命令不会启动硬件驱动。仿真和实机请使用独立 ROS 域，避免同名话题串流。

```bash
ros2 run rl_sar dog_w1_student
```

另开已加载工作区的终端检查通信。

```bash
ros2 topic info -v /dog_w1/lidar_elevation
ros2 topic hz /dog_w1/policy_history
ros2 topic echo /dog_w1/student_joint_actions --once
```

## 安装外参

MJCF 在 base 下添加 mid360 站点（site），URDF 用固定关节 base_to_mid360 挂接 mid360。训练的雷达与 base 同原点、同朝向，圆柱示意外径 65 mm、高 60 mm，可能被机身遮挡。未增加质量、碰撞体或模拟扫描。实际安装后按测量外参更新两处模型和建图端变换。base_yaw 是建图端计算的重力对齐坐标系，不能直接用随机身倾斜的 mid360 代替。
