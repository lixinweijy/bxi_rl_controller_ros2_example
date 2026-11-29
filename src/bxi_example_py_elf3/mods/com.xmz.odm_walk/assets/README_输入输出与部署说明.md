# ELF4 V3 terrain AMP · iteration 65027 · ONNX 部署接口

以 `status.json` 的 `READY` 和 `export_report.json` 的通过结果为准；等待目标检查点期间，文档会先生成，ONNX 尚不可用。

## 文件

- `policy_65027.onnx`：确定性 actor，固定 batch=1，opset 17，float32。
- `policy_io.json`：机器可读接口、实际网络关节顺序、缩放、默认姿态、PD 和限位。
- `joint_order.csv`：29 个关节的实际输入/输出顺序。
- `joint_control.json`、`control_runtime.json`、`env.yaml`、`agent.yaml`：本次训练启动时保存的原始参数。
- `policy_io.py`：NumPy 观测/历史/动作后处理参考实现和离线 ONNX 推理示例，不连接硬件。
- `golden_vectors.npz`：PyTorch/ONNX 对照输入和预期输出，供其他语言实现核对。
- `model_65027.pt`：本次导出的精确来源快照。`SHA256SUMS.json` 记录文件哈希。

来源运行：`/home/ubuntu/Documents/bxi_elf4/Elf4V2/AMP_ELF4V4_Training/logs/walk_elf4_v4_amp_transfer/2026-11-28_07-46-12_v4_transfer_20261128_074443`。仅等待/读取该运行的 `model_65027.pt`，不会替换为其他迭代，也不暂停训练。

## 输入与输出

输入 `obs`：`float32[1, 960]`。单帧 96 维，10 帧按从旧到新排列：

```text
obs = [frame(t-9), frame(t-8), ..., frame(t)]
```

每个 frame 的索引采用 Python 半开区间：

| 区间 | 内容 | 单位 / 坐标 |
|---|---|---|
| [0:3] | root/torso 的角速度 gx, gy, gz | rad/s，模型机身坐标系；IMU 非同一安装位置/朝向时需先变换 |
| [3:6] | 机身坐标系下单位重力方向 | `R_world_from_base.T @ [0,0,-1]`，直立时约 [0,0,-1] |
| [6:9] | vx_cmd, vy_cmd, yaw_rate_cmd | m/s、m/s、rad/s；前进/侧移在机身水平朝向参考下 |
| [9:38] | q - q_default | rad，29 关节，严格使用下表顺序 |
| [38:67] | dq - dq_default（dq_default 全 0） | rad/s，同顺序 |
| [67:96] | 上一次实际应用的归一化 action | 未乘 action_scale、未加 q_default；初始为 0 |

所有上述 obs scale 当前均为 1.0。拼接后按元素 clip 到 [-100,100]，提供 float32 连续数组。没有额外运行均值/方差归一化，没有相位、足部接触、线速度、地形高度或 critic 输入。**AMP normalizer 是训练判别器的统计，不能用来归一化这 960 维 actor 输入。**

历史由外部维护，ONNX 内无历史缓存、无隐藏状态。启动/控制器重置时：last_action=0；将第一帧完整观测复制 10 份，而不是前 9 帧补零。之后每个 20 ms 控制周期只推进一次，避免多次读取把历史重复推进。

输出 `actions`：`float32[1,29]`，确定性 actor 均值，无采样噪声，无 tanh 限幅，不是目标关节角、不是力矩。部署侧执行：

```text
a_applied = clip(actions[0], -100, 100)
q_target = q_default + action_scale * a_applied
         = q_default + 0.25 * a_applied  # 当前所有 29 关节均为 0.25
```

上一次动作反馈使用 `a_applied`。训练动作延迟关闭，无额外滤波。如果部署端另做位置限幅导致 target 改变，参考代码提供 `commit_applied_target()`，将实际目标反算为反馈 action；该限制会改变闭环行为，需独立验证。

## 实际网络关节顺序

**以下是 `control_runtime.json` 中记录并与检查点核对过的 `policy_joint_order`。q、dq 和 actions 共同遵守该顺序；仿真内部的 native 顺序通过显式映射转换。**

| 索引 | 关节名 | q_default (rad) | action_scale | Kp | Kd |
|---|---|---:|---:|---:|---:|
| 0 | `l_shoulder_y_joint` | 0.2 | 0.25 | 52.817 | 3.362 |
| 1 | `r_shoulder_y_joint` | 0.2 | 0.25 | 52.817 | 3.362 |
| 2 | `waist_y_joint` | 0 | 0.25 | 108.448 | 6.904 |
| 3 | `l_shoulder_x_joint` | 0.2 | 0.25 | 52.817 | 3.362 |
| 4 | `r_shoulder_x_joint` | -0.2 | 0.25 | 52.817 | 3.362 |
| 5 | `waist_x_joint` | 0 | 0.25 | 162.672 | 10.356 |
| 6 | `l_shoulder_z_joint` | 0 | 0.25 | 10.75 | 0.684 |
| 7 | `r_shoulder_z_joint` | 0 | 0.25 | 10.75 | 0.684 |
| 8 | `waist_z_joint` | 0 | 0.25 | 176.421 | 11.231 |
| 9 | `l_elbow_y_joint` | 0.6 | 0.25 | 38.296 | 2.438 |
| 10 | `r_elbow_y_joint` | 0.6 | 0.25 | 38.296 | 2.438 |
| 11 | `l_hip_y_joint` | -0.3 | 0.25 | 290.283 | 18.48 |
| 12 | `r_hip_y_joint` | -0.3 | 0.25 | 290.283 | 18.48 |
| 13 | `l_wrist_x_joint` | 0 | 0.25 | 8.457 | 0.538 |
| 14 | `r_wrist_x_joint` | 0 | 0.25 | 8.457 | 0.538 |
| 15 | `l_hip_x_joint` | -0.017 | 0.25 | 157.879 | 10.051 |
| 16 | `r_hip_x_joint` | 0.017 | 0.25 | 157.879 | 10.051 |
| 17 | `l_wrist_y_joint` | 0 | 0.25 | 3.456 | 0.22 |
| 18 | `r_wrist_y_joint` | 0 | 0.25 | 3.456 | 0.22 |
| 19 | `l_hip_z_joint` | -0.072 | 0.25 | 52.817 | 3.362 |
| 20 | `r_hip_z_joint` | 0.072 | 0.25 | 52.817 | 3.362 |
| 21 | `l_wrist_z_joint` | 0 | 0.25 | 3.456 | 0.22 |
| 22 | `r_wrist_z_joint` | 0 | 0.25 | 3.456 | 0.22 |
| 23 | `l_knee_y_joint` | 0.6 | 0.25 | 290.283 | 18.48 |
| 24 | `r_knee_y_joint` | 0.6 | 0.25 | 290.283 | 18.48 |
| 25 | `l_ankle_y_joint` | -0.3087777 | 0.25 | 76.592 | 4.876 |
| 26 | `r_ankle_y_joint` | -0.3087777 | 0.25 | 76.592 | 4.876 |
| 27 | `l_ankle_x_joint` | 0.00658509 | 0.25 | 49.785 | 3.169 |
| 28 | `r_ankle_x_joint` | -0.00658509 | 0.25 | 49.785 | 3.169 |

硬件电机 ID、编码器零点/正方向和 IMU 安装变换不在训练数据中，不能从模型推断；应由现有硬件标定映射到上述 URDF 关节/torso 坐标。模型坐标按 +X 前、+Y 左、+Z 上核对。参考函数 `projected_gravity_wxyz()` 接收旋转方向为机身到世界的 wxyz 四元数；若 IMU 提供 xyzw 或世界到机身旋转，需先转换。不能把加速度计的动态加速度直接当单位重力。

## 控制频率与 PD 参数

策略 50 Hz（20 ms）；训练物理/PD 执行步长 5 ms（200 Hz），每次策略输出保持 4 个物理步。部署底层可使用自己的已验证高频闭环，但策略时序和保持方式需保持一致。没有第二个网络需要运行。

训练使用位置目标和 implicit PD，等效目标形式为 `tau = Kp*(q_target-q) - Kd*dq`（目标速度为 0）；真实电机闭环与隐式仿真积分并非自动等价。不要把网络输出当 tau。具体 Kp/Kd、训练 effort/velocity 限制和 URDF 位置限位见 JSON/CSV。

`clip_actions=100` 是训练数值裁剪，**不是硬件安全位置限位**，不能替代已有控制器的关节/速度/力矩保护。29 个关节包含双臂和腰，训练没有冻结双臂；只执行下肢会改变本策略所训练的闭环。

指令训练范围见 `policy_io.json` 的 `command_ranges`；训练地形见随包保存的 `env.yaml`。ONNX 数值一致性通过不等于已完成真实机器人验证。

## 离线调用

```bash
python policy_io.py --bundle .
```

依赖 numpy、onnxruntime；该命令仅构造静态测试观测并打印目标，不连接电机。真实循环应从传感器构造观测、按名称排序后调用：

```python
io = PolicyIO("policy_io.json")
# 每个 20 ms 周期一次；q/dq 已按 io.names 排序和校准
obs = io.build_obs(gyro_base, gravity_base, [vx, vy, yaw_rate], q, dq)
a = session.run(["actions"], {"obs": obs})[0]
q_target = io.action_to_target(a)
# 将 q_target 按关节名映射至已有底层控制器，保留其限位和保护
```

`golden_vectors.npz` 中 input_obs 为 N×960；expected_actions/expected_q_targets 为 N×29，逐条 `[i:i+1]` 推理（固定 batch=1）。`export_report.json` 记录 ONNX checker、PyTorch/ONNX 最大误差、文件来源及哈希。
