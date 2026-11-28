# ELF4 XMZ 腰腿与双臂轮播 Mod

`com.xmz.no_arm` v1.0.0，适用于 Mod API 4.x，依赖 `com.bxi.basic_actions` 1.x。
将 `elf4_xmz_no_arm` 的 `no_arm_3k.onnx` 与原始 JSON 封装为独立真机控制 Mod；不运行 MuJoCo，不要求 ARM 安装 SciPy。
模型控制腰腿15轴，actor 的14个双臂输入/输出屏蔽，双臂按预生成轨迹独立循环鼓掌→举手→挥手。仍须全部29轴真实反馈。31轴平台的头部由框架默认命令补齐。

## 操作

由现场人员确认支撑、急停及双臂活动空间后，正常启动 example：

| 按键 | 行为 |
| --- | --- |
| RB+B | 先进入基础 PD，等待姿态稳定 |
| PD 中 LB+A（btn_6=1） | 0.6秒过渡后进入本 Mod；首次按键按需加载模型 |
| 摇杆 | 平移最大±0.5m/s，转向最大±0.9rad/s，为指令限幅而非保证实测速度 |
| 本 Mod 中 RB+B | 用5秒回到基础PD；回位阶段需可靠支撑 |
| RB+A | 立即全身零力矩，会失去主动支撑 |

本 Mod 不能从零力矩或其他业务状态直接进入；先回PD。再次按LB+A不退出。
双臂周期51.38秒（2569帧），50Hz，目标速度≤1.2rad/s、加速度≤1.0rad/s²。每次重新进入从默认臂姿开始。
超过0.5秒未收到 `/motion_commands` 只清零行走指令，**双臂继续轮播**；需要停止时使用上述退出按键。

## 控制与保护

关节按名称映射，模型保留960→29、10×96 history及原始动作history语义。通过公共 Composer 合成 actor 和双臂覆盖层，并显式输出位置/速度/Kp/Kd/前馈力矩五字段。腰腿最终位置目标按来源XML的具名关节限位裁剪，原始动作history保持不变。
反馈超过100ms、布局变化、非有限反馈、非法IMU、倾角超过1rad或推理异常时，输出全平台零力矩并请求基础零力矩状态。保护不能代替现场看护和真机验收。

## 文件与安装

- `mod.yaml`：事件、状态、App展示、速度和进出过渡。
- `plugin.py`、`policy.py`、`state.py`：按需模型资源与控制实现，仅依赖公共Mod API。
- `assets/policy.onnx`、`assets/config.json`：来源原字节，SHA256记录在 `assets/source.json`。
- `assets/arm_cycle.npz`：预生成的具名双臂轨迹及来源XML的29轴限位，加载时校验端点、限位、速度和加速度。
- `tools/build_arm_cycle.py`：开发机从原仿真重新生成轨迹与来源记录。
- `tests/check_mod.py`：不创建ROS节点、不发布电机消息的离线检查。
- `tests/check_ros_sim.py`：开发机ROS/MuJoCo验证；使用独立本地域94和合成按钮；默认52秒自由基座整轮验证，`--supported-routes`另做7秒全程基座支撑的PD返回/重入/零力矩验证。

停止 example 并确认硬件锁空闲后，把整个 `com.xmz.no_arm` 目录安装到包的 `mods/` 根目录或已配置的额外Mod路径；不要只复制YAML或模型。源码与正式安装应同步，下一次正常Start发现新Mod。原遥控配置必须将LB+A映射为btn_6=1且不能被其他Mod占用。无需修改公共框架或硬件包。

## 验证命令

先加载当前环境的 ROS Humble、硬件接口及 example 安装环境，再执行（参数均为绝对路径）：

```bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 /path/to/com.xmz.no_arm/tests/check_mod.py /path/to/package-share /path/to/remote_controller/config/xbox_default.yaml
```

开发机可加载匹配的ROS仿真安装并执行：

```bash
python3 /path/to/com.xmz.no_arm/tests/check_ros_sim.py \
  --package /path/to/package-share \
  --sim-root /path/to/elf4_xmz_no_arm \
  --output /path/to/diagnostics
```

重新生成轨迹仅在开发机进行，需原仿真依赖：

```bash
python3 /path/to/com.xmz.no_arm/tools/build_arm_cycle.py \
  --source /path/to/elf4_xmz_no_arm \
  --output /path/to/com.xmz.no_arm/assets
```

该 Mod 不包含PICO遥操。离线检查和仿真结果不等同实物运动、物理手柄、实际时序或线缆碰撞验收。未在安装步骤启动电机。
