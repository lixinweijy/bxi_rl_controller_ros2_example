# V6 全向迈步 Mod

## 控制与契约

- PD 状态中 RT+X（btn_10=7）进入 `com.xmz.v6_omni/omni`；RT+B（btn_10=5）进入 `com.xmz.v6_stance/stance`。两者可直接互切。
- RB+B：2秒回原共享PD；RB+A：立即零力矩。旧walk须先回PD，不能直接跳入V6。
- Omni：使用现有逻辑 move.vx/vy/yaw，归一化满杆对应 ±0.5m/s、±0.3m/s、±0.9rad/s；步频1.45Hz、抬脚0.085m。零指令由原控制器排空步态相位后停步，不自动换另一专家。
- Stance：逻辑 move.vx 正向0→1对应躯干高度偏移0→−0.28m，松杆按交付 slew 逐渐站起。横移/转向杆不控制深蹲。
- 原交付50Hz、obs375=5×75历史（旧→新，初始零填充）、actions15腰腿；14臂固定原V6默认姿态。默认角/Kp/Kd/action scale以 `xmz_v6/robot_cfg_v6.py` 为准，没有套用旧walk腕偏置。
- 保留原反射/命令slew/步态时钟；example没有可靠机体线速度，仅启用IMU角速度/重力触发的反射，禁用速度偏差触发，未伪造零速观测。不是交付演示脚本的完整自动双专家FSM。
- 从PD进入以1秒平滑插值至实时推理目标/增益，过渡中保持策略更新，避免固定姿态等待失衡；专家互切复制历史/上一动作/命令滤波/步态相位，双方实时推理并以0.24秒线性混合。是手动Mod切换，不是演示的自动FSM切换判据。
- URDF采用V2.1 20261126限位，踝Y额外限制最低−0.76rad；最终目标限位裁剪不回写原raw-action历史。关节按名匹配，100ms反馈过期/非有限输入/倾角>0.65rad触发完整零力矩帧；遥控消息0.5s失联清命令。

## 安装与验证

两个目录须一起放在example的 `src/bxi_example_py_elf3/mods/`，并同步安装态 `install/share/bxi_example_py_elf3/mods/`。Omni依赖stance导出的 `xmz_v6`；保留现有framework和basic_actions。需API 4、numpy、onnxruntime、ROS communication/rclpy；无需修改当前remote YAML，两个按键事件已存在。

安装前停止控制/构建并备份；不要在机器人运行时覆盖。源码与install一致后，下次正常启动加载，不自动重启服务或启电机。

```bash
# 仅离线检查，不创建ROS节点、不发送电机指令
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/local_setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 <package>/mods/com.xmz.v6_stance/tests/check_mod.py <package> [v6_final原目录]
```

模型及robot_cfg原字节保留，来源哈希见 `assets/source.json`。controller.py从交付eval_v6_fsm.py提取，去掉MuJoCo/GUI依赖，并允许缺失线速度。8项离线检查含真实CPU ONNX；提供原目录时逐帧对照原始控制器100帧/专家。

实机仅安装，不代表落地运动验收。初始姿态包含双臂动作，现场应先确认支撑与活动空间；自由基座PD本身不提供动态站立平衡。
