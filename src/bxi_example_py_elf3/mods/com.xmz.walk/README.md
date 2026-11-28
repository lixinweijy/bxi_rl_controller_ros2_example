# ARM-05 ELF4 XMZ 单模型运行

RB+X 固定运行 `assets/policy.onnx`，参数来自 `assets/config.json`。有运动指令、摇杆回中或遥控失联均使用同一个模型；失联超过0.5秒仅清零速度指令。取消双模型自动选择、切换历史重建及0.10秒混合，不再加载或要求 `policy_1.onnx` / `config_1.json`；这两份文件保留用于历史备份。

29轴、10×96历史、50Hz CPU ONNX及逐关节scale保持。进入XMZ时初始化历史，持续运行时运动/停止不重置历史；`advance=False`不推进历史。四路observation/action_raw/action_clipped/target trace保留，取消双模型专用 `/xmz/policy/active`。

模型SHA256：`311add88260ad5046ffa5721a4391ea0248e05301755cc7127a12f74304be211`。参数SHA256：`7365348dbb84ddd8925fddf087a7acab6d328fc90630047633cef86fff322cfe`。ONNX接口float32[1,960]→[1,29]，无训练metadata，按用户指定沿用运动组配置。离线加载/推理通过不代表实机运动验收。

## 使用与换模型

正常Start后RB+B进入PD，RB+X进入单模型；RB+B回PD、RB+A零力矩、RB+Y零位。遥控profile前后满杆±0.5m/s、横移±0.5m/s、转向±0.9rad/s，最终还受当前config.json的command_ranges限制。100ms反馈校验、IMU/倾角保护和宿主失联锁定保持。

替换 `src/bxi_example_py_elf3/mods/com.xmz.walk/assets/policy.onnx` 和同目录 `config.json` 后，在机器人正常Stop且硬件/控制进程退出时执行项目 `./build.sh`，更新正式install。下次正常Start加载。不需要修改plugin.py或state.py，也不要覆盖运行中的模型文件。

本次替换主模型和主配置；备用policy_1/config_1、mod.yaml、共享policies/joints.py、硬件配置/固件/标定均保持。当前模型为用户指定的 `arm_003_60k.onnx`，安装名 `policy.onnx`；主参数按已提交源码的运动组 `config_1.json` 原字节复制为 `config.json`。29轴默认角、Kp/Kd及逐轴scale已与现有共享PD核对一致，未修改共享参数。前后指令范围±0.5m/s（不沿用旧install备用config_1的±0.3）。

config里的armature/root_pos/physics_dt是仿真参数；JSON effort_limit/velocity_limit不自动覆盖硬件/固件限制。

### 当前硬件增益范围（2026-11-21核对）

ARM-05 正式 hardware_elf3 SHA256 `28ddbfb64b92b29493e386f45a48c8d4eefc7b24423c8ec229eb06963e50f0b4` 与11月19日增益包manifest一致。BXI95的Kp/Kd编码上限800/50，BXI70/70L为500/10；其余型号保持各自量程。当前沿用运动配置的23个直驱策略关节Kp/Kd均处于上述编码范围内。

腰Y/X及四踝在主机并联环计算PD后下发扭矩，沿用既有并联限幅。编码范围核对不代表已验收固件和实机闭环；本次不修改底层通信量程或固件。

## 离线验证

```bash
source /opt/ros/humble/setup.bash
source /opt/bxi/bxi_ros2_pkg/local_setup.bash
source install/local_setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 install/share/bxi_example_py_elf3/mods/com.xmz.walk/tests/check_mod.py install/share/bxi_example_py_elf3
```

check_mod覆盖单模型运动/停止/失联且不重置历史、history/scale、预览/重进、缺少备用资产仍能启动、遥测异常、反馈/IMU校验与手柄安全路由。check_sim2sim现比较policy.onnx/config.json与参考runner，需配套XML和依赖；未运行该脚本时不代表运动稳定性验收。


## 模型输入输出记录（2026-11-27）

ARM-05 的 `com.xmz.walk/elf4_policy.py` 默认向 `/home/bxi/ttt.txt` 追加 JSON Lines：一行一个事件。正常启动会记录会话参数和初始化预热；进入本策略后，每次实际 `infer()` 保存一条完整推理记录。预热标记 `phase=warmup_or_direct`，经真实反馈构造观测的调用标记 `phase=observed`。后者不是实机验收标志，离线调用 observe/infer 也可产生这一标记。

记录内容：UTC 时间、Unix 纳秒时间戳、单调时钟、进程ID、推理次数、推理开始时间及 ONNX 耗时；完整 `[1,960]` 输入、最近一帧96维观测、原始/裁剪后29维动作、29维目标角；策略顺序的 q/dq、原始及归一化 wxyz 四元数、角速度、投影重力、裁剪前后指令、上一动作。通过 state 调用时额外保存 ROS 时间、关节反馈时间与年龄、原始速度指令及指令接收年龄。会话行保存关节顺序、完整配置（含默认角/Kp/Kd/scale）、模型路径和 SHA256、输入输出名称/形状、运行库版本与后端。reset、推理异常和非法动作另有事件。

JSON 转换和写盘使用后台线程，每约0.25秒刷新；正常资源关闭会排空队列并关闭文件。队列上限256条，积压时不阻塞控制而丢弃日志，下一条成功入队的记录带累计 `dropped_records_total`，首次丢弃有警告。文件打开或写入失败会警告并停用本次记录，模型原有异常仍向上抛出。

注意：全量50Hz数据会持续占用磁盘，当前采用追加模式、不自动轮转或删除。异常断电/强制杀进程可能丢失尚未刷盘或排队的数据；`inference_ms` 只包含 ONNX 调用，不是整条控制链延迟。文件中的时间戳均标明时钟来源，不能直接用 monotonic_ns 与 ROS 时间相减。

```bash
# 查看最近一条记录（完整960维内容会比较长）
tail -n 1 /home/bxi/ttt.txt | python3 -m json.tool

# 仅在离线测试时改写输出，避免混入真实记录
BXI_POLICY_TRACE_PATH=/home/bxi/.cache/bxi-build/xmz-trace-test.txt \
  python3 install/share/bxi_example_py_elf3/mods/com.xmz.walk/tests/check_trace.py
```

环境变量 `BXI_POLICY_TRACE_PATH` 在导入策略模块时读取，仅覆盖日志路径，不改变模型与控制参数；默认明确指向 bxi 家目录，因此使用 sudo 启动也不会改到 `/root/ttt.txt`。记录正常初始化不会主动启动硬件或进入运动状态。

验证记录（2026-11-27，elf3-arm-05 / aarch64 / Ubuntu 22.04）：新增 `check_trace.py` 通过，原有 `check_mod.py` 的10项测试全部通过；正式install与源码的策略/state文件哈希一致。独立加载正式ONNX后，默认 `/home/bxi/ttt.txt` 已保存5条带离线验证标记的事件，其中包含一次 `[1,960] → [1,29]` 预热推理，未启动ROS控制或发送电机命令。检查时没有本策略的控制进程，后续正常启动进入com.xmz.walk后才会追加实际控制周期数据。
