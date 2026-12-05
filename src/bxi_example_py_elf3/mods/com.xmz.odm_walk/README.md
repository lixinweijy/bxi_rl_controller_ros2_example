# XiBaoShi odm_walk

ARM API4 Mod。PD 默认姿态下，LT+X 进入 ODM Walk，RB+X 进入普通 XMZ Walk。普通 Walk 中按 LT+X 切到 ODM Walk，ODM Walk 中按 RB+X 切回普通 Walk。两种 Walk 直切使用 0.6 秒平滑过渡。两种 Walk 中均可按 RB+B 回到 PD，按 RB+A 进入零力矩。ODM Walk 和 ODM WithoutArm 也可互切。ODM 模型按需后台加载。

原模型/JSON与xmz_fanzhen已验证包一致，960→29、50Hz、10×96首帧复制历史，使用自身PD/默认角/scale；无旧手腕偏置。WithoutArm屏蔽14臂策略通道，双臂固定默认角，不自动播放clap/wave。原始资源见assets/source.json。

最终目标按V2.1 URDF具名限位裁剪并回写等效动作历史；100ms完整29轴反馈、有限值/IMU及1rad倾角保护，故障全平台零帧并请求zero_torque；0.5s遥控失联清行走指令。额外头部由原框架处理。URDF不是实物/线缆/并联机构的完整验收。

WithoutArm交付包golden与ONNX最大动作差1.2517567，已确认原包不匹配；不得宣称该项数值一致性通过。Walk配套golden通过。此前本地48秒切换仿真通过，不等于ARM实机运动验收。部署只写磁盘，不启电机、不重启服务。
