# 2026-07-30 滑行单向偏航与 yaw 杆失效诊断

![yaw控制链诊断图](yaw_diagnosis_charts.png)

## 结论

这不是控制分配丢失 yaw，也没有证据表明硬件是首要原因。首要问题发生在遥控输入层：

- `RC_MAP_YAW=4`，但 RC4 只有 1504–1505 us，相对 `RC4_TRIM=1497 us` 的最大偏移为 8 us，仍在 `RC4_DZ=10 us` 内。
- 34 帧 `manual_control_setpoint.yaw` 全部为 0，所以代码叠加到 yaw-rate 上的手动项也是 0。
- 同期 RC1 从 1493 变到 1549 us，并被 PX4 映射成 roll。若这正是你拨物理 yaw 杆的时段，则发射机/接收机通道顺序与 PX4 映射错位。
- 正 roll 触发固定翼式协调转弯 yaw。协调转弯主项与反解的 Hydro yaw-rate 目标相关系数为 0.949。
- Hydro yaw 力矩与电机差动等效力矩相关系数为 0.9996；归一化电机差动与 MAIN 4/5 PWM 差动相关系数为 0.9999。分配和 PWM 链路在执行上游正 yaw 命令。
- 实际相对 yaw：`vehicle_attitude` +34.1°，动捕 +40.8°。

## 修复顺序

1. 在 QGC Radio 或 shell 中确认物理 yaw 杆究竟改变 `input_rc.values[]` 的哪个通道；它应让 `values[3]` 跨越大部分 1000–2000 us，并让 `manual_control_setpoint.yaw` 接近 -1..1。
2. 如果物理 yaw 杆改变 RC1，修正发射机通道顺序或成对修改 `RC_MAP_ROLL/RC_MAP_YAW`；不要把两轴映射到同一通道。
3. 如果滑行时 yaw 应仅由 yaw 杆控制，按模式或有效速度关闭协调转弯项；不要通过修改 allocator 力臂或加大 yaw 增益掩盖输入错误。
4. 复测时记录 `hydro_attitude_setpoint`、`hydro_rates_setpoint`、`hydro_motors`。
5. 输入修好后再台架检查左右电机方向、PWM、转速、电流和推力对称性。

## 数据边界

分析窗口约 6.63 s，全程 STAB、已解锁，ULog 无 dropout。CSV 未记录自定义 yaw-rate 目标和 Hydro 独立电机话题，因此两者按当前代码和本次参数反解；机械推力、电流与转速没有测量，不能完全排除硬件不对称。
