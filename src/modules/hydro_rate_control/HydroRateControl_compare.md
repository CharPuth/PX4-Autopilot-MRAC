# HydroRateControl 对比文档

本文对比当前项目的 `src/modules/hydro_rate_control/HydroRateControl.cpp` 与上传的师兄版 `HydroRateControl.cpp`，重点关注 uORB 话题发布/订阅差异。

## 1. 总体结论

当前项目版和师兄版的职责边界已经不同。

- 当前项目版：`HydroRateControl` 是 STAB-only 的角速度控制器。它订阅 `hydro_rates_setpoint`，结合 `vehicle_angular_velocity` 做角速度闭环，发布物理单位的 `hydro_torque_setpoint` 和 `hydro_thrust_setpoint` 给 `HydroAllocator`。
- 师兄版：`HydroRateControl` 同时承担 MANUAL/ACRO/STAB 模式处理、手动杆量映射、角速度控制、深度控制和调试消息发布，职责更集中。
- 当前项目里，MANUAL/STAB 的物理推力/力矩生成有一部分已经迁到 `hydro_pos_control`；因此当前 `HydroRateControl` 的话题数量明显少于师兄版。

## 2. 当前项目版话题

| 方向 | 话题 | 类型 | 来源/去向 | 用途 |
| --- | --- | --- | --- | --- |
| 订阅 | `vehicle_angular_velocity` | `vehicle_angular_velocity_s` | 传感器/估计器角速度链路 | 触发模块运行，提供实际角速度反馈，并计算 `dt` |
| 订阅 | `parameter_update` | `parameter_update_s` | PX4 参数系统 | 参数变化时刷新 PID、限幅和电池补偿开关 |
| 订阅 | `vehicle_status` | `vehicle_status_s` | `commander` | 判断导航状态；当前版只在 STAB 模式运行闭环 |
| 订阅 | `battery_status` | `battery_status_s` | 电池/电源模块 | 当 `HY_BAT_SCALE_EN` 启用时读取 `scale`，只补偿推力 |
| 订阅 | `hydro_rates_setpoint` | `vehicle_rates_setpoint_s` | `hydro_att_control` | 读取目标角速度 `roll/pitch/yaw` 和物理推力前馈 `thrust_body` |
| 发布 | `hydro_torque_setpoint` | `vehicle_torque_setpoint_s` | 发往 `HydroAllocator` | 输出三轴物理力矩 `[roll, pitch, yaw]`，单位 N*m |
| 发布 | `hydro_thrust_setpoint` | `vehicle_thrust_setpoint_s` | 发往 `HydroAllocator` | 输出三轴物理推力 `[Fx, Fy, Fz]`，单位 N |

## 3. 师兄版话题

根据上传代码中的 `_sub.update()`、`_sub.copy()` 和 `_pub.publish()` 调用，师兄版涉及这些话题：

| 方向 | 话题/变量推断 | 用途 |
| --- | --- | --- |
| 订阅 | `vehicle_angular_velocity` | 触发运行，提供三轴角速度和 `timestamp_sample` |
| 订阅 | `parameter_update` | 刷新参数 |
| 订阅 | `vehicle_status` | 区分 ACRO、MANUAL、STAB 和其它模式 |
| 订阅 | `manual_control_setpoint` | 在 ACRO/MANUAL 中把遥控输入映射为角速度、力矩和油门 |
| 订阅 | `hydro_rates_setpoint` 或 `vehicle_rates_setpoint` | STAB/ACRO 中作为角速度闭环目标；具体 ORB_ID 需结合师兄版头文件确认 |
| 订阅 | `battery_status` | 对推力做电池补偿 |
| 订阅 | `vehicle_attitude` | 深度/滑行控制中读取姿态，使用 pitch 角做力坐标转换 |
| 订阅 | `depth_fusion` | 深度来源之一，代码中保留但当前实际未使用 |
| 订阅 | `debug_key_value` | 深度调试来源之一，代码中保留但当前实际未使用 |
| 订阅 | `vehicle_air_data` | 气压/高度来源之一，代码中保留但当前实际未使用 |
| 订阅 | `depth_estimated` | 当前师兄版实际使用的深度输入 |
| 订阅 | `debug_vect` | 深度/速度调试来源之一，代码中保留但当前实际未使用 |
| 发布 | `hydro_rates_setpoint` 或 `vehicle_rates_setpoint` | ACRO 模式下把手动杆量映射为角速度设定值后发布；具体 ORB_ID 需结合头文件确认 |
| 发布 | `hydro_depth_control_message` | 发布深度控制中间量、NSF/HSMC调试量 |
| 发布 | `hydro_thrust_setpoint` | 发布推力命令给分配器 |
| 发布 | `hydro_torque_setpoint` | 发布力矩命令给分配器 |

## 4. 话题一致性检查

| 话题 | 当前项目版 | 师兄版 | 差异说明 |
| --- | --- | --- | --- |
| `vehicle_angular_velocity` | 订阅 | 订阅 | 一致，都是控制周期和角速度反馈来源 |
| `parameter_update` | 订阅 | 订阅 | 一致 |
| `vehicle_status` | 订阅 | 订阅 | 一致，但当前版只允许 STAB 闭环，师兄版处理 MANUAL/ACRO/STAB |
| `battery_status` | 订阅 | 订阅 | 一致，但当前版只在推力透传后统一缩放 |
| `manual_control_setpoint` | 无 | 订阅 | 不一致；当前版手动模式已由 `hydro_pos_control` 处理 |
| `hydro_rates_setpoint` | 订阅 | 订阅/可能发布 | 当前版只消费；师兄版 ACRO 分支还会发布角速度设定 |
| `hydro_torque_setpoint` | 发布 | 发布 | 一致，但当前版输出物理 N*m 并使用 `HY_RT_T*` 限幅；师兄版多处仍按归一化力矩逻辑处理 |
| `hydro_thrust_setpoint` | 发布 | 发布 | 一致，但当前版直接透传 `hydro_rates_setpoint.thrust_body` 的物理推力并限幅；师兄版包含深度控制后的坐标转换 |
| `vehicle_attitude` | 无 | 订阅 | 不一致；师兄版用于深度/滑行推力坐标转换 |
| `depth_estimated` | 无 | 订阅 | 不一致；当前版没有深度控制链路 |
| `depth_fusion` | 无 | 订阅 | 不一致；师兄版保留多种深度来源 |
| `debug_key_value` | 无 | 订阅 | 不一致；师兄版保留调试深度来源 |
| `vehicle_air_data` | 无 | 订阅 | 不一致；师兄版保留气压高度来源 |
| `debug_vect` | 无 | 订阅 | 不一致；师兄版保留调试输入 |
| `hydro_depth_control_message` | 无 | 发布 | 不一致；当前版没有深度控制调试消息 |

## 5. 当前项目版参数使用

当前 `HydroRateControl.cpp` 使用的参数分为四组：

- `HY_PR_* / HY_RR_* / HY_YR_*`：三轴角速度 PID 参数，来自 PX4 参数系统，用于 `_rate_control.setPidGains()` 和积分限幅。
- `HY_RT_TX_MIN/MAX / HY_RT_TY_MIN/MAX / HY_RT_TZ_MIN/MAX`：三轴物理力矩输出限幅，单位 N*m，用于限制发布到 `hydro_torque_setpoint` 的值。
- `HY_RT_FX_MIN/MAX / HY_RT_FY_MIN/MAX / HY_RT_FZ_MIN/MAX`：三轴物理推力输出限幅，单位 N，用于限制从 `hydro_rates_setpoint.thrust_body` 透传到 `hydro_thrust_setpoint` 的值。
- `HY_BAT_SCALE_EN`：电池补偿开关，启用后使用 `battery_status.scale` 只缩放推力，不缩放力矩。

## 6. 需要注意的行为差异

1. 当前版非 STAB 模式会发布零 `hydro_thrust_setpoint` / `hydro_torque_setpoint`，避免 `HydroAllocator` 使用旧输出；师兄版在 MANUAL/ACRO/STAB 都会生成有效输出。
2. 当前版没有 `manual_control_setpoint` 输入，因此手动杆量不会在 `HydroRateControl` 内转换为力/力矩；这和当前项目中 `hydro_pos_control` 的职责划分一致。
3. 当前版没有深度控制相关订阅和 `hydro_depth_control_message` 发布。如果需要恢复师兄版的深度控制调试链路，需要同时恢复对应头文件成员、msg 依赖和控制逻辑。
4. 当前版发布给 `HydroAllocator` 的 `hydro_torque_setpoint` 和 `hydro_thrust_setpoint` 明确按物理量使用；检查下游时应避免再按归一化量解释。
