# PX4 接收 /mavros/debug_value/send 的 DEBUG_VECT 后生成的 Hydro 动捕位置。
# 仅 name="mocap_xyz" 的消息进入本话题，x/y/z 原样对应 Motive 三轴位置，未经过 ENU->NED 转换。

uint64 timestamp                  # PX4 接收并发布本消息的时间，单位 us
uint64 timestamp_sample           # MAVLink time_usec 同步到 PX4 hrt 后的物理采样时间，单位 us
float32[3] position_motive        # Motive 原始世界系 [x,y,z] 位置，单位 m
