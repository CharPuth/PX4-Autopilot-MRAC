uint64 timestamp                # time since system start (microseconds)

float32 fx_cmd                  # 进入分配器的Fx期望力，单位N
float32 fz_cmd                  # 进入分配器的Fz期望力，单位N
float32 residual_fx             # 分配后Fx残差，符号为 target - actual
float32 residual_fz             # 分配后Fz残差，符号为 target - actual
