uint64 timestamp                # time since system start (microseconds)

float32 residual_fx             # 分配后Fx残差，符号为 target - actual
float32 residual_fz             # 分配后Fz残差，符号为 target - actual
float32 command_fx              # 生成本条residual_fx时分配器实际使用的Fx目标，单位N
float32 command_fz              # 生成本条residual_fz时分配器实际使用的Fz目标，单位N
