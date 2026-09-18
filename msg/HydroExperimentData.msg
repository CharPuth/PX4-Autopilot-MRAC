# High-rate, cycle-aligned data requested for Hydro experiments and paper plots.
uint64 timestamp                         # t: 100 Hz controller publication time, microseconds

float32 speed_setpoint                   # V_d: selected horizontal-speed target, m/s
float32 speed                            # V: NED horizontal-speed magnitude used by the controller, m/s
float32 depth_setpoint                   # h_d: NED depth target, positive down, m
float32 depth                            # h: selected-source local NED Down used by the controller, positive down, m

float32 speed_reference_model            # V_m: SpeedMRAC reference-model state, m/s
float32 depth_reference_model            # h_m: DepthMRAC reference-model depth, positive down, m
float32 fx_command                       # Fx command actually published to HydroAllocator after battery scaling, N
float32 fz_command                       # Fz command actually published to HydroAllocator after battery scaling, N
float32 delta_x                          # longitudinal PCH input: processed Fx command-minus-achieved residual, N
float32 delta_y                          # paper depth-axis PCH input: processed Fz command-minus-achieved residual, N

float32[6] speed_adaptive                # SpeedMRAC [Lambda_hat, Theta_0, Theta_1, Theta_2, Theta_3, Theta_4]
float32[6] depth_adaptive                # DepthMRAC [Lambda_hat, Theta_0, Theta_1, Theta_2, Theta_3, Theta_4]

float32 max_lateral_velocity             # maximum abs NED East velocity in the current experiment segment, m/s
float32 max_lateral_drift                # maximum abs(y-y0) in the current experiment segment, m
float32 roll                             # actual roll Euler angle, rad
float32 pitch                            # actual pitch Euler angle, rad
float32 yaw                              # actual yaw Euler angle for logging only, rad
float32 p                                # body-FRD x-axis angular velocity, rad/s
float32 q                                # body-FRD y-axis angular velocity, rad/s
float32 r                                # body-FRD z-axis angular velocity, rad/s
