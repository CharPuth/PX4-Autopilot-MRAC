# Full-rate, cycle-aligned diagnostics for the Hydro depth MRAC adaptation law.
uint64 timestamp                              # controller publication time, microseconds
uint64 timestamp_sample                       # latest accepted physical sample time from HY_STATE_SRC, microseconds
uint64 aligned_timestamp_sample               # mean selected-source timestamp coordinate of the paired accepted-sample window, microseconds

float32 depth_setpoint                        # commanded NED depth, positive down, m
float32 depth                                 # current compensated NED depth used by control, positive down, m
float32 depth_velocity                        # current sliding-window depth velocity used by control, positive down, m/s
float32 depth_reference                       # current DepthMRAC reference-model depth, positive down, m
float32 depth_reference_velocity              # current DepthMRAC reference-model velocity, positive down, m/s

float32 current_position_error                 # current h-h_m before this cycle's reference-model advance, m
float32 current_velocity_error                 # current nu_h-nu_h_m before this cycle's reference-model advance, m/s
float32 aligned_depth                          # actual depth at the paired-window mean time, positive down, m
float32 aligned_depth_reference                # mean reference depth sampled on the same accepted-sample sequence, positive down, m
float32 aligned_velocity                       # actual depth slope from the paired window, positive down, m/s
float32 aligned_velocity_reference             # reference depth slope from the same paired window, positive down, m/s
float32 aligned_position_error                 # aligned_depth-aligned_depth_reference actually supplied to adaptation, m
float32 aligned_velocity_error                 # aligned_velocity-aligned_velocity_reference actually supplied to adaptation, m/s
float32 lyapunov_error_term                    # B*(P12*e_h+P22*e_v), which determines raw adaptive derivative sign

float32 adaptation_dt                         # physical sample interval supplied to adaptation, s; zero freezes integration
float32 q_velocity                             # active Lyapunov Q velocity weight HY_D_QV
float32 allocation_residual                    # processed depth PCH residual supplied to DepthMRAC, N
float32 baseline_force                         # depth baseline force before adaptive compensation, N
float32 force_command_unscaled                 # depth force command before battery scaling, N
float32 force_command_published                # depth force command published to HydroAllocator, N
float32 theta_norm                             # norm of depth [Theta_0..Theta_4]
float32[6] adaptive                            # [Lambda_hat, Theta_0, Theta_1, Theta_2, Theta_3, Theta_4]
float32[6] adaptive_dot                        # latest physical-sample derivative after projection and rate limits

uint8 mocap_sample_accepted                    # legacy name: 1 if selected main position accepted; RTK=N/E, mocap=all axes
uint8 depth_sample_accepted                    # 1 if the actual depth axis accepted this physical sample
uint8 velocity_updated                         # 1 if a new physical depth sample updated the vertical-velocity estimate this cycle
uint8 aligned_state_updated                    # 1 if a new paired actual/reference state was fitted this cycle
uint8 aligned_state_valid                      # 1 if a cached paired state exists after window warmup
uint8 adaptation_error_valid                   # 1 if this cycle supplied a new aligned error pair to DepthMRAC
uint8 adaptation_updated                       # 1 if this cycle actually integrated adaptive parameters
uint8 adaptation_in_deadzone                   # 1 if valid aligned error was inside HY_D_EDZ
uint8 adaptation_residual_frozen               # 1 if a large allocation residual froze adaptation
uint8 allocation_feedback_enabled              # 1 if fresh allocator residual feedback was used this cycle
uint8 adaptive_control_enabled                 # 1 if depth adaptive compensation is enabled by HY_ADAPT_EN
uint8 motor_output_enabled                     # 1 if the motor-output gate is open
uint8 mrac_state_valid                         # 1 if depth, velocity and pitch-rate inputs required by MRAC are finite
uint8 mrac_active                              # 1 if both MRAC controllers ran this control cycle
