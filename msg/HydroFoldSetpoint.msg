# Independent folding-servo commands for the SPI5 hardware PWM outputs.
uint64 timestamp               # time since system start (microseconds)
bool active                    # true only while manual folding control is valid
float32 wing_fold              # PF8 command, normalized [-1, 1]; 0 is midpoint
float32 hydrofoil_fold         # PF9 command, normalized [-1, 1]; 0 is midpoint
