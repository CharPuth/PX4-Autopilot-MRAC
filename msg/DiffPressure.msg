# Eight-channel pressure-array sample published by the diffpressure driver.

uint64 timestamp                 # [us] Publication time since system start
uint8 num                        # Number of valid array slots; fixed to 8 by this driver

float32[8] pressure              # [hPa] Absolute pressure for multiplexer channels 0 through 7
float32[8] temperature           # [degC] Sensor temperature for channels 0 through 7

# TOPICS diff_pressure
