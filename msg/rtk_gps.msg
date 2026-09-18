# Differential/RTK GPS state selected field-by-field from NMEA RMC/GGA and Unicore ASCII BESTNAVA.
uint64 timestamp                         # uORB publication time, microseconds
uint64 timestamp_sample                  # position measurement time estimated from UART reception and receiver output delay, microseconds
uint64 timestamp_altitude_sample         # altitude measurement time, microseconds
uint64 timestamp_velocity_sample         # horizontal-velocity measurement time, microseconds
uint64 timestamp_velocity_ne_sample      # north/east velocity measurement time, microseconds
uint64 timestamp_course_sample           # course-over-ground measurement time, microseconds
uint64 timestamp_velocity_down_sample    # vertical-velocity measurement time; BESTNAVA additionally subtracts velocity latency, microseconds

uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_RMC=1
uint8 SOURCE_BESTNAVA=2
uint8 SOURCE_GGA=3
uint8 source                             # selected latitude/longitude source; kept as the primary-source field
uint8 altitude_source                    # selected altitude source
uint8 speed_source                       # selected horizontal ground-speed source
uint8 velocity_ne_source                 # selected north/east velocity source
uint8 course_source                      # selected course-over-ground source
uint8 velocity_down_source               # selected vertical-velocity source
uint8 fix_source                         # selected fix_type and satellites_used source

# Per-field reliability assigned by the UART publication layer, not by the BESTNAVA frame parser.
uint8 DATA_VALIDITY_INVALID=0             # missing, undecodable, receiver solution invalid, or unusable quality
uint8 DATA_VALIDITY_LOW=1                 # decoded solution exists, but accuracy/freshness is unsuitable for Hydro control
uint8 DATA_VALIDITY_MEDIUM=2              # usable differential/velocity quality within normal control limits
uint8 DATA_VALIDITY_HIGH=3                # tightly bounded quality, normally verified RTK fixed or precise velocity

# Unicore solution status values from table 0-5; 255 preserves an unknown text value without treating it as computed.
uint8 SOLUTION_STATUS_COMPUTED=0
uint8 SOLUTION_STATUS_INSUFFICIENT_OBS=1
uint8 SOLUTION_STATUS_NO_CONVERGENCE=2
uint8 SOLUTION_STATUS_COV_TRACE=4
uint8 SOLUTION_STATUS_UNKNOWN=255

# Unicore position/velocity type values from table 0-4.
uint8 SOLUTION_TYPE_NONE=0
uint8 SOLUTION_TYPE_FIXEDPOS=1
uint8 SOLUTION_TYPE_FIXEDHEIGHT=2
uint8 SOLUTION_TYPE_DOPPLER_VELOCITY=8
uint8 SOLUTION_TYPE_SINGLE=16
uint8 SOLUTION_TYPE_PSRDIFF=17
uint8 SOLUTION_TYPE_SBAS=18
uint8 SOLUTION_TYPE_L1_FLOAT=32
uint8 SOLUTION_TYPE_IONOFREE_FLOAT=33
uint8 SOLUTION_TYPE_NARROW_FLOAT=34
uint8 SOLUTION_TYPE_L1_INT=48
uint8 SOLUTION_TYPE_WIDE_INT=49
uint8 SOLUTION_TYPE_NARROW_INT=50
uint8 SOLUTION_TYPE_INS=52
uint8 SOLUTION_TYPE_INS_PSRSP=53
uint8 SOLUTION_TYPE_INS_PSRDIFF=54
uint8 SOLUTION_TYPE_INS_RTKFLOAT=55
uint8 SOLUTION_TYPE_INS_RTKFIXED=56
uint8 SOLUTION_TYPE_PPP_CONVERGING=68
uint8 SOLUTION_TYPE_PPP=69
uint8 SOLUTION_TYPE_UNKNOWN=255

float64 latitude_deg                     # WGS84 latitude, degrees
float64 longitude_deg                    # WGS84 longitude, degrees
float64 altitude_msl_m                   # orthometric altitude above mean sea level, m

float32 speed_m_s                        # horizontal ground-speed magnitude, m/s
float32[2] velocity_ne_m_s                # north/east ground velocity derived from course, m/s
float32 velocity_down_m_s                # NED vertical velocity; positive down, m/s
float32 course_rad                       # course over ground clockwise from north, [-pi, pi], rad

uint8 latitude_validity                  # DATA_VALIDITY_* for latitude_deg
uint8 longitude_validity                 # DATA_VALIDITY_* for longitude_deg
uint8 altitude_validity                  # DATA_VALIDITY_* for altitude_msl_m
uint8 speed_validity                     # DATA_VALIDITY_* for speed_m_s
uint8 velocity_n_validity                # DATA_VALIDITY_* for velocity_ne_m_s[0]
uint8 velocity_e_validity                # DATA_VALIDITY_* for velocity_ne_m_s[1]
uint8 velocity_down_validity             # DATA_VALIDITY_* for velocity_down_m_s
uint8 course_validity                    # DATA_VALIDITY_* for course_rad

# Raw BESTNAVA quality metadata retained so the consumer can audit every validity grade.
float32 latitude_std_m                   # latitude standard deviation, m
float32 longitude_std_m                  # longitude standard deviation, m
float32 altitude_std_m                   # height standard deviation, m
float32 position_differential_age_s      # position differential correction age, s; zero is retained as a valid receiver value
float32 position_solution_age_s          # position solution age, s
float32 velocity_latency_s               # velocity latency relative to the message epoch, s
float32 velocity_differential_age_s      # velocity differential correction age, s
float32 horizontal_speed_std_m_s         # horizontal speed standard deviation, m/s
float32 vertical_speed_std_m_s           # vertical speed standard deviation, m/s
uint8 position_solution_status           # SOLUTION_STATUS_* decoded from BESTNAVA p-sol status
uint8 position_type                      # SOLUTION_TYPE_* decoded from BESTNAVA pos type
uint8 velocity_solution_status           # SOLUTION_STATUS_* decoded from BESTNAVA V-sol status
uint8 velocity_type                      # SOLUTION_TYPE_* decoded from BESTNAVA vel type
uint8 satellites_tracked                 # satellites tracked by the receiver
uint8 fix_type                           # PX4 convention: 0 invalid, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed
uint8 satellites_used                    # satellites used by the current position solution
uint8 extended_solution_status           # raw BESTNAVA ext sol stat bit mask
bool rtk_solution_checked                # ext sol stat bit 0: receiver checked the RTK solution
bool position_data_valid                 # latitude/longitude fields are finite and in range, independent of source solution status
bool position_valid                      # source solution status and latitude/longitude fields are valid
bool altitude_valid                      # mean-sea-level altitude is valid
bool velocity_valid                      # horizontal ground-speed magnitude is valid
bool velocity_ne_valid                   # north/east velocity components are valid
bool course_valid                        # course over ground is valid
bool velocity_down_valid                 # vertical velocity is valid
