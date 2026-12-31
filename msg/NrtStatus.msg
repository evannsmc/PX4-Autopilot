# Newton-Raphson tracking (NRT, NRT+) controller status, logged at the rate of the controller

uint64 timestamp	# [us] time since system start
uint64 timestamp_sample	# [us] gyro sample behind this output

uint32 updates		# updates that arrived since the start
float32 age_ms		# [ms] age of the state behind the update in use
float32 cond		# condition number of G_u of the update in use

float32[4] reference	# r(t): position NED [m] and yaw [rad]
float32[4] position	# estimated position NED [m] and yaw [rad]
float32[4] target	# r(t+T)
float32[4] direction	# G_u^-1 e, units of the input
float32[4] u		# input: total thrust [N], then body rates [rad/s] or torques [N m]
float32[3] disturbance	# [m/s^2] estimated acceleration disturbance, NED

uint8 flags		# see FLAG_* below

uint8 FLAG_ENGAGED = 1		# this module commands the vehicle
uint8 FLAG_STATE_INVALID = 2	# no valid position: levelling out at hover thrust
uint8 FLAG_NO_UPDATE = 4	# no usable update yet
uint8 FLAG_SINGULAR = 8		# the last prediction could not be inverted, the update before stays in use
uint8 FLAG_LIMITED = 16		# the input is at a limit
uint8 FLAG_HOVER_LINEARIZATION = 32	# the hover is closer than the last update, see NRT_NEAR
