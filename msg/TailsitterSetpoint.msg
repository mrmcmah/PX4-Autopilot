# Outer-loop output of the tailsitter controllers (NED). NaN means not controlled.

uint64 timestamp		# time since system start (microseconds)

float32[3] position		# [m] position setpoint
float32[3] velocity		# [m/s] velocity setpoint
float32[3] acceleration		# [m/s^2] horizontal acceleration command (pos)
float32 thrust			# [0, 1] collective thrust for level flight (alt)

# TOPICS tailsitter_alt_setpoint tailsitter_pos_setpoint
