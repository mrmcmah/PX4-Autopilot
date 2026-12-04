# tailsitter_pos_control

Horizontal position hold for Offboard when `TSC_OFFB_MODE` is Position. The sticks set velocity
in the heading frame (`TSC_VXY_MAX`), and centred sticks hold position. Position P, then velocity
PID, gives a horizontal acceleration on `tailsitter_pos_setpoint`, limited by `TSC_TILT_MAX`.
Needs a horizontal position estimate (GPS).
