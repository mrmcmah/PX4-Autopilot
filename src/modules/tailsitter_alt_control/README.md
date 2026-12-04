# tailsitter_alt_control

Altitude hold for Offboard when `TSC_OFFB_MODE` is Altitude or Position. The throttle stick sets
the climb rate (`TSC_VZ_MAX`), and a PID on EKF2 `z` with hover-thrust feedforward gives collective
thrust on `tailsitter_alt_setpoint`. On the ground it idles until the stick asks to climb.
