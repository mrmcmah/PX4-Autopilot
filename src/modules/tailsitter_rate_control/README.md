# tailsitter_rate_control

Body-rate PID for the CA320T duo-tailsitter in hover. Runs alongside `mc_rate_control` and takes
over only while armed in Offboard.

Publishes the `offboard_control_mode` heartbeat (`thrust_and_torque`) while hovering, so Offboard
can be entered. When active, reads `vehicle_rates_setpoint` and publishes
`vehicle_torque_setpoint_virtual_mc`, `vehicle_thrust_setpoint_virtual_mc`, and the pitch and yaw
torque on `vehicle_torque_setpoint_virtual_fw`, which `vtol_att_control` sends to the elevons. The
default gains are tuned in SIH (`sihsim_xvert`), not on the CA320T.
