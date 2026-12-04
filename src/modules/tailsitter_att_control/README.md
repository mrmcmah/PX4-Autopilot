# tailsitter_att_control

Attitude controller for the CA320T duo-tailsitter in hover. Runs alongside `mc_att_control` and
takes over only while armed in Offboard. Works in the MC body frame.

- Builds the attitude setpoint by `TSC_OFFB_MODE`: tilt from the sticks or from
  `tailsitter_pos_setpoint`, thrust from the throttle stick or from `tailsitter_alt_setpoint`, yaw
  from the yaw stick. Publishes it on `mc_virtual_attitude_setpoint`.
- Tracks `vehicle_attitude_setpoint` with a quaternion P law and publishes `vehicle_rates_setpoint`.

See `docs/scope.md` in the parent project repo.
