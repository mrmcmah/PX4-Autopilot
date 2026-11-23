# tailsitter_att_control

Custom attitude and rate controller for the CA320T duo-tailsitter.

Drop-in replacement for `mc_att_control` and `mc_rate_control`. Works in the MC body frame and
publishes `vehicle_rates_setpoint`, `vehicle_torque_setpoint` and `vehicle_thrust_setpoint` like the
modules it replaces. See `docs/scope.md` and `docs/px4_tailsitter_control_stack.md` in the parent
project repo.
