# tailsitter_control

Hover controller for the CA320T duo tailsitter (2 motors, 2 elevons), structured like the ROB 474
`uas_control` module: one module, one `Run()` on the gyro, controllers that know nothing about uORB.

Runs alongside the stock controllers and takes over only while armed in Offboard, where it flies
like Stabilized: sticks set tilt and yaw rate, the throttle stick sets thrust. Every other mode flies
on the stock stack, so switching out of Offboard is the bail-out.

| File | Role |
|---|---|
| `TailsitterControl.{hpp,cpp}` | Module: uORB in/out, activation, stick setpoint, cascade, publish |
| `AttitudeController.{hpp,cpp}` | Quaternion P law: attitude error to body-rate setpoint |
| `RateController.{hpp,cpp}` | PID with feedforward: body-rate error to normalized torque |
| `VehicleState.hpp` | `VehicleState`, `Setpoints`, `ControlOutput` passed between loops |
| `module.yaml` | `TSC_*` parameters |

Outputs: `vehicle_torque_setpoint_virtual_mc` and `vehicle_thrust_setpoint_virtual_mc` (motors), and
pitch/yaw torque on `vehicle_torque_setpoint_virtual_fw`, which `vtol_att_control` sends to the
elevons. Required params: `TSC_EN 1`, `VT_ELEV_MC_LOCK 0`, `MAN_OVERRIDE_SPD -1`.
