#include "TailsitterControl.hpp"

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/sticks/Sticks.hpp>

#include "../mc_att_control/AttitudeControl/AttitudeControlMath.hpp"

using namespace matrix;
using math::radians;

ModuleBase::Descriptor TailsitterControl::desc{task_spawn, custom_command, print_usage};

TailsitterControl::TailsitterControl(bool vtol) :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_vehicle_thrust_setpoint_pub(vtol ? ORB_ID(vehicle_thrust_setpoint_virtual_mc) : ORB_ID(vehicle_thrust_setpoint)),
	_vehicle_torque_setpoint_pub(vtol ? ORB_ID(vehicle_torque_setpoint_virtual_mc) : ORB_ID(vehicle_torque_setpoint)),
	_vehicle_attitude_setpoint_pub(vtol ? ORB_ID(mc_virtual_attitude_setpoint) : ORB_ID(vehicle_attitude_setpoint))
{
	_rate_ctrl_status_pub.advertise();

	_throttle_min.setSlewRate(0.05f);
	_throttle_max.setSlewRate(0.5f);
	_hover_thrust.setSlewRate(0.05f);

	parametersUpdate(true);
}

TailsitterControl::~TailsitterControl()
{
	perf_free(_loop_perf);
}

bool TailsitterControl::init()
{
	if (!_vehicle_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void TailsitterControl::parametersUpdate(bool force)
{
	if (!_parameter_update_sub.updated() && !force) {
		return;
	}

	parameter_update_s param_update;
	_parameter_update_sub.copy(&param_update);
	updateParams();

	_attitude_controller.setGains(Vector3f(_param_tsc_roll_p.get(), _param_tsc_pitch_p.get(), _param_tsc_yaw_p.get()));
	_attitude_controller.setRateLimits(Vector3f(radians(_param_tsc_rr_max.get()), radians(_param_tsc_pr_max.get()),
					   radians(_param_tsc_yr_max.get())));

	_rate_controller.setGains(
		Vector3f(_param_tsc_rr_p.get(), _param_tsc_pr_p.get(), _param_tsc_yr_p.get()),
		Vector3f(_param_tsc_rr_i.get(), _param_tsc_pr_i.get(), _param_tsc_yr_i.get()),
		Vector3f(_param_tsc_rr_d.get(), _param_tsc_pr_d.get(), _param_tsc_yr_d.get()));
	_rate_controller.setFeedforward(Vector3f(_param_tsc_rr_ff.get(), _param_tsc_pr_ff.get(), _param_tsc_yr_ff.get()));
	_rate_controller.setIntegralLimits(Vector3f(_param_tsc_rr_lim.get(), _param_tsc_pr_lim.get(), _param_tsc_yr_lim.get()));

	if (!PX4_ISFINITE(_hover_thrust_estimate)) {
		_hover_thrust.setForcedValue(_param_mpc_thr_hover.get());
	}
}

bool TailsitterControl::updateVehicleState(const vehicle_angular_velocity_s &angular_velocity)
{
	_state.dt = math::constrain((angular_velocity.timestamp_sample - _last_run) * 1e-6f, 0.000125f, 0.02f);
	_last_run = angular_velocity.timestamp_sample;
	_state.rates = Vector3f(angular_velocity.xyz);
	_state.angular_accel = Vector3f(angular_velocity.xyz_derivative);

	_manual_control_setpoint_sub.update(&_manual_control_setpoint);

	if (_vehicle_status_sub.update(&_vehicle_status)) {
		if (_vehicle_status.arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
			_spooled_up = false;

		} else if (!_spooled_up) {
			_spooled_up = hrt_elapsed_time(&_vehicle_status.armed_time) > _param_com_spoolup_time.get() * 1_s;
		}
	}

	vehicle_land_detected_s land_detected;

	if (_vehicle_land_detected_sub.update(&land_detected)) {
		_landed = land_detected.landed;
		_maybe_landed = land_detected.maybe_landed;
	}

	vehicle_local_position_s local_position;

	if (_vehicle_local_position_sub.update(&local_position)) {
		_unaided_heading = local_position.unaided_heading;
	}

	hover_thrust_estimate_s hover_thrust;

	if (_hover_thrust_estimate_sub.update(&hover_thrust)) {
		_hover_thrust_estimate = hover_thrust.valid ? math::constrain(hover_thrust.hover_thrust, .05f, .9f)
					 : _param_mpc_thr_hover.get();
	}

	vehicle_attitude_s attitude;

	if (!_vehicle_attitude_sub.update(&attitude)) {
		return false;
	}

	_attitude_dt = math::constrain((attitude.timestamp_sample - _last_attitude) * 1e-6f, 0.0002f, 0.02f);
	_last_attitude = attitude.timestamp_sample;
	_state.q = Quatf(attitude.q);
	_attitude_valid = true;
	handleHeadingReset(attitude);

	return true;
}

bool TailsitterControl::isActive() const
{
	const bool rotary_wing = _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;

	return _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED
	       && _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD
	       && (rotary_wing || _vehicle_status.in_transition_mode);
}

void TailsitterControl::announceActivation(bool active)
{
	if (active) {
		mavlink_log_info(&_mavlink_log_pub, "tailsitter control ENGAGED\t");

		if (_param_man_override_spd.get() > 0.f) {
			mavlink_log_warning(&_mavlink_log_pub, "MAN_OVERRIDE_SPD > 0: stick movement exits Offboard\t");
		}

	} else {
		mavlink_log_info(&_mavlink_log_pub, "tailsitter control released\t");
	}
}

void TailsitterControl::resetControllers()
{
	_attitude_controller.reset();
	_rate_controller.reset();
	_roll_stick_filter.reset(0.f);
	_pitch_stick_filter.reset(0.f);
	_yaw_setpoint = NAN;
	_stick_yaw.reset(Eulerf(_state.q).psi(), _unaided_heading);
	_setpoints = {};
	_setpoints.q = _state.q;
}

void TailsitterControl::publishOffboardHeartbeat()
{
	const hrt_abstime now = hrt_absolute_time();

	// Only offered in hover: in transition or forward flight the heartbeat stops, Offboard is lost
	// and the failsafe (COM_OBL_RC_ACT) hands the vehicle back to the stock controllers.
	const bool hovering = _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
			      && !_vehicle_status.in_transition_mode;

	if (!hovering || now < _last_heartbeat + 20_ms) {
		return;
	}

	_last_heartbeat = now;

	offboard_control_mode_s offboard_control_mode{};
	offboard_control_mode.thrust_and_torque = true;
	offboard_control_mode.timestamp = now;
	_offboard_control_mode_pub.publish(offboard_control_mode);
}

void TailsitterControl::runCascade(bool new_attitude)
{
	if (new_attitude) {
		generateAttitudeSetpoint();
		_attitude_controller.update(_state, _setpoints);
	}

	for (int i = 0; i < 3; i++) {
		if (!PX4_ISFINITE(_setpoints.rates(i))) {
			_setpoints.rates(i) = _state.rates(i);
		}
	}

	updateSaturation();
	_rate_controller.setIntegrationEnabled(!_landed && !_maybe_landed);
	_rate_controller.update(_state, _setpoints, _output);
}

void TailsitterControl::generateAttitudeSetpoint()
{
	vehicle_attitude_setpoint_s attitude_setpoint{};

	const bool arming_gesture = (_manual_control_setpoint.throttle < -.9f) && (_param_mc_airmode.get() != 2);

	if (arming_gesture) {
		_yaw_setpoint = NAN;
		_stick_yaw.resetYawspeed();
	}

	const float yaw = Eulerf(_state.q).psi();
	const float yaw_stick = arming_gesture ? 0.f
				: Sticks::expoDeadzone(_manual_control_setpoint.yaw, .6f, _param_man_deadzone.get());
	_stick_yaw.generateYawSetpoint(attitude_setpoint.yaw_sp_move_rate, _yaw_setpoint, yaw_stick, yaw, _attitude_dt,
				       _unaided_heading);

	const float yaw_setpoint = PX4_ISFINITE(_yaw_setpoint) ? _yaw_setpoint : yaw;
	const Quatf q_yaw{cosf(yaw_setpoint / 2.f), 0.f, 0.f, sinf(yaw_setpoint / 2.f)};

	_setpoints.q = tiltFromSticks(q_yaw);
	_setpoints.yaw_rate_ff = PX4_ISFINITE(attitude_setpoint.yaw_sp_move_rate) ? attitude_setpoint.yaw_sp_move_rate : 0.f;
	_setpoints.thrust_body = Vector3f(0.f, 0.f, -throttleCurve(_manual_control_setpoint.throttle));

	_setpoints.q.copyTo(attitude_setpoint.q_d);
	_setpoints.thrust_body.copyTo(attitude_setpoint.thrust_body);
	attitude_setpoint.timestamp = hrt_absolute_time();
	_vehicle_attitude_setpoint_pub.publish(attitude_setpoint);
}

Quatf TailsitterControl::tiltFromSticks(const Quatf &q_yaw)
{
	const float tilt_max = radians(_param_mpc_man_tilt_max.get());
	_roll_stick_filter.setParameters(_attitude_dt, _param_mc_man_tilt_tau.get());
	_pitch_stick_filter.setParameters(_attitude_dt, _param_mc_man_tilt_tau.get());
	Vector2f tilt{_roll_stick_filter.update(_manual_control_setpoint.roll * tilt_max),
		      -_pitch_stick_filter.update(_manual_control_setpoint.pitch * tilt_max)};

	if (tilt.norm() > tilt_max) {
		tilt *= tilt_max / tilt.norm();
	}

	Quatf q_tilt{AxisAnglef(tilt(0), tilt(1), 0.f)};
	AttitudeControlMath::correctTiltSetpointForYawError(q_tilt, _state.q, q_yaw);

	return q_yaw * q_tilt;
}

float TailsitterControl::throttleCurve(float stick) const
{
	float thrust = 0.f;

	if (_param_mpc_thr_curve.get() == 1) {
		thrust = math::interpolate(stick, -1.f, 1.f, _throttle_min.getState(), _param_mpc_thr_max.get());

	} else {
		const float hover = (_param_mpc_thr_curve.get() == 2) ? _param_mpc_thr_hover.get() : _hover_thrust.getState();
		thrust = math::interpolateNXY(stick, {-1.f, 0.f, 1.f},
		{_throttle_min.getState(), hover, _param_mpc_thr_max.get()});
	}

	return math::min(thrust, _throttle_max.getState());
}

void TailsitterControl::updateThrottleLimits(float dt)
{
	_throttle_min.update(_landed ? 0.f : _param_mpc_manthr_min.get(), dt);

	if (_spooled_up) {
		_throttle_max.update(1.f, dt);

	} else {
		_throttle_max.setForcedValue(0.f);
	}

	if (PX4_ISFINITE(_hover_thrust_estimate)) {
		_hover_thrust.update(_hover_thrust_estimate, dt);
	}
}

void TailsitterControl::handleHeadingReset(const vehicle_attitude_s &attitude)
{
	if (_quat_reset_counter == attitude.quat_reset_counter) {
		return;
	}

	_quat_reset_counter = attitude.quat_reset_counter;
	const float delta_psi = Eulerf(Quatf(attitude.delta_q_reset)).psi();

	if (PX4_ISFINITE(_yaw_setpoint)) {
		_yaw_setpoint = wrap_pi(_yaw_setpoint + delta_psi);
	}

	_stick_yaw.ekfResetHandler(delta_psi);
}

void TailsitterControl::updateSaturation()
{
	// Motors make roll, elevons make pitch and yaw; each has its own allocator instance
	control_allocator_status_s status;

	if (_motor_allocator_status_sub.update(&status)) {
		_saturation(0) = fabsf(status.unallocated_torque[0]) > FLT_EPSILON ? matrix::sign(status.unallocated_torque[0]) : 0.f;
	}

	if (_elevon_allocator_status_sub.update(&status)) {
		for (int i = 1; i < 3; i++) {
			_saturation(i) = fabsf(status.unallocated_torque[i]) > FLT_EPSILON ? matrix::sign(status.unallocated_torque[i]) : 0.f;
		}
	}

	_rate_controller.setSaturation(_saturation);
}

void TailsitterControl::publishControl(hrt_abstime timestamp_sample)
{
	vehicle_thrust_setpoint_s thrust{};
	vehicle_torque_setpoint_s torque{};

	for (int i = 0; i < 3; i++) {
		thrust.xyz[i] = PX4_ISFINITE(_output.thrust(i)) ? _output.thrust(i) : 0.f;
		torque.xyz[i] = PX4_ISFINITE(_output.torque(i)) ? math::constrain(_output.torque(i), -1.f, 1.f) : 0.f;
	}

	// Thrust first: vtol_att_control wakes on the torque topic
	thrust.timestamp_sample = timestamp_sample;
	thrust.timestamp = hrt_absolute_time();
	_vehicle_thrust_setpoint_pub.publish(thrust);

	// vtol_att_control sends virtual_fw torque to the elevons in hover; fw_rate_control is silent in Offboard.
	// The elevons have no MC roll authority, and this topic is already in the MC frame.
	vehicle_torque_setpoint_s elevon_torque = torque;
	elevon_torque.xyz[0] = 0.f;
	elevon_torque.timestamp_sample = timestamp_sample;
	elevon_torque.timestamp = hrt_absolute_time();
	_elevon_torque_setpoint_pub.publish(elevon_torque);

	torque.timestamp_sample = timestamp_sample;
	torque.timestamp = hrt_absolute_time();
	_vehicle_torque_setpoint_pub.publish(torque);
}

void TailsitterControl::publishSetpointsForLogging()
{
	vehicle_rates_setpoint_s rates_setpoint{};
	rates_setpoint.roll = _setpoints.rates(0);
	rates_setpoint.pitch = _setpoints.rates(1);
	rates_setpoint.yaw = _setpoints.rates(2);
	_setpoints.thrust_body.copyTo(rates_setpoint.thrust_body);
	rates_setpoint.timestamp = hrt_absolute_time();
	_vehicle_rates_setpoint_pub.publish(rates_setpoint);

	rate_ctrl_status_s status{};
	status.rollspeed_integ = _rate_controller.integral()(0);
	status.pitchspeed_integ = _rate_controller.integral()(1);
	status.yawspeed_integ = _rate_controller.integral()(2);
	status.timestamp = hrt_absolute_time();
	_rate_ctrl_status_pub.publish(status);
}

void TailsitterControl::Run()
{
	if (should_exit()) {
		_vehicle_angular_velocity_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	parametersUpdate();

	vehicle_angular_velocity_s angular_velocity;

	if (_vehicle_angular_velocity_sub.update(&angular_velocity)) {
		// Rate loop runs on every gyro sample, attitude loop on every new attitude estimate
		const bool new_attitude = updateVehicleState(angular_velocity);
		publishOffboardHeartbeat();

		const bool active = isActive() && _attitude_valid;
		const bool engaged = active && !_active;

		if (active != _active) {
			resetControllers();
			announceActivation(active);
		}

		_active = active;

		if (active) {
			runCascade(new_attitude || engaged);
			publishControl(angular_velocity.timestamp_sample);

			if (new_attitude) {
				publishSetpointsForLogging();
			}
		}

		if (new_attitude) {
			updateThrottleLimits(_attitude_dt);
		}
	}

	perf_end(_loop_perf);
}

int TailsitterControl::print_status()
{
	const Eulerf att{_state.q};
	const Eulerf att_sp{_setpoints.q};

	PX4_INFO("active: %s", _active ? "yes" : "no");
	PX4_INFO("attitude    r/p/y [deg]: %6.1f %6.1f %6.1f", (double)math::degrees(att.phi()),
		 (double)math::degrees(att.theta()), (double)math::degrees(att.psi()));
	PX4_INFO("attitude sp r/p/y [deg]: %6.1f %6.1f %6.1f", (double)math::degrees(att_sp.phi()),
		 (double)math::degrees(att_sp.theta()), (double)math::degrees(att_sp.psi()));
	PX4_INFO("rates    r/p/y [deg/s]: %6.1f %6.1f %6.1f", (double)math::degrees(_state.rates(0)),
		 (double)math::degrees(_state.rates(1)), (double)math::degrees(_state.rates(2)));
	PX4_INFO("rates sp r/p/y [deg/s]: %6.1f %6.1f %6.1f", (double)math::degrees(_setpoints.rates(0)),
		 (double)math::degrees(_setpoints.rates(1)), (double)math::degrees(_setpoints.rates(2)));
	PX4_INFO("torque r/p/y, thrust z: %6.3f %6.3f %6.3f | %6.3f", (double)_output.torque(0),
		 (double)_output.torque(1), (double)_output.torque(2), (double)_output.thrust(2));
	perf_print_counter(_loop_perf);

	return 0;
}

int TailsitterControl::task_spawn(int argc, char *argv[])
{
	const bool vtol = (argc > 1) && (strcmp(argv[1], "vtol") == 0);
	TailsitterControl *instance = new TailsitterControl(vtol);

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return PX4_ERROR;
}

int TailsitterControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int TailsitterControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Tailsitter hover controller (attitude + rate) for the CA320T. Runs alongside the stock controllers
and takes over only while armed in Offboard, where it flies like Stabilized: sticks set tilt and yaw
rate, the throttle stick sets thrust. Publishes the offboard_control_mode heartbeat
(thrust_and_torque) while hovering, so Offboard can be entered.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tailsitter_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_ARG("vtol", "VTOL mode", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int tailsitter_control_main(int argc, char *argv[])
{
	return ModuleBase::main(TailsitterControl::desc, argc, argv);
}
