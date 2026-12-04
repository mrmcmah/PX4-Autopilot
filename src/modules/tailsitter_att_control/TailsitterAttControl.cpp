#include "TailsitterAttControl.hpp"

#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <lib/mathlib/mathlib.h>
#include <lib/sticks/Sticks.hpp>

#include "../mc_att_control/AttitudeControl/AttitudeControlMath.hpp"

using namespace matrix;
using math::radians;

ModuleBase::Descriptor TailsitterAttControl::desc{task_spawn, custom_command, print_usage};

TailsitterAttControl::TailsitterAttControl(bool vtol) :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_vehicle_attitude_setpoint_pub(vtol ? ORB_ID(mc_virtual_attitude_setpoint) : ORB_ID(vehicle_attitude_setpoint))
{
	_throttle_min.setSlewRate(0.05f);
	_throttle_max.setSlewRate(0.5f);
	_hover_thrust.setSlewRate(0.05f);

	parametersUpdate(true);
}

TailsitterAttControl::~TailsitterAttControl()
{
	perf_free(_loop_perf);
}

bool TailsitterAttControl::init()
{
	if (!_vehicle_attitude_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void TailsitterAttControl::parametersUpdate(bool force)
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

	if (!PX4_ISFINITE(_hover_thrust_estimate)) {
		_hover_thrust.setForcedValue(_param_mpc_thr_hover.get());
	}

	// A mode change in flight waits for the newly used outer loop's first setpoint, like engaging does.
	if (_param_tsc_offb_mode.get() != _offb_mode) {
		_offb_mode = _param_tsc_offb_mode.get();
		_engaged_time = hrt_absolute_time();
		_fallback_reported = false;
	}
}

void TailsitterAttControl::updateVehicleState(const vehicle_attitude_s &attitude)
{
	_state.dt = math::constrain((attitude.timestamp_sample - _last_run) * 1e-6f, 0.0002f, 0.02f);
	_last_run = attitude.timestamp_sample;
	_state.q = Quatf(attitude.q);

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
}

bool TailsitterAttControl::isActive() const
{
	const bool rotary_wing = _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;

	return _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED
	       && _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD
	       && (rotary_wing || _vehicle_status.in_transition_mode);
}

void TailsitterAttControl::announceActivation(bool active)
{
	static constexpr const char *MODE_NAMES[] {"Stabilized", "Altitude", "Position"};

	if (active) {
		const int mode = math::constrain(static_cast<int>(_param_tsc_offb_mode.get()), 0, 2);
		mavlink_log_info(&_mavlink_log_pub, "tailsitter control ENGAGED (%s)\t", MODE_NAMES[mode]);

		if (_param_man_override_spd.get() > 0.f) {
			mavlink_log_warning(&_mavlink_log_pub, "MAN_OVERRIDE_SPD > 0: stick movement exits Offboard\t");
		}

	} else {
		mavlink_log_info(&_mavlink_log_pub, "tailsitter control released\t");
	}
}

float TailsitterAttControl::throttleCurve(float stick) const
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

void TailsitterAttControl::updateThrottleLimits()
{
	_throttle_min.update(_landed ? 0.f : _param_mpc_manthr_min.get(), _state.dt);

	if (_spooled_up) {
		_throttle_max.update(1.f, _state.dt);

	} else {
		_throttle_max.setForcedValue(0.f);
	}

	if (PX4_ISFINITE(_hover_thrust_estimate)) {
		_hover_thrust.update(_hover_thrust_estimate, _state.dt);
	}
}

void TailsitterAttControl::generateSetpoint()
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
	_stick_yaw.generateYawSetpoint(attitude_setpoint.yaw_sp_move_rate, _yaw_setpoint, yaw_stick, yaw, _state.dt,
				       _unaided_heading);

	const float yaw_setpoint = PX4_ISFINITE(_yaw_setpoint) ? _yaw_setpoint : yaw;
	const Quatf q_yaw{cosf(yaw_setpoint / 2.f), 0.f, 0.f, sinf(yaw_setpoint / 2.f)};
	const bool use_position = (_param_tsc_offb_mode.get() >= 2) && _pos_valid;
	const bool use_altitude = (_param_tsc_offb_mode.get() >= 1) && _alt_valid;

	const Quatf q_sp = use_position ? tiltFromAcceleration(yaw_setpoint) : tiltFromSticks(q_yaw);
	q_sp.copyTo(attitude_setpoint.q_d);
	attitude_setpoint.thrust_body[2] = use_altitude ? -collectiveThrust(q_sp)
					   : -throttleCurve(_manual_control_setpoint.throttle);
	attitude_setpoint.timestamp = hrt_absolute_time();
	_vehicle_attitude_setpoint_pub.publish(attitude_setpoint);

	// Grace period: the outer loops publish their first setpoint on the next local position sample
	const bool degraded = hrt_elapsed_time(&_engaged_time) > 500_ms
			      && ((_param_tsc_offb_mode.get() >= 2 && !_pos_valid) || (_param_tsc_offb_mode.get() >= 1 && !_alt_valid));

	if (degraded && !_fallback_reported) {
		mavlink_log_warning(&_mavlink_log_pub, "tailsitter control: no %s estimate, sticks only\t",
				    _alt_valid ? "position" : "altitude");
	}

	_fallback_reported = degraded;
}

Quatf TailsitterAttControl::tiltFromSticks(const Quatf &q_yaw)
{
	const float tilt_max = radians(_param_mpc_man_tilt_max.get());
	_roll_stick_filter.setParameters(_state.dt, _param_mc_man_tilt_tau.get());
	_pitch_stick_filter.setParameters(_state.dt, _param_mc_man_tilt_tau.get());
	Vector2f tilt{_roll_stick_filter.update(_manual_control_setpoint.roll * tilt_max),
		      -_pitch_stick_filter.update(_manual_control_setpoint.pitch * tilt_max)};

	if (tilt.norm() > tilt_max) {
		tilt *= tilt_max / tilt.norm();
	}

	Quatf q_tilt{AxisAnglef(tilt(0), tilt(1), 0.f)};
	AttitudeControlMath::correctTiltSetpointForYawError(q_tilt, _state.q, q_yaw);

	return q_yaw * q_tilt;
}

Quatf TailsitterAttControl::tiltFromAcceleration(float yaw) const
{
	// Thrust points along -body_z, so body_z opposes the commanded acceleration minus gravity
	const Vector3f body_z = Vector3f(-_pos_setpoint.acceleration[0], -_pos_setpoint.acceleration[1],
					 CONSTANTS_ONE_G).normalized();
	const Vector3f y_heading{-sinf(yaw), cosf(yaw), 0.f};
	const Vector3f body_x = y_heading.cross(body_z).normalized();
	const Vector3f body_y = body_z.cross(body_x);

	Dcmf R;

	for (int i = 0; i < 3; i++) {
		R(i, 0) = body_x(i);
		R(i, 1) = body_y(i);
		R(i, 2) = body_z(i);
	}

	return Quatf(R);
}

float TailsitterAttControl::collectiveThrust(const Quatf &q_sp) const
{
	// Tilting spends thrust horizontally; scale up so the vertical part stays what the altitude loop asked for
	const float cos_tilt = math::max(q_sp.dcm_z()(2), cosf(radians(60.f)));

	return math::min(_alt_setpoint.thrust / cos_tilt, _param_mpc_thr_max.get());
}

void TailsitterAttControl::updateOuterSetpoints()
{
	const hrt_abstime now = hrt_absolute_time();

	_alt_setpoint_sub.update(&_alt_setpoint);
	_pos_setpoint_sub.update(&_pos_setpoint);

	// The outer loops stop publishing when their estimate goes invalid; a stale setpoint must not be flown
	_alt_valid = (now < _alt_setpoint.timestamp + 200_ms) && PX4_ISFINITE(_alt_setpoint.thrust);
	_pos_valid = (now < _pos_setpoint.timestamp + 200_ms) && PX4_ISFINITE(_pos_setpoint.acceleration[0])
		     && PX4_ISFINITE(_pos_setpoint.acceleration[1]);
}

void TailsitterAttControl::resetStickSetpoint()
{
	_roll_stick_filter.reset(0.f);
	_pitch_stick_filter.reset(0.f);
	_yaw_setpoint = NAN;
	_stick_yaw.reset(Eulerf(_state.q).psi(), _unaided_heading);
}

void TailsitterAttControl::updateAttitudeSetpoint()
{
	vehicle_attitude_setpoint_s setpoint;

	if (!_vehicle_attitude_setpoint_sub.update(&setpoint) || setpoint.timestamp <= _last_setpoint) {
		return;
	}

	const Quatf q{setpoint.q_d};
	const float norm = q.norm();

	// Keep the last good setpoint: an invalid quaternion means the thrust can't be trusted either
	if (!PX4_ISFINITE(norm) || norm < 1e-3f) {
		return;
	}

	_setpoints.q = q / norm;
	_setpoints.yaw_rate_ff = PX4_ISFINITE(setpoint.yaw_sp_move_rate) ? setpoint.yaw_sp_move_rate : 0.f;
	_setpoints.thrust_body = Vector3f(setpoint.thrust_body);
	_last_setpoint = setpoint.timestamp;
	_setpoint_valid = true;
}

void TailsitterAttControl::handleHeadingReset(const vehicle_attitude_s &attitude)
{
	if (_quat_reset_counter == attitude.quat_reset_counter) {
		return;
	}

	_quat_reset_counter = attitude.quat_reset_counter;
	const Quatf delta_q{attitude.delta_q_reset};
	const float delta_psi = Eulerf(delta_q).psi();

	if (PX4_ISFINITE(_yaw_setpoint)) {
		_yaw_setpoint = wrap_pi(_yaw_setpoint + delta_psi);
	}

	_stick_yaw.ekfResetHandler(delta_psi);

	if (attitude.timestamp > _last_setpoint) {
		_setpoints.q = (delta_q * _setpoints.q).normalized();
	}
}

void TailsitterAttControl::publishRatesSetpoint()
{
	if (!_setpoints.rates.isAllFinite() || !_setpoints.thrust_body.isAllFinite()) {
		return;
	}

	vehicle_rates_setpoint_s rates_setpoint{};
	rates_setpoint.roll = _setpoints.rates(0);
	rates_setpoint.pitch = _setpoints.rates(1);
	rates_setpoint.yaw = _setpoints.rates(2);
	_setpoints.thrust_body.copyTo(rates_setpoint.thrust_body);
	rates_setpoint.timestamp = hrt_absolute_time();
	_vehicle_rates_setpoint_pub.publish(rates_setpoint);
}

void TailsitterAttControl::publishSetpointsForLogging()
{
	if (_param_tsc_offb_mode.get() < 1) {
		return;
	}

	vehicle_local_position_setpoint_s setpoint{};
	setpoint.x = _pos_valid ? _pos_setpoint.position[0] : NAN;
	setpoint.y = _pos_valid ? _pos_setpoint.position[1] : NAN;
	setpoint.z = _alt_valid ? _alt_setpoint.position[2] : NAN;
	setpoint.vx = _pos_valid ? _pos_setpoint.velocity[0] : NAN;
	setpoint.vy = _pos_valid ? _pos_setpoint.velocity[1] : NAN;
	setpoint.vz = _alt_valid ? _alt_setpoint.velocity[2] : NAN;
	setpoint.acceleration[0] = _pos_valid ? _pos_setpoint.acceleration[0] : NAN;
	setpoint.acceleration[1] = _pos_valid ? _pos_setpoint.acceleration[1] : NAN;
	setpoint.acceleration[2] = NAN;
	_setpoints.thrust_body.copyTo(setpoint.thrust);
	setpoint.yaw = PX4_ISFINITE(_yaw_setpoint) ? _yaw_setpoint : NAN;
	setpoint.yawspeed = NAN;
	setpoint.timestamp = hrt_absolute_time();
	_local_position_setpoint_pub.publish(setpoint);
}

void TailsitterAttControl::Run()
{
	if (should_exit()) {
		_vehicle_attitude_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	parametersUpdate();

	vehicle_attitude_s attitude;

	if (_vehicle_attitude_sub.update(&attitude)) {
		updateVehicleState(attitude);

		const bool active = isActive();

		if (active != _active) {
			_attitude_controller.reset();
			_setpoint_valid = false;
			_fallback_reported = false;
			_engaged_time = hrt_absolute_time();
			announceActivation(active);
		}

		_active = active;

		if (active) {
			updateOuterSetpoints();
			generateSetpoint();
			updateAttitudeSetpoint();
			handleHeadingReset(attitude);

			if (_setpoint_valid) {
				_attitude_controller.update(_state, _setpoints);
				publishRatesSetpoint();
			}

			publishSetpointsForLogging();

		} else {
			resetStickSetpoint();
		}

		updateThrottleLimits();
	}

	perf_end(_loop_perf);
}

int TailsitterAttControl::print_status()
{
	const Eulerf att{_state.q};
	const Eulerf att_sp{_setpoints.q};

	PX4_INFO("active: %s  mode: %d  alt sp: %s  pos sp: %s", _active ? "yes" : "no", (int)_param_tsc_offb_mode.get(),
		 _alt_valid ? "ok" : "none", _pos_valid ? "ok" : "none");
	PX4_INFO("attitude    r/p/y [deg]: %6.1f %6.1f %6.1f", (double)math::degrees(att.phi()),
		 (double)math::degrees(att.theta()), (double)math::degrees(att.psi()));
	PX4_INFO("attitude sp r/p/y [deg]: %6.1f %6.1f %6.1f", (double)math::degrees(att_sp.phi()),
		 (double)math::degrees(att_sp.theta()), (double)math::degrees(att_sp.psi()));
	PX4_INFO("rates sp  r/p/y [deg/s]: %6.1f %6.1f %6.1f", (double)math::degrees(_setpoints.rates(0)),
		 (double)math::degrees(_setpoints.rates(1)), (double)math::degrees(_setpoints.rates(2)));
	perf_print_counter(_loop_perf);

	return 0;
}

int TailsitterAttControl::task_spawn(int argc, char *argv[])
{
	const bool vtol = (argc > 1) && (strcmp(argv[1], "vtol") == 0);
	TailsitterAttControl *instance = new TailsitterAttControl(vtol);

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

int TailsitterAttControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int TailsitterAttControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Tailsitter attitude controller. Runs alongside mc_att_control and takes over only while armed in
Offboard. Builds the attitude setpoint from the sticks, tailsitter_alt_control and
tailsitter_pos_control according to TSC_OFFB_MODE, tracks it with a quaternion P law and publishes
body rate setpoints in the MC frame.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tailsitter_att_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_ARG("vtol", "VTOL mode", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int tailsitter_att_control_main(int argc, char *argv[])
{
	return ModuleBase::main(TailsitterAttControl::desc, argc, argv);
}
