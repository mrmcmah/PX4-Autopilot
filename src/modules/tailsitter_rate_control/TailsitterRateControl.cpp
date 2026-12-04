#include "TailsitterRateControl.hpp"

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>

using namespace matrix;
using math::radians;

ModuleBase::Descriptor TailsitterRateControl::desc{task_spawn, custom_command, print_usage};

TailsitterRateControl::TailsitterRateControl(bool vtol) :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_vehicle_thrust_setpoint_pub(vtol ? ORB_ID(vehicle_thrust_setpoint_virtual_mc) : ORB_ID(vehicle_thrust_setpoint)),
	_vehicle_torque_setpoint_pub(vtol ? ORB_ID(vehicle_torque_setpoint_virtual_mc) : ORB_ID(vehicle_torque_setpoint))
{
	_rate_ctrl_status_pub.advertise();

	parametersUpdate(true);
}

TailsitterRateControl::~TailsitterRateControl()
{
	perf_free(_loop_perf);
}

bool TailsitterRateControl::init()
{
	if (!_vehicle_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void TailsitterRateControl::parametersUpdate(bool force)
{
	if (!_parameter_update_sub.updated() && !force) {
		return;
	}

	parameter_update_s param_update;
	_parameter_update_sub.copy(&param_update);
	updateParams();

	_rate_controller.setGains(
		Vector3f(_param_tsc_rr_p.get(), _param_tsc_pr_p.get(), _param_tsc_yr_p.get()),
		Vector3f(_param_tsc_rr_i.get(), _param_tsc_pr_i.get(), _param_tsc_yr_i.get()),
		Vector3f(_param_tsc_rr_d.get(), _param_tsc_pr_d.get(), _param_tsc_yr_d.get()));
	_rate_controller.setFeedforward(Vector3f(_param_tsc_rr_ff.get(), _param_tsc_pr_ff.get(), _param_tsc_yr_ff.get()));
	_rate_controller.setIntegralLimits(Vector3f(_param_tsc_rr_lim.get(), _param_tsc_pr_lim.get(), _param_tsc_yr_lim.get()));
}

void TailsitterRateControl::updateVehicleState(const vehicle_angular_velocity_s &angular_velocity)
{
	_state.dt = math::constrain((angular_velocity.timestamp_sample - _last_run) * 1e-6f, 0.000125f, 0.02f);
	_last_run = angular_velocity.timestamp_sample;
	_state.rates = Vector3f(angular_velocity.xyz);
	_state.angular_accel = Vector3f(angular_velocity.xyz_derivative);

	_vehicle_status_sub.update(&_vehicle_status);

	vehicle_land_detected_s land_detected;

	if (_vehicle_land_detected_sub.update(&land_detected)) {
		_landed = land_detected.landed;
		_maybe_landed = land_detected.maybe_landed;
	}
}

void TailsitterRateControl::updateRatesSetpoint()
{
	vehicle_rates_setpoint_s rates_setpoint;

	if (_vehicle_rates_setpoint_sub.update(&rates_setpoint)) {
		const Vector3f rates{rates_setpoint.roll, rates_setpoint.pitch, rates_setpoint.yaw};

		for (int i = 0; i < 3; i++) {
			_setpoints.rates(i) = PX4_ISFINITE(rates(i)) ? rates(i) : _state.rates(i);
		}

		_setpoints.thrust_body = Vector3f(rates_setpoint.thrust_body);
	}
}

void TailsitterRateControl::updateSaturation()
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

bool TailsitterRateControl::isActive() const
{
	const bool rotary_wing = _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;

	return _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED
	       && _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD
	       && (rotary_wing || _vehicle_status.in_transition_mode);
}

void TailsitterRateControl::publishOffboardHeartbeat()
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

void TailsitterRateControl::runCascade()
{
	if (!_active) {
		_rate_controller.reset();
		_active = true;
	}

	updateSaturation();
	_rate_controller.setIntegrationEnabled(!_landed && !_maybe_landed);
	_rate_controller.update(_state, _setpoints, _output);
}

void TailsitterRateControl::publishControl(hrt_abstime timestamp_sample)
{
	vehicle_thrust_setpoint_s thrust{};
	vehicle_torque_setpoint_s torque{};

	for (int i = 0; i < 3; i++) {
		thrust.xyz[i] = PX4_ISFINITE(_output.thrust(i)) ? _output.thrust(i) : 0.f;
		torque.xyz[i] = PX4_ISFINITE(_output.torque(i)) ? _output.torque(i) : 0.f;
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

	rate_ctrl_status_s status{};
	status.rollspeed_integ = _rate_controller.integral()(0);
	status.pitchspeed_integ = _rate_controller.integral()(1);
	status.yawspeed_integ = _rate_controller.integral()(2);
	status.timestamp = hrt_absolute_time();
	_rate_ctrl_status_pub.publish(status);
}

void TailsitterRateControl::Run()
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
		updateVehicleState(angular_velocity);
		publishOffboardHeartbeat();

		if (isActive()) {
			updateRatesSetpoint();
			runCascade();
			publishControl(angular_velocity.timestamp_sample);

		} else {
			_active = false;
		}
	}

	perf_end(_loop_perf);
}

int TailsitterRateControl::print_status()
{
	PX4_INFO("active: %s", _active ? "yes" : "no");
	PX4_INFO("rates    r/p/y [deg/s]: %6.1f %6.1f %6.1f", (double)math::degrees(_state.rates(0)),
		 (double)math::degrees(_state.rates(1)), (double)math::degrees(_state.rates(2)));
	PX4_INFO("rates sp r/p/y [deg/s]: %6.1f %6.1f %6.1f", (double)math::degrees(_setpoints.rates(0)),
		 (double)math::degrees(_setpoints.rates(1)), (double)math::degrees(_setpoints.rates(2)));
	PX4_INFO("torque r/p/y, thrust z: %6.3f %6.3f %6.3f | %6.3f", (double)_output.torque(0),
		 (double)_output.torque(1), (double)_output.torque(2), (double)_output.thrust(2));
	perf_print_counter(_loop_perf);

	return 0;
}

int TailsitterRateControl::task_spawn(int argc, char *argv[])
{
	const bool vtol = (argc > 1) && (strcmp(argv[1], "vtol") == 0);
	TailsitterRateControl *instance = new TailsitterRateControl(vtol);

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

int TailsitterRateControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int TailsitterRateControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Tailsitter rate controller. Runs alongside mc_rate_control and takes over only while armed in
Offboard: PID from body rate setpoints to normalized torque in the MC frame. Publishes the
offboard_control_mode heartbeat (thrust_and_torque) while hovering, so Offboard can be entered.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tailsitter_rate_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_ARG("vtol", "VTOL mode", true);
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int tailsitter_rate_control_main(int argc, char *argv[])
{
	return ModuleBase::main(TailsitterRateControl::desc, argc, argv);
}
