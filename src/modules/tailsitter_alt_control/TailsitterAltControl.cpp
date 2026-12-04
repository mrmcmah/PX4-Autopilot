#include "TailsitterAltControl.hpp"

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/sticks/Sticks.hpp>

using namespace matrix;

ModuleBase::Descriptor TailsitterAltControl::desc{task_spawn, custom_command, print_usage};

// Bounds the target ahead of the vehicle so it can't run away while the vehicle can't follow
static constexpr float MAX_ALTITUDE_ERROR = 1.f;

TailsitterAltControl::TailsitterAltControl() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
	parametersUpdate(true);
}

TailsitterAltControl::~TailsitterAltControl()
{
	perf_free(_loop_perf);
}

bool TailsitterAltControl::init()
{
	if (!_vehicle_local_position_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void TailsitterAltControl::parametersUpdate(bool force)
{
	if (!_parameter_update_sub.updated() && !force) {
		return;
	}

	parameter_update_s param_update;
	_parameter_update_sub.copy(&param_update);
	updateParams();

	_altitude_controller.setGains(_param_tsc_alt_p.get(), _param_tsc_alt_i.get(), _param_tsc_alt_d.get());
	// In Offboard the land detector calls thrust below MPC_MANTHR_MIN + 0.01 low, so the loop must reach it on the ground
	_altitude_controller.setThrustLimits(_param_mpc_manthr_min.get(), _param_mpc_thr_max.get(), _param_tsc_alt_ilim.get());
}

void TailsitterAltControl::updateVehicleState(const vehicle_local_position_s &local_position)
{
	_state.dt = math::constrain((local_position.timestamp_sample - _last_run) * 1e-6f, 0.002f, 0.1f);
	_last_run = local_position.timestamp_sample;
	_state.position = Vector3f(local_position.x, local_position.y, local_position.z);
	_state.velocity = Vector3f(local_position.vx, local_position.vy, local_position.vz);

	_vehicle_status_sub.update(&_vehicle_status);

	vehicle_land_detected_s land_detected;

	if (_vehicle_land_detected_sub.update(&land_detected)) {
		_landed = land_detected.landed;
	}

	manual_control_setpoint_s manual;

	if (_manual_control_setpoint_sub.update(&manual)) {
		_throttle_stick = Sticks::expoDeadzone(manual.throttle, 0.f, _param_man_deadzone.get());
	}

	hover_thrust_estimate_s hover_thrust;

	if (_hover_thrust_estimate_sub.update(&hover_thrust) && hover_thrust.valid) {
		_hover_thrust_estimate = math::constrain(hover_thrust.hover_thrust, .05f, .9f);
	}

	_altitude_controller.setHoverThrust(PX4_ISFINITE(_hover_thrust_estimate) ? _hover_thrust_estimate
					    : _param_mpc_thr_hover.get());
}

bool TailsitterAltControl::isActive(const vehicle_local_position_s &local_position)
{
	return _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED
	       && _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD
	       && _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
	       && !_vehicle_status.in_transition_mode
	       && _param_tsc_offb_mode.get() >= 1
	       && local_position.z_valid && local_position.v_z_valid;
}

void TailsitterAltControl::updateSetpointFromSticks()
{
	// Throttle stick up is a climb, which is negative z in NED
	_setpoints.velocity(2) = -_throttle_stick * _param_tsc_vz_max.get();
	_setpoints.position(2) = math::constrain(_setpoints.position(2) + _setpoints.velocity(2) * _state.dt,
				 _state.position(2) - MAX_ALTITUDE_ERROR, _state.position(2) + MAX_ALTITUDE_ERROR);
}

void TailsitterAltControl::runCascade()
{
	const bool climb_requested = _setpoints.velocity(2) < 0.f;

	// On the ground, idle until the pilot asks to climb, so the land detector sees a landing
	if (_landed && !climb_requested) {
		_altitude_controller.reset();
		_setpoints.position(2) = _state.position(2);
		_setpoints.thrust = 0.f;
		return;
	}

	_altitude_controller.update(_state, _setpoints);
}

void TailsitterAltControl::publishSetpoint()
{
	tailsitter_setpoint_s setpoint{};
	_setpoints.position.copyTo(setpoint.position);
	_setpoints.velocity.copyTo(setpoint.velocity);
	_setpoints.acceleration.copyTo(setpoint.acceleration);
	setpoint.thrust = PX4_ISFINITE(_setpoints.thrust) ? _setpoints.thrust : NAN;
	setpoint.timestamp = hrt_absolute_time();
	_alt_setpoint_pub.publish(setpoint);
}

void TailsitterAltControl::Run()
{
	if (should_exit()) {
		_vehicle_local_position_sub.unregisterCallback();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	parametersUpdate();

	vehicle_local_position_s local_position;

	if (_vehicle_local_position_sub.update(&local_position)) {
		updateVehicleState(local_position);

		const bool active = isActive(local_position);

		if (active && !_active) {
			_altitude_controller.reset();
			_setpoints = {};
			_setpoints.position(2) = _state.position(2);
		}

		_active = active;

		if (active) {
			updateSetpointFromSticks();
			runCascade();
			publishSetpoint();
		}
	}

	perf_end(_loop_perf);
}

int TailsitterAltControl::print_status()
{
	PX4_INFO("active: %s", _active ? "yes" : "no");
	PX4_INFO("z %6.2f  sp %6.2f [m]  vz %5.2f  sp %5.2f [m/s]  thrust %5.3f", (double)_state.position(2),
		 (double)_setpoints.position(2), (double)_state.velocity(2), (double)_setpoints.velocity(2),
		 (double)_setpoints.thrust);
	perf_print_counter(_loop_perf);

	return 0;
}

int TailsitterAltControl::task_spawn(int argc, char *argv[])
{
	TailsitterAltControl *instance = new TailsitterAltControl();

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

int TailsitterAltControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int TailsitterAltControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Tailsitter altitude hold for Offboard (TSC_OFFB_MODE 1 and 2). Throttle stick sets the climb rate;
publishes collective thrust on tailsitter_alt_setpoint for tailsitter_att_control.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tailsitter_alt_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int tailsitter_alt_control_main(int argc, char *argv[])
{
	return ModuleBase::main(TailsitterAltControl::desc, argc, argv);
}
