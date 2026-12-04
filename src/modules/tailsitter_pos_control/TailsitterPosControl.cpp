#include "TailsitterPosControl.hpp"

#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <lib/mathlib/mathlib.h>
#include <lib/sticks/Sticks.hpp>

using namespace matrix;

ModuleBase::Descriptor TailsitterPosControl::desc{task_spawn, custom_command, print_usage};

TailsitterPosControl::TailsitterPosControl() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
	parametersUpdate(true);
}

TailsitterPosControl::~TailsitterPosControl()
{
	perf_free(_loop_perf);
}

bool TailsitterPosControl::init()
{
	if (!_vehicle_local_position_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void TailsitterPosControl::parametersUpdate(bool force)
{
	if (!_parameter_update_sub.updated() && !force) {
		return;
	}

	parameter_update_s param_update;
	_parameter_update_sub.copy(&param_update);
	updateParams();

	const float max_acceleration = CONSTANTS_ONE_G * tanf(math::radians(_param_tsc_tilt_max.get()));

	_position_controller.setGains(_param_tsc_pos_p.get());
	_position_controller.setVelocityLimit(_param_tsc_vxy_max.get());
	_velocity_controller.setGains(_param_tsc_vel_p.get(), _param_tsc_vel_i.get(), _param_tsc_vel_d.get());
	_velocity_controller.setAccelerationLimits(max_acceleration, _param_tsc_vel_ilim.get());
}

void TailsitterPosControl::updateVehicleState(const vehicle_local_position_s &local_position)
{
	_state.dt = math::constrain((local_position.timestamp_sample - _last_run) * 1e-6f, 0.002f, 0.1f);
	_last_run = local_position.timestamp_sample;
	_state.position = Vector3f(local_position.x, local_position.y, local_position.z);
	_state.velocity = Vector3f(local_position.vx, local_position.vy, local_position.vz);
	_state.acceleration = Vector3f(local_position.ax, local_position.ay, local_position.az);
	_state.yaw = local_position.heading;

	_vehicle_status_sub.update(&_vehicle_status);

	vehicle_land_detected_s land_detected;

	if (_vehicle_land_detected_sub.update(&land_detected)) {
		_landed = land_detected.landed;
	}

	manual_control_setpoint_s manual;

	if (_manual_control_setpoint_sub.update(&manual)) {
		const float deadzone = _param_man_deadzone.get();
		_sticks = Vector2f(Sticks::expoDeadzone(manual.pitch, .6f, deadzone), Sticks::expoDeadzone(manual.roll, .6f, deadzone));
	}
}

bool TailsitterPosControl::isActive(const vehicle_local_position_s &local_position)
{
	return _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED
	       && _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD
	       && _vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
	       && !_vehicle_status.in_transition_mode
	       && _param_tsc_offb_mode.get() >= 2
	       && local_position.xy_valid && local_position.v_xy_valid;
}

void TailsitterPosControl::updateSetpointFromSticks()
{
	if (_sticks.norm() > FLT_EPSILON) {
		// Sticks are in the heading frame of the MC body (forward = MC +x, the belly)
		const Vector2f velocity = Dcm2f(_state.yaw) * (_sticks * _param_tsc_vxy_max.get());
		_setpoints.velocity(0) = velocity(0);
		_setpoints.velocity(1) = velocity(1);
		_setpoints.position(0) = NAN;
		_setpoints.position(1) = NAN;

	} else {
		if (!PX4_ISFINITE(_setpoints.position(0))) {
			_setpoints.position(0) = _state.position(0);
			_setpoints.position(1) = _state.position(1);
		}

		_setpoints.velocity(0) = 0.f;
		_setpoints.velocity(1) = 0.f;
	}
}

void TailsitterPosControl::runCascade()
{
	if (_landed) {
		_velocity_controller.reset();
		_setpoints.position(0) = _state.position(0);
		_setpoints.position(1) = _state.position(1);
	}

	_position_controller.update(_state, _setpoints);
	_velocity_controller.update(_state, _setpoints);
}

void TailsitterPosControl::publishSetpoint()
{
	tailsitter_setpoint_s setpoint{};
	_setpoints.position.copyTo(setpoint.position);
	_setpoints.velocity.copyTo(setpoint.velocity);
	_setpoints.acceleration.copyTo(setpoint.acceleration);
	setpoint.thrust = NAN;
	setpoint.timestamp = hrt_absolute_time();
	_pos_setpoint_pub.publish(setpoint);
}

void TailsitterPosControl::Run()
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
			_position_controller.reset();
			_velocity_controller.reset();
			_setpoints = {};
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

int TailsitterPosControl::print_status()
{
	PX4_INFO("active: %s", _active ? "yes" : "no");
	PX4_INFO("pos    %6.2f %6.2f  sp %6.2f %6.2f [m]", (double)_state.position(0), (double)_state.position(1),
		 (double)_setpoints.position(0), (double)_setpoints.position(1));
	PX4_INFO("vel    %6.2f %6.2f  sp %6.2f %6.2f [m/s]", (double)_state.velocity(0), (double)_state.velocity(1),
		 (double)_setpoints.velocity(0), (double)_setpoints.velocity(1));
	PX4_INFO("acc sp %6.2f %6.2f [m/s^2]", (double)_setpoints.acceleration(0), (double)_setpoints.acceleration(1));
	perf_print_counter(_loop_perf);

	return 0;
}

int TailsitterPosControl::task_spawn(int argc, char *argv[])
{
	TailsitterPosControl *instance = new TailsitterPosControl();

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

int TailsitterPosControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int TailsitterPosControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Tailsitter horizontal position hold for Offboard (TSC_OFFB_MODE 2). Sticks set horizontal velocity;
centred sticks hold position. Publishes a horizontal acceleration on tailsitter_pos_setpoint for
tailsitter_att_control.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tailsitter_pos_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int tailsitter_pos_control_main(int argc, char *argv[])
{
	return ModuleBase::main(TailsitterPosControl::desc, argc, argv);
}
