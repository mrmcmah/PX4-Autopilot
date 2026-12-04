#pragma once

#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/hover_thrust_estimate.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/tailsitter_setpoint.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

#include "AltitudeController.hpp"

using namespace time_literals;

class TailsitterAltControl : public ModuleBase, public ModuleParams, public px4::WorkItem
{
public:
	static Descriptor desc;

	TailsitterAltControl();
	~TailsitterAltControl() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	bool init();

private:
	void Run() override;

	void parametersUpdate(bool force = false);
	void updateVehicleState(const vehicle_local_position_s &local_position);
	bool isActive(const vehicle_local_position_s &local_position);
	void updateSetpointFromSticks();
	void runCascade();
	void publishSetpoint();

	uORB::SubscriptionCallbackWorkItem _vehicle_local_position_sub{this, ORB_ID(vehicle_local_position)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _hover_thrust_estimate_sub{ORB_ID(hover_thrust_estimate)};
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	uORB::Publication<tailsitter_setpoint_s> _alt_setpoint_pub{ORB_ID(tailsitter_alt_setpoint)};

	tailsitter::AltitudeController _altitude_controller;
	tailsitter::VehicleState _state{};
	tailsitter::Setpoints _setpoints{};

	vehicle_status_s _vehicle_status{};
	float _throttle_stick{0.f};
	float _hover_thrust_estimate{NAN};
	bool _landed{true};
	bool _active{false};
	hrt_abstime _last_run{0};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::TSC_OFFB_MODE>) _param_tsc_offb_mode,
		(ParamFloat<px4::params::TSC_ALT_P>) _param_tsc_alt_p,
		(ParamFloat<px4::params::TSC_ALT_I>) _param_tsc_alt_i,
		(ParamFloat<px4::params::TSC_ALT_D>) _param_tsc_alt_d,
		(ParamFloat<px4::params::TSC_ALT_ILIM>) _param_tsc_alt_ilim,
		(ParamFloat<px4::params::TSC_VZ_MAX>) _param_tsc_vz_max,
		(ParamFloat<px4::params::MAN_DEADZONE>) _param_man_deadzone,
		(ParamFloat<px4::params::MPC_THR_HOVER>) _param_mpc_thr_hover,
		(ParamFloat<px4::params::MPC_MANTHR_MIN>) _param_mpc_manthr_min,
		(ParamFloat<px4::params::MPC_THR_MAX>) _param_mpc_thr_max
	)
};
