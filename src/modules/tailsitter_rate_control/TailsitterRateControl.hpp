#pragma once

#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/control_allocator_status.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/rate_ctrl_status.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

#include "RateController.hpp"

using namespace time_literals;

class TailsitterRateControl : public ModuleBase, public ModuleParams, public px4::WorkItem
{
public:
	static Descriptor desc;

	explicit TailsitterRateControl(bool vtol);
	~TailsitterRateControl() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	bool init();

private:
	void Run() override;

	void parametersUpdate(bool force = false);
	void updateVehicleState(const vehicle_angular_velocity_s &angular_velocity);
	void updateRatesSetpoint();
	void updateSaturation();
	bool isActive() const;
	void publishOffboardHeartbeat();
	void runCascade();
	void publishControl(hrt_abstime timestamp_sample);

	uORB::SubscriptionCallbackWorkItem _vehicle_angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _motor_allocator_status_sub{ORB_ID(control_allocator_status), 0};
	uORB::Subscription _elevon_allocator_status_sub{ORB_ID(control_allocator_status), 1};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_rates_setpoint_sub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	uORB::Publication<offboard_control_mode_s> _offboard_control_mode_pub{ORB_ID(offboard_control_mode)};
	uORB::PublicationMulti<rate_ctrl_status_s> _rate_ctrl_status_pub{ORB_ID(rate_ctrl_status)};
	uORB::Publication<vehicle_thrust_setpoint_s> _vehicle_thrust_setpoint_pub;
	uORB::Publication<vehicle_torque_setpoint_s> _vehicle_torque_setpoint_pub;
	uORB::Publication<vehicle_torque_setpoint_s> _elevon_torque_setpoint_pub{ORB_ID(vehicle_torque_setpoint_virtual_fw)};

	tailsitter::RateController _rate_controller;
	tailsitter::VehicleState _state{};
	tailsitter::Setpoints _setpoints{};
	tailsitter::ControlOutput _output{};

	vehicle_status_s _vehicle_status{};

	matrix::Vector3f _saturation{};
	bool _landed{true};
	bool _maybe_landed{true};
	bool _active{false};
	hrt_abstime _last_run{0};
	hrt_abstime _last_heartbeat{0};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::TSC_RR_P>) _param_tsc_rr_p,
		(ParamFloat<px4::params::TSC_RR_I>) _param_tsc_rr_i,
		(ParamFloat<px4::params::TSC_RR_D>) _param_tsc_rr_d,
		(ParamFloat<px4::params::TSC_RR_FF>) _param_tsc_rr_ff,
		(ParamFloat<px4::params::TSC_RR_LIM>) _param_tsc_rr_lim,
		(ParamFloat<px4::params::TSC_PR_P>) _param_tsc_pr_p,
		(ParamFloat<px4::params::TSC_PR_I>) _param_tsc_pr_i,
		(ParamFloat<px4::params::TSC_PR_D>) _param_tsc_pr_d,
		(ParamFloat<px4::params::TSC_PR_FF>) _param_tsc_pr_ff,
		(ParamFloat<px4::params::TSC_PR_LIM>) _param_tsc_pr_lim,
		(ParamFloat<px4::params::TSC_YR_P>) _param_tsc_yr_p,
		(ParamFloat<px4::params::TSC_YR_I>) _param_tsc_yr_i,
		(ParamFloat<px4::params::TSC_YR_D>) _param_tsc_yr_d,
		(ParamFloat<px4::params::TSC_YR_FF>) _param_tsc_yr_ff,
		(ParamFloat<px4::params::TSC_YR_LIM>) _param_tsc_yr_lim
	)
};
