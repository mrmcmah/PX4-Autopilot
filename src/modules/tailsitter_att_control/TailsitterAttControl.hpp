#pragma once

#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <lib/slew_rate/SlewRate.hpp>
#include <lib/stick_yaw/StickYaw.hpp>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <systemlib/mavlink_log.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/hover_thrust_estimate.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/tailsitter_setpoint.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_local_position_setpoint.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>

#include "AttitudeController.hpp"
#include "VehicleState.hpp"

using namespace time_literals;

class TailsitterAttControl : public ModuleBase, public ModuleParams, public px4::WorkItem
{
public:
	static Descriptor desc;

	explicit TailsitterAttControl(bool vtol);
	~TailsitterAttControl() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	bool init();

private:
	void Run() override;

	void parametersUpdate(bool force = false);
	void updateVehicleState(const vehicle_attitude_s &attitude);
	bool isActive() const;
	void announceActivation(bool active);

	void updateOuterSetpoints();
	void generateSetpoint();
	matrix::Quatf tiltFromSticks(const matrix::Quatf &q_yaw);
	matrix::Quatf tiltFromAcceleration(float yaw) const;
	float collectiveThrust(const matrix::Quatf &q_sp) const;
	void resetStickSetpoint();
	float throttleCurve(float stick) const;
	void updateThrottleLimits();

	void updateAttitudeSetpoint();
	void handleHeadingReset(const vehicle_attitude_s &attitude);
	void publishRatesSetpoint();
	void publishSetpointsForLogging();

	uORB::SubscriptionCallbackWorkItem _vehicle_attitude_sub{this, ORB_ID(vehicle_attitude)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _hover_thrust_estimate_sub{ORB_ID(hover_thrust_estimate)};
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _alt_setpoint_sub{ORB_ID(tailsitter_alt_setpoint)};
	uORB::Subscription _pos_setpoint_sub{ORB_ID(tailsitter_pos_setpoint)};
	uORB::Subscription _vehicle_attitude_setpoint_sub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	uORB::Publication<vehicle_attitude_setpoint_s> _vehicle_attitude_setpoint_pub;
	uORB::Publication<vehicle_rates_setpoint_s> _vehicle_rates_setpoint_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Publication<vehicle_local_position_setpoint_s> _local_position_setpoint_pub{ORB_ID(vehicle_local_position_setpoint)};
	orb_advert_t _mavlink_log_pub{nullptr};

	tailsitter::AttitudeController _attitude_controller;
	tailsitter::VehicleState _state{};
	tailsitter::Setpoints _setpoints{};

	StickYaw _stick_yaw{this};
	AlphaFilter<float> _roll_stick_filter;
	AlphaFilter<float> _pitch_stick_filter;
	SlewRate<float> _throttle_min{0.f};
	SlewRate<float> _throttle_max{0.f};
	SlewRate<float> _hover_thrust{.5f};
	float _hover_thrust_estimate{NAN};
	float _yaw_setpoint{NAN};
	float _unaided_heading{NAN};

	manual_control_setpoint_s _manual_control_setpoint{};
	tailsitter_setpoint_s _alt_setpoint{};
	tailsitter_setpoint_s _pos_setpoint{};
	bool _alt_valid{false};
	bool _pos_valid{false};
	bool _fallback_reported{false};
	hrt_abstime _engaged_time{0};
	int32_t _offb_mode{-1};
	vehicle_status_s _vehicle_status{};

	bool _landed{true};
	bool _spooled_up{false};
	bool _active{false};
	bool _setpoint_valid{false};
	uint8_t _quat_reset_counter{0};
	hrt_abstime _last_run{0};
	hrt_abstime _last_setpoint{0};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::TSC_OFFB_MODE>) _param_tsc_offb_mode,
		(ParamFloat<px4::params::TSC_ROLL_P>) _param_tsc_roll_p,
		(ParamFloat<px4::params::TSC_PITCH_P>) _param_tsc_pitch_p,
		(ParamFloat<px4::params::TSC_YAW_P>) _param_tsc_yaw_p,
		(ParamFloat<px4::params::TSC_RR_MAX>) _param_tsc_rr_max,
		(ParamFloat<px4::params::TSC_PR_MAX>) _param_tsc_pr_max,
		(ParamFloat<px4::params::TSC_YR_MAX>) _param_tsc_yr_max,

		(ParamInt<px4::params::MC_AIRMODE>) _param_mc_airmode,
		(ParamFloat<px4::params::MC_MAN_TILT_TAU>) _param_mc_man_tilt_tau,
		(ParamFloat<px4::params::MAN_DEADZONE>) _param_man_deadzone,
		(ParamFloat<px4::params::MPC_MAN_TILT_MAX>) _param_mpc_man_tilt_max,
		(ParamFloat<px4::params::MPC_MANTHR_MIN>) _param_mpc_manthr_min,
		(ParamFloat<px4::params::MPC_THR_MAX>) _param_mpc_thr_max,
		(ParamFloat<px4::params::MPC_THR_HOVER>) _param_mpc_thr_hover,
		(ParamInt<px4::params::MPC_THR_CURVE>) _param_mpc_thr_curve,
		(ParamFloat<px4::params::COM_SPOOLUP_TIME>) _param_com_spoolup_time,
		(ParamFloat<px4::params::MAN_OVERRIDE_SPD>) _param_man_override_spd
	)
};
