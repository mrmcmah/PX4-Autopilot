#include "AltitudeController.hpp"

#include <mathlib/mathlib.h>

namespace tailsitter
{

void AltitudeController::setGains(float kp, float ki, float kd)
{
	_kp = kp;
	_ki = ki;
	_kd = kd;
}

void AltitudeController::setThrustLimits(float thrust_min, float thrust_max, float integral_limit)
{
	_thrust_min = thrust_min;
	_thrust_max = thrust_max;
	_integral_limit = integral_limit;
}

void AltitudeController::update(const VehicleState &state, Setpoints &sp)
{
	// NED: positive error means the vehicle is below the target and needs more thrust
	const float error = state.position(2) - sp.position(2);
	const float damping = _kd * (state.velocity(2) - sp.velocity(2));

	float thrust = _hover_thrust + _kp * error + _integral + damping;

	const bool pushing_high = (thrust > _thrust_max) && (error > 0.f);
	const bool pushing_low = (thrust < _thrust_min) && (error < 0.f);

	if (!pushing_high && !pushing_low && state.dt >= 1e-4f && state.dt <= 0.1f) {
		_integral = math::constrain(_integral + _ki * error * state.dt, -_integral_limit, _integral_limit);
		thrust = _hover_thrust + _kp * error + _integral + damping;
	}

	sp.thrust = math::constrain(thrust, _thrust_min, _thrust_max);
}

} // namespace tailsitter
