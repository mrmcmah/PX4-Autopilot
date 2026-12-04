#include "VelocityController.hpp"

#include <mathlib/mathlib.h>

using namespace matrix;

namespace tailsitter
{

void VelocityController::setGains(float kp, float ki, float kd)
{
	_kp = kp;
	_ki = ki;
	_kd = kd;
}

void VelocityController::setAccelerationLimits(float max_acceleration, float integral_limit)
{
	_max_acceleration = max_acceleration;
	_integral_limit = integral_limit;
}

void VelocityController::update(const VehicleState &state, Setpoints &sp)
{
	const Vector2f error = Vector2f(sp.velocity.xy()) - Vector2f(state.velocity.xy());

	// D on the measured acceleration avoids a kick when the stick moves
	const Vector2f damping = -_kd * Vector2f(state.acceleration.xy());

	Vector2f acceleration = _kp * error + _integral + damping;
	const bool saturated = acceleration.norm() > _max_acceleration;

	if (!saturated && state.dt >= 1e-4f && state.dt <= 0.1f) {
		_integral += _ki * error * state.dt;

		if (_integral.norm() > _integral_limit) {
			_integral *= _integral_limit / _integral.norm();
		}

		acceleration = _kp * error + _integral + damping;
	}

	if (acceleration.norm() > _max_acceleration) {
		acceleration *= _max_acceleration / acceleration.norm();
	}

	sp.acceleration(0) = acceleration(0);
	sp.acceleration(1) = acceleration(1);
}

} // namespace tailsitter
