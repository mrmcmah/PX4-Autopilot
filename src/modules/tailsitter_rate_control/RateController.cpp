#include "RateController.hpp"

#include <mathlib/mathlib.h>
#include <px4_platform_common/defines.h>

using namespace matrix;

namespace tailsitter
{

void RateController::setGains(const Vector3f &kp, const Vector3f &ki, const Vector3f &kd)
{
	_kp = kp;
	_ki = ki;
	_kd = kd;
}

void RateController::update(const VehicleState &state, const Setpoints &sp, ControlOutput &out)
{
	out.thrust = sp.thrust_body;

	const Vector3f error = sp.rates - state.rates;

	// D acts on the measurement; angular_accel is already low-passed (IMU_DGYRO_CUTOFF)
	const Vector3f torque = _kp.emult(error) + _integral - _kd.emult(state.angular_accel) + _kff.emult(sp.rates);

	out.torque = constrain(torque, -1.f, 1.f);

	if (_integrate && state.dt >= 1e-4f && state.dt <= 0.1f) {
		updateIntegral(error, state.dt);
	}
}

void RateController::updateIntegral(const Vector3f &error, float dt)
{
	for (int i = 0; i < 3; i++) {
		if (error(i) * _saturation(i) > 0.f) {
			continue;
		}

		const float integral = _integral(i) + _ki(i) * error(i) * dt;

		if (PX4_ISFINITE(integral)) {
			_integral(i) = math::constrain(integral, -_integral_limits(i), _integral_limits(i));
		}
	}
}

} // namespace tailsitter
