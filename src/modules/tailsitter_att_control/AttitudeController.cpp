#include "AttitudeController.hpp"

#include <mathlib/mathlib.h>

using namespace matrix;

namespace tailsitter
{

void AttitudeController::update(const VehicleState &state, Setpoints &sp) const
{
	const Quatf q_err = (state.q.inversed() * sp.q).canonical();
	const Vector3f error = 2.f * q_err.imag();

	const Vector3f world_z_body = state.q.inversed().dcm_z();
	const Vector3f rates = error.emult(_kp) + world_z_body * sp.yaw_rate_ff;

	sp.rates = constrain(rates, -_max_rates, _max_rates);
}

} // namespace tailsitter
