#include "PositionController.hpp"

#include <px4_platform_common/defines.h>

using namespace matrix;

namespace tailsitter
{

void PositionController::update(const VehicleState &state, Setpoints &sp) const
{
	Vector2f velocity = Vector2f(sp.velocity.xy());

	if (PX4_ISFINITE(sp.position(0)) && PX4_ISFINITE(sp.position(1))) {
		velocity += _kp * (Vector2f(sp.position.xy()) - Vector2f(state.position.xy()));
	}

	if (velocity.norm() > _max_velocity) {
		velocity *= _max_velocity / velocity.norm();
	}

	sp.velocity(0) = velocity(0);
	sp.velocity(1) = velocity(1);
}

} // namespace tailsitter
