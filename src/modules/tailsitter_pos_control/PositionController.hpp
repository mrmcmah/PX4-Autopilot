#pragma once

#include "../tailsitter_att_control/VehicleState.hpp"

namespace tailsitter
{

class PositionController
{
public:
	void setGains(float kp) { _kp = kp; }
	void setVelocityLimit(float max_velocity) { _max_velocity = max_velocity; }

	// Reads sp.position xy (NaN: no hold) and sp.velocity xy as feedforward; writes sp.velocity xy
	void update(const VehicleState &state, Setpoints &sp) const;
	void reset() {}

private:
	float _kp{0.f};
	float _max_velocity{0.f};
};

} // namespace tailsitter
