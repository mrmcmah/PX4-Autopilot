#pragma once

#include "../tailsitter_att_control/VehicleState.hpp"

namespace tailsitter
{

class VelocityController
{
public:
	void setGains(float kp, float ki, float kd);
	void setAccelerationLimits(float max_acceleration, float integral_limit);

	// Reads sp.velocity xy; writes sp.acceleration xy
	void update(const VehicleState &state, Setpoints &sp);
	void reset() { _integral.zero(); }

private:
	float _kp{0.f};
	float _ki{0.f};
	float _kd{0.f};
	float _max_acceleration{0.f};
	float _integral_limit{0.f};
	matrix::Vector2f _integral{};
};

} // namespace tailsitter
