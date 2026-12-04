#pragma once

#include "../tailsitter_att_control/VehicleState.hpp"

namespace tailsitter
{

class AltitudeController
{
public:
	void setGains(float kp, float ki, float kd);
	void setThrustLimits(float thrust_min, float thrust_max, float integral_limit);
	void setHoverThrust(float hover_thrust) { _hover_thrust = hover_thrust; }

	// Reads sp.position(2), sp.velocity(2); writes sp.thrust
	void update(const VehicleState &state, Setpoints &sp);
	void reset() { _integral = 0.f; }

private:
	float _kp{0.f};
	float _ki{0.f};
	float _kd{0.f};
	float _thrust_min{0.f};
	float _thrust_max{1.f};
	float _integral_limit{0.f};
	float _hover_thrust{0.5f};
	float _integral{0.f};
};

} // namespace tailsitter
