#pragma once

#include "VehicleState.hpp"

namespace tailsitter
{

class AttitudeController
{
public:
	void setGains(const matrix::Vector3f &kp) { _kp = kp; }
	void setRateLimits(const matrix::Vector3f &max_rates) { _max_rates = max_rates; }

	void update(const VehicleState &state, Setpoints &sp) const;
	void reset() {}

private:
	matrix::Vector3f _kp{};
	matrix::Vector3f _max_rates{};
};

} // namespace tailsitter
