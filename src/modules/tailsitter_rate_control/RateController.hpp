#pragma once

#include "../tailsitter_att_control/VehicleState.hpp"

namespace tailsitter
{

class RateController
{
public:
	void setGains(const matrix::Vector3f &kp, const matrix::Vector3f &ki, const matrix::Vector3f &kd);
	void setFeedforward(const matrix::Vector3f &kff) { _kff = kff; }
	void setIntegralLimits(const matrix::Vector3f &limits) { _integral_limits = limits; }

	// Saturation sign per axis (+1, 0, -1): blocks integration further into the limit
	void setSaturation(const matrix::Vector3f &saturation) { _saturation = saturation; }
	void setIntegrationEnabled(bool enabled) { _integrate = enabled; }

	void update(const VehicleState &state, const Setpoints &sp, ControlOutput &out);
	void reset() { _integral.zero(); }

	const matrix::Vector3f &integral() const { return _integral; }

private:
	void updateIntegral(const matrix::Vector3f &error, float dt);

	matrix::Vector3f _kp{};
	matrix::Vector3f _ki{};
	matrix::Vector3f _kd{};
	matrix::Vector3f _kff{};
	matrix::Vector3f _integral_limits{};
	matrix::Vector3f _integral{};
	matrix::Vector3f _saturation{};
	bool _integrate{false};
};

} // namespace tailsitter
