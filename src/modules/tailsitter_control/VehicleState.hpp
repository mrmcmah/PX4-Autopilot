#pragma once

#include <matrix/matrix/math.hpp>

namespace tailsitter
{

// Body quantities in the MC body frame (FRD, nose up).
struct VehicleState {
	matrix::Quatf q{};
	matrix::Vector3f rates{};
	matrix::Vector3f angular_accel{};

	float dt{0.f};
};

struct Setpoints {
	matrix::Quatf q{};
	float yaw_rate_ff{0.f}; // world frame
	matrix::Vector3f rates{};
	matrix::Vector3f thrust_body{};
};

struct ControlOutput {
	matrix::Vector3f torque{};
	matrix::Vector3f thrust{};
};

} // namespace tailsitter
