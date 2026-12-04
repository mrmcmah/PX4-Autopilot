#pragma once

#include <matrix/matrix/math.hpp>

namespace tailsitter
{

// Body quantities in the MC body frame (FRD, nose up); position and velocity in NED.
struct VehicleState {
	matrix::Quatf q{};
	matrix::Vector3f rates{};
	matrix::Vector3f angular_accel{};

	matrix::Vector3f position{};
	matrix::Vector3f velocity{};
	matrix::Vector3f acceleration{};
	float yaw{0.f};

	float dt{0.f};
};

struct Setpoints {
	matrix::Vector3f position{NAN, NAN, NAN};
	matrix::Vector3f velocity{NAN, NAN, NAN};
	matrix::Vector3f acceleration{NAN, NAN, NAN};
	float thrust{NAN}; // collective, level flight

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
