px4_add_module(
	MODULE modules__tailsitter_control
	MAIN tailsitter_control
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		TailsitterControl.cpp
		TailsitterControl.hpp
		AttitudeController.cpp
		AttitudeController.hpp
		RateController.cpp
		RateController.hpp
		VehicleState.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		mathlib
		px4_work_queue
		Sticks
		StickYaw
	)
