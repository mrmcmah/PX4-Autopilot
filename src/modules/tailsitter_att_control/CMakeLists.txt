px4_add_module(
	MODULE modules__tailsitter_att_control
	MAIN tailsitter_att_control
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		TailsitterAttControl.cpp
		TailsitterAttControl.hpp
		AttitudeController.cpp
		AttitudeController.hpp
		VehicleState.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		mathlib
		px4_work_queue
		Sticks
		StickYaw
	)
