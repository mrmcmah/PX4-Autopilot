px4_add_module(
	MODULE modules__tailsitter_pos_control
	MAIN tailsitter_pos_control
	SRCS
		TailsitterPosControl.cpp
		TailsitterPosControl.hpp
		PositionController.cpp
		PositionController.hpp
		VelocityController.cpp
		VelocityController.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		mathlib
		px4_work_queue
	)
