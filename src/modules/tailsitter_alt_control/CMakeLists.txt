px4_add_module(
	MODULE modules__tailsitter_alt_control
	MAIN tailsitter_alt_control
	SRCS
		TailsitterAltControl.cpp
		TailsitterAltControl.hpp
		AltitudeController.cpp
		AltitudeController.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		mathlib
		px4_work_queue
	)
