px4_add_module(
	MODULE modules__tailsitter_rate_control
	MAIN tailsitter_rate_control
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
	SRCS
		TailsitterRateControl.cpp
		TailsitterRateControl.hpp
		RateController.cpp
		RateController.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		mathlib
		px4_work_queue
	)
