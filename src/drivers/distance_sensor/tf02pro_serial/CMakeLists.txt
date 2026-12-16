# Copyright (c) 2026 PX4 Development Team. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

px4_add_module(
	MODULE drivers__distance_sensor__tf02pro_serial
	MAIN tf02pro_serial
	SRCS
		TF02PROSerial.cpp
		TF02PROSerial.hpp
	MODULE_CONFIG
		module.yaml
	DEPENDS
		benewake
		drivers_rangefinder
		px4_work_queue
)
