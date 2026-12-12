############################################################################
#
#   Copyright (c) 2024 PX4 Development Team. All rights reserved.
#
############################################################################

if("${PX4_BOARD_LABEL}" STREQUAL "bootloader")
	add_library(drivers_board
		usb.c
	)
	target_link_libraries(drivers_board
		PRIVATE
			nuttx_arch
			nuttx_drivers
			bootloader
	)
	target_include_directories(drivers_board PRIVATE ${PX4_SOURCE_DIR}/platforms/nuttx/src/bootloader/common)
else()
	add_library(drivers_board
		i2c.cpp
		init.c
		led.c
		sdio.c
		spi.cpp
		timer_config.cpp
		usb.c
	)
	target_link_libraries(drivers_board
		PRIVATE
			arch_io_pins
			arch_spi
			drivers__led
			nuttx_arch
			nuttx_drivers
			px4_layer
	)
endif()
