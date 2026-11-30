/****************************************************************************
 *
 *   Copyright (c) 2024 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file init.c
 *
 * Botwing-H743
 * STM32H743VIT6 - SD card on SDMMC1, No PX4IO
 *
 */

#include "board_config.h"
#include <nuttx/sdio.h>
#include <syslog.h>
#include <nuttx/config.h>
#include <nuttx/board.h>
#include <arch/board/board.h>
#include "arm_internal.h"

#include <drivers/drv_hrt.h>
#include <drivers/drv_board_led.h>
#include <systemlib/px4_macros.h>
#include <px4_arch/io_timer.h>
#include <px4_platform_common/init.h>
#include <px4_platform/gpio.h>
#include <px4_platform/board_dma_alloc.h>

#include <mpu.h>
#include <nuttx/spi/spi.h>
#include <nuttx/mmcsd.h>

#if defined(FLASH_BASED_PARAMS)
#  include <parameters/flashparams/flashfs.h>
#endif

__BEGIN_DECLS
extern void led_init(void);
extern void led_on(int led);
extern void led_off(int led);
__END_DECLS

__EXPORT void board_peripheral_reset(int ms)
{
	usleep(ms * 1000);
	syslog(LOG_DEBUG, "reset done, %d ms\n", ms);
}

__EXPORT void board_on_reset(int status)
{
	for (int i = 0; i < DIRECT_PWM_OUTPUT_CHANNELS; ++i) {
		px4_arch_configgpio(PX4_MAKE_GPIO_INPUT(io_timer_channel_get_as_pwm_input(i)));
	}

	if (status >= 0) {
		up_mdelay(6);
	}
}

__EXPORT void stm32_boardinitialize(void)
{
	/* Reset PWM outputs first */
	board_on_reset(-1);

	/* Configure all GPIOs */
	const uint32_t gpio[] = PX4_GPIO_INIT_LIST;
	px4_gpio_init(gpio, arraySize(gpio));

	/* Configure LEDs */
	board_autoled_initialize();

	/* Configure SPI interfaces */
	stm32_spiinitialize();
}

__EXPORT int board_app_initialize(uintptr_t arg)
   
{
   int ret = OK;
	/* Initialize platform first */
	px4_platform_init();
	

	/* Configure the DMA allocator */
	if (board_dma_alloc_init() < 0) {
		syslog(LOG_ERR, "[boot] DMA alloc FAILED\n");
	}

	/* Initial LED state */
	drv_led_start();
	led_on(LED_BLUE);

	/* Check for hardfault */
	if (board_hardfault_init(2, true) != 0) {
		led_on(LED_BLUE);
	}

#if defined(FLASH_BASED_PARAMS)
	static sector_descriptor_t params_sector_map[] = {
		{14, 128 * 1024, 0x081C0000},
		{0, 0, 0},
	};

	/* Initialize internal flash parameter storage - page 14 (matches ArduPilot) */
	int flash_result = parameter_flashfs_init(params_sector_map, NULL, 0);

	if (flash_result != OK) {
		syslog(LOG_ERR, "[boot] FAILED to init params in FLASH %d\n", flash_result);
		led_on(LED_BLUE);
	}
#endif

	/* Initialize I2C1 (external compass) and I2C2 (baro) */
	px4_i2cbus_initialize(1);
	px4_i2cbus_initialize(2);
	
#ifdef CONFIG_MMCSD
	 ret = stm32_sdio_initialize();

	if (ret != OK) {
		syslog(LOG_ERR, "[boot] Failed to initialize SD slot: %d\n", ret);
	}
#endif

	return OK;
}
	
