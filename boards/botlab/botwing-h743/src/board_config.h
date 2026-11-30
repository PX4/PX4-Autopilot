/****************************************************************************
 *
 *   Copyright (c) 2024 PX4 Development Team. All rights reserved.
 *
 * Botwing
 ********/

#pragma once

#include <px4_platform_common/px4_config.h>
#include <nuttx/compiler.h>
#include <stdint.h>
#include <stm32_gpio.h>

/* =========================================================
 * Basic Board Info
 * ========================================================= */
#undef BOARD_USES_PX4IO_VERSION

/* =========================================================
 * LEDs
 * ========================================================= */
#define GPIO_nLED_BLUE   /* PE3 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_50MHz|GPIO_OUTPUT_SET|GPIO_PORTE|GPIO_PIN3)
#define GPIO_nLED_GREEN  /* PE4 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_50MHz|GPIO_OUTPUT_SET|GPIO_PORTE|GPIO_PIN4)
#define BOARD_HAS_CONTROL_STATUS_LEDS   1
#define BOARD_ARMED_LED  LED_BLUE
#define BOARD_OVERLOAD_LED LED_BLUE

/* =========================================================
 * ADC
 * ========================================================= */
#define PX4_ADC_GPIO  \
	/* PC0 */  GPIO_ADC123_INP10,  \
	/* PC1 */  GPIO_ADC123_INP11

#define ADC_BATTERY_VOLTAGE_CHANNEL    10
#define ADC_BATTERY_CURRENT_CHANNEL    11

#define ADC_CHANNELS \
	((1 << ADC_BATTERY_VOLTAGE_CHANNEL) | (1 << ADC_BATTERY_CURRENT_CHANNEL))

/* =========================================================
 * PWM
 * ========================================================= */
#define DIRECT_PWM_OUTPUT_CHANNELS   8
#define BOARD_NUM_IO_TIMERS          2

/* =========================================================
 * RC Input (PPM on PE9)
 * ========================================================= */
/*#define RC_SERIAL_PORT          "/dev/ttyS0"
#define BOARD_SUPPORTS_RC_SERIAL_PORT_OUTPUT
#define GPIO_PPM_IN          (GPIO_ALT|GPIO_AF1|GPIO_SPEED_50MHz|GPIO_PULLDOWN|GPIO_PORTE|GPIO_PIN9)
#define HRT_PPM_CHANNEL          1*/

/* =========================================================
 * SPI
 * ========================================================= */
#define GPIO_SPI1_CS_ICM42688P /* PA4 */  (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTA|GPIO_PIN4)
#define GPIO_SPI4_CS_ICM42605  /* PC13 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTC|GPIO_PIN13)
#define GPIO_SPI2_CS_OSD       /* PB12 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTB|GPIO_PIN12)
#define GPIO_SPI3_CS_FLASH     /* PC15 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_SET|GPIO_PORTC|GPIO_PIN15)

/*(all default LOW) */
#define GPIO_9V_EN   /* PD10 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTD|GPIO_PIN10)
#define GPIO_PINIO2  /* PD11 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTD|GPIO_PIN11)
#define GPIO_CAM_C   /* PE10 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTE|GPIO_PIN10)

/* Buzzer on PA15 */
#define GPIO_TONE_ALARM_IDLE       /* PA15 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTA|GPIO_PIN15)
#define GPIO_TONE_ALARM_GPIO       /* PA15 */ (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_2MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTA|GPIO_PIN15)

/* SD card (SDMMC1) */
#define SDIO_SLOTNO                  0
#define SDIO_MINOR                   0

/* =========================================================
 * USB OTG FS
 * ========================================================= */
/* PA11 = OTG_FS_DM */
/* PA12 = OTG_FS_DP */


/* =========================================================
 * Serial Ports (UARTs) - Only define if not already defined
 * ========================================================= */





/* =========================================================
 * GPIO Init List
 * ========================================================= */
#define PX4_GPIO_INIT_LIST {   \
           PX4_ADC_GPIO,           \
          GPIO_SPI1_CS_ICM42688P, \
          GPIO_SPI4_CS_ICM42605,  \
          GPIO_SPI2_CS_OSD,       \
          GPIO_SPI3_CS_FLASH,     \
          GPIO_9V_EN,             \
          GPIO_PINIO2,            \
          GPIO_CAM_C,             \
          GPIO_TONE_ALARM_IDLE,   \
          GPIO_USART1_TX,  GPIO_USART1_RX,  \
          GPIO_USART2_TX,  GPIO_USART2_RX,  \
          GPIO_USART3_TX,  GPIO_USART3_RX,  \
          GPIO_UART4_TX,   GPIO_UART4_RX,   \
          GPIO_USART6_TX,  GPIO_USART6_RX,  \
          GPIO_UART7_TX,   GPIO_UART7_RX,   \
          GPIO_UART8_TX,   GPIO_UART8_RX,   \
          GPIO_CAN1_RX,        \
          GPIO_CAN1_TX,        \
}
/* =========================================================
 * TELEMETRY1 (USART1)
 * ========================================================= */

#define PX4_UART_TEL1           USART3_BASE
#define TEL1_UART               USART3
#define TEL1_RX_GPIO            GPIO_USART3_RX
#define TEL1_TX_GPIO            GPIO_USART3_TX

/* =========================================================
 * GPS (on UART8 by default)
 * ========================================================= */
#define PX4_UART_GPS1           UART4_BASE
#define GPS1_UART               UART4
#define GPS1_RX_GPIO            GPIO_UART4_RX
#define GPS1_TX_GPIO            GPIO_UART4_TX

/* =========================================================
 * TELEMETRY2 (UART7)
 * ========================================================= */

#define PX4_UART_TEL2           UART7_BASE
#define TEL2_UART               UART7
#define TEL2_RX_GPIO            GPIO_UART7_RX
#define TEL2_TX_GPIO            GPIO_UART7_TX


/* =========================================================
 * Misc / Power / Flash
 * ========================================================= */
#define BOARD_ENABLE_CONSOLE_BUFFER
#define BOARD_HAS_ON_RESET              1

#define BOARD_NUMBER_BRICKS             1
#define BOARD_ADC_USB_CONNECTED         0
#define BOARD_ADC_USB_VALID             BOARD_ADC_USB_CONNECTED
#define BOARD_ADC_BRICK_VALID           (1)
#define BOARD_ADC_PERIPH_5V_OC          (0)
#define BOARD_ADC_HIPOWER_5V_OC         (0)

#define HRT_TIMER               8
#define HRT_TIMER_CHANNEL       3
#define BOARD_DMA_ALLOC_POOL_SIZE       5120

__BEGIN_DECLS
#ifndef __ASSEMBLY__
extern void stm32_spiinitialize(void);
extern void board_peripheral_reset(int ms);
extern int stm32_sdio_initialize(void);
#include <px4_platform_common/board_common.h>
#endif /* __ASSEMBLY__ */
__END_DECLS

/* Flash parameters (matches your hwdef) */
#define BOARD_FLASH_PARAMS_SIZE          (128 * 1024)
#define BOARD_FLASH_PARAMS_ADDRESS       0x081C0000
#define FLASH_BASED_PARAMS

/*#define BOARD_HAS_NO_COMPASS*/
#undef BOARD_HAS_STATIC_MANIFEST
