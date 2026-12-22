# ARK FPV Flight Controller

:::warning
PX4 не розробляє цей (або будь-який інший) автопілот.
Contact the [manufacturer](https://arkelectron.com/contact-us/) for hardware support or compliance issues.
:::

The USA-built ARK FPV flight controller is based on the [ARKV6X](https://arkelectron.com/product/arkv6x/) in a 30.5mm standard mounting pattern, supporting a 3-12s battery input with a regulated 12V 2A output for video transmitters and payloads.

![ARK FPV Main Photo](../../assets/flight_controller/arkfpv/ark_fpv.jpg)

:::info
This flight controller is [manufacturer supported](../flight_controller/autopilot_manufacturer_supported.md).
:::

## Where To Buy {#store}

Order from [Ark Electronics](https://arkelectron.com/product/arkv6x/) (US)

## Документація

See the documentation [Ark Electronics GitBook](https://arkelectron.gitbook.io/ark-documentation/flight-controllers/ark-fpv)

## Датчики

- [Invensense IIM-42653 Industrial IMU](https://www.invensense.tdk.com/en-us/products/6-axis/iim-42653)
- [Bosch BMP390 Barometer](https://www.bosch-sensortec.com/en/products/environmental-sensors/pressure-sensors/bmp390/)
- [ST IIS2MDC Magnetometer](https://www.st.com/en/mems-and-sensors/iis2mdc.html)

## Мікропроцесор

- [STM32H743IIK6 MCU](https://www.st.com/en/microcontrollers-microprocessors/stm32h743ii.html)
  - 480 MHz
  - 2 MB Flash
  - 1 МБ RAM

## З’єднання

- USB C
  - VBUS In, USB
- PWM
  - VBAT In, Analog Current Input, Telem RX, 4x PWM
  - JST-GH 8 Pin
- PWM EXTRA
  - 5x PWM
  - JST-SH 6 Pin
- RC INPUT
  - 5V Out, UART
  - JST-GH 4 Pin
- POWER AUX
  - 12V Out, VBAT In/Out
  - JST-GH 3 Pin
- TELEM
  - 5V Out, UART with flow control
  - JST-GH 6 Pin
- GPS
  - 5V Out, UART, I2C
  - JST-GH 6 Pin
- CAN
  - 5V Out, CAN ([CAN FD](../dronecan/index.md#can-fd) capable)
  - JST-GH 4 Pin
- VTX
  - 12V Out, UART TX/RX, UART RX
  - JST-GH 6 Pin
- SPI (OSD or External IMU)
  - 5V Out, SPI
  - JST-SH 8 Pin
- DEBUG
  - 3.3V Out, UART, SWD
  - JST-SH 6 Pin

## Вимоги до живлення

- 5.5V - 54V
- 500 mA (300 mA main system, 200 mA heater)

## Додаткова інформація

- Weight: 7.5 g with MicroSD card
- Dimensions: 3.6 x 3.6 x 0.8 cm
- USA Built - NDAA compliant
- Heater: 1W for warming sensors in extreme cold
- LED індикатори
- Слот MicroSD

## Analog OSD

An analog OSD such as the ARK OSD connects to the SPI port or to the TELEM port, and is off until configured:

- **SPI port:** set [OSD_ATXXXX_CFG](../advanced_config/parameter_reference.md#OSD_ATXXXX_CFG) to 1 for NTSC or 2 for PAL.
- **TELEM port (MSP DisplayPort):** set [MSP_OSD_CONFIG](../advanced_config/parameter_reference.md#MSP_OSD_CONFIG) to `TELEM 1`, and move MAVLink off TELEM 1 if [MAV_0_CONFIG](../advanced_config/parameter_reference.md#MAV_0_CONFIG) uses it.

Keep the VTX port for the video transmitter.

## Схема розташування виводів

See the [DS-10 Pixhawk Autopilot Bus Standard](https://arkelectron.gitbook.io/ark-documentation/flight-controllers/ark-fpv/pinout)
