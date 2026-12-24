# Agam DPM01 Pro Power Module

The [Agam DPM01 Pro](https://www.agamrobotics.com/product-page/dpm01-pro-2s-12s-digital-power-module) is the high-current version of the [Agam DPM01](agam_dpm01.md): a digital power module for 2S–12S batteries, rated at 150A continuous.
It powers the flight controller with a 5V, 3A supply and measures battery voltage and current using a TI INA228 power monitor.

::: info
This is a digital power module: it must be connected to a flight controller power port that supports I2C power monitors, such as the `POWER1` and `POWER2` ports on [Pixhawk 6X](../flight_controller/pixhawk6x.md) and [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md).
It is not compatible with analog power ports.
:::

![Agam DPM01 Pro](../../assets/hardware/power_module/agam/agam_dpm01_pro.webp)

## Where to Buy {#store}

- [Agam DPM01 Pro Power Module](https://www.agamrobotics.com/product-page/dpm01-pro-2s-12s-digital-power-module)

## Specifications {#specifications}

- **Input voltage:** 2S–12S (50V max)
- **Continuous current:** 150A
- **Short-time current:** 200A (up to 500s)
- **Power monitor:** I2C, TI INA228
- **Shunt resistor:** 0.1mΩ
- **Flight controller supply:** 5V, 3A max (switching regulator)
- **Connectors:** XT90 or AS150, pre-soldered on both sides, and a 6-pin Molex CLIK-Mate (flight controller)
- **Capacitor:** 270µF 63V electrolytic
- **Weight:** 70g
- **Origin:** Designed, manufactured and assembled in India

## Package Contents {#package_contents}

- 1x DPM01 Pro board with XT90 or AS150 connectors and the capacitor fitted
- 1x 6-pin Molex CLIK-Mate cable to power the flight controller

## Hardware Setup {#hardware_setup}

### Pinouts {#pinouts}

The flight controller connector is a 6-pin Molex CLIK-Mate, wired in the same pin order as the Pixhawk Connector Standard power port.

| Pin | Signal |
| --- | ------ |
| 1   | VCC 5V |
| 2   | VCC 5V |
| 3   | SCL    |
| 4   | SDA    |
| 5   | GND    |
| 6   | GND    |

### Wiring {#wiring}

1. Connect the battery to the input connector.
2. Connect the output connector to the ESC or power distribution board.
3. Connect the Molex cable to the flight controller's `POWER1` port (or `POWER2` for a second module).

## Firmware Support {#firmware_support}

The module's INA228 power monitor is read by the [ina228](../modules/modules_driver.md#ina228) driver, which is built into firmware by the `CONFIG_DRIVERS_POWER_MONITOR_INA228=y` key in the [board configuration](../hardware/porting_guide_config.md).
It is included in the firmware for most flight controllers with digital power ports, including [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md), but not in every build.

To check your board, look for the key in its configuration file, `boards/<vendor>/<board>/default.px4board`, or check whether [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) is listed in _QGroundControl_ (parameters are only shown for drivers that are in the firmware).

If the driver is missing, add the key to the board's `default.px4board` file, or enable it in [`boardconfig`](../hardware/porting_guide_config.md#px4-menuconfig-setup) under **Drivers > Power monitor**, and then [build and upload the firmware](../dev_setup/building_px4.md).

## PX4 Configuration {#px4_configuration}

To use the module:

1. Set [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) to `1` (enabled).
   If [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226) is enabled (it is by default on ARK flight controllers), set it to `0`.
1. Set [INA228_SHUNT](../advanced_config/parameter_reference.md#INA228_SHUNT) to `0.0001` (the module's 0.1mΩ shunt).
1. Reboot the flight controller.

On the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md) the module is detected automatically when no `SENS_EN_*` parameter is set, so step 1 is not needed.

If [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) is not available in _QGroundControl_ then the driver is not in the firmware: see [Firmware Support](#firmware_support).

Do not set the voltage divider or amps per volt ([BAT1_V_DIV](../advanced_config/parameter_reference.md#BAT1_V_DIV), [BAT1_A_PER_V](../advanced_config/parameter_reference.md#BAT1_A_PER_V)): they are only used by analog power modules.
Then set up the battery itself (number of cells, full and empty voltage) as described in [Battery Estimation Tuning](../config/battery.md).

## Testing {#testing}

Check that the battery voltage and current are reported in QGroundControl under **Vehicle Setup > Power**.

## Further Information {#further_information}

- [Agam DPM01 Pro Documentation](https://agamrobotics.gitbook.io/docs/digital-power-modules-dpm/dpm01-pro-12s) (Manufacturer docs)
