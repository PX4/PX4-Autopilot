# Agam DPM01 Power Module

The [Agam DPM01](https://www.agamrobotics.com/product-page/digital-power-module-dpm01) is a digital power module for 2S–6S (DPM01-6S) or 2S–12S (DPM01-12S) batteries, rated at 60A continuous.
It powers the flight controller with a 5V, 3A supply and measures battery voltage and current using a TI INA226 (DPM01-6S) or TI INA228 (DPM01-12S) power monitor.

::: info
This is a digital power module: it must be connected to a flight controller power port that supports I2C power monitors, such as the `POWER1` and `POWER2` ports on [Pixhawk 6X](../flight_controller/pixhawk6x.md) and [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md).
It is not compatible with analog power ports.
:::

![Agam DPM01](../../assets/hardware/power_module/agam/agam_dpm01.webp)

## Supported Models {#supported_models}

| Model                                                                                 | Kind          | Cells  | Continuous current | Monitor   | Notes         |
| ------------------------------------------------------------------------------------- | ------------- | ------ | ------------------ | --------- | ------------- |
| [DPM01-6S](https://agamrobotics.gitbook.io/docs/digital-power-modules-dpm/dpm01-6s)   | Digital (I2C) | 2S–6S  | 60A                | TI INA226 | 36V max input |
| [DPM01-12S](https://agamrobotics.gitbook.io/docs/digital-power-modules-dpm/dpm01-12s) | Digital (I2C) | 2S–12S | 60A                | TI INA228 | 50V max input |

## Where to Buy {#store}

- [Agam DPM01 Power Module](https://www.agamrobotics.com/product-page/digital-power-module-dpm01)

## Specifications {#specifications}

- **Input voltage:** 36V max (DPM01-6S), 50V max (DPM01-12S)
- **Continuous current:** 60A
- **Burst current:** 120A (up to 60s)
- **Power monitor:** I2C, TI INA226 (DPM01-6S), TI INA228 (DPM01-12S)
- **Shunt resistor:** 0.5mΩ
- **Flight controller supply:** 5V, 3A max (switching regulator)
- **Connectors:** XT60 (battery and output), 6-pin Molex CLIK-Mate (flight controller)
- **Capacitor:** 270µF 63V electrolytic
- **Weight:** 33g
- **Origin:** Designed, manufactured and assembled in India

## Package Contents {#package_contents}

- 1x DPM01 board with XT60 connectors
- 1x 6-pin Molex CLIK-Mate cable to power the flight controller
- 1x 270µF capacitor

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

1. Connect the battery to the XT60 input connector.
2. Connect the XT60 output connector to the ESC or power distribution board.
3. Connect the Molex cable to the flight controller's `POWER1` port (or `POWER2` for a second module).

## Firmware Support {#firmware_support}

The module's power monitor is read by the [ina226](../modules/modules_driver.md#ina226) driver (DPM01-6S) or the [ina228](../modules/modules_driver.md#ina228) driver (DPM01-12S), which are built into firmware by the `CONFIG_DRIVERS_POWER_MONITOR_INA226=y` and `CONFIG_DRIVERS_POWER_MONITOR_INA228=y` keys in the [board configuration](../hardware/porting_guide_config.md).
They are included in the firmware for most flight controllers with digital power ports, including [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md), but not in every build.

To check your board, look for the key for your variant in its configuration file, `boards/<vendor>/<board>/default.px4board`, or check whether [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226) (DPM01-6S) or [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) (DPM01-12S) is listed in _QGroundControl_ (parameters are only shown for drivers that are in the firmware).

If the driver is missing, add the key to the board's `default.px4board` file, or enable it in [`boardconfig`](../hardware/porting_guide_config.md#px4-menuconfig-setup) under **Drivers > Power monitor**, and then [build and upload the firmware](../dev_setup/building_px4.md).

## PX4 Configuration {#px4_configuration}

To use the module:

1. Set the power monitor parameter for your variant to `1` (enabled):
   - DPM01-6S: [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226)
   - DPM01-12S: [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228).
     If [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226) is enabled (it is by default on ARK flight controllers), set it to `0`.
1. Reboot the flight controller.

On the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md) the module is detected automatically when no `SENS_EN_*` parameter is set, so step 1 is not needed.

If [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226) (DPM01-6S) or [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) (DPM01-12S) is not available in _QGroundControl_ then the driver is not in the firmware: see [Firmware Support](#firmware_support).

Do not set the voltage divider or amps per volt ([BAT1_V_DIV](../advanced_config/parameter_reference.md#BAT1_V_DIV), [BAT1_A_PER_V](../advanced_config/parameter_reference.md#BAT1_A_PER_V)): they are only used by analog power modules.
Then set up the battery itself (number of cells, full and empty voltage) as described in [Battery Estimation Tuning](../config/battery.md).

## Testing {#testing}

Check that the battery voltage and current are reported in QGroundControl under **Vehicle Setup > Power**.

## Further Information {#further_information}

- [Agam DPM01 Documentation](https://agamrobotics.gitbook.io/docs/digital-power-modules-dpm/dpm01-6s) (Manufacturer docs)
