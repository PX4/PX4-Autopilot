# Agam DPM02 Power Module

The [Agam DPM02](https://www.agamrobotics.com/product-page/dpm02-digital-power-module-pdb) is a digital power module with an integrated power distribution board (PDB).
It powers the flight controller, distributes battery power to the ESCs, and reports battery voltage and current over I2C.

It suits quadcopters and other platforms with few motors.

::: info
This is a digital power module: it must be connected to a flight controller power port that supports I2C power monitors, such as the `POWER1` and `POWER2` ports on [Pixhawk 6X](../flight_controller/pixhawk6x.md) and [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md).
It is not compatible with analog power ports.
:::

![Agam DPM02](../../assets/hardware/power_module/agam/agam_dpm02_powermodule.png)

## Where to Buy {#store}

- [Agam DPM02 Power Module + PDB](https://www.agamrobotics.com/product-page/dpm02-digital-power-module-pdb)

## Specifications {#specifications}

- **Input voltage:** up to 12S (60V max)
- **Continuous current:** 100A
- **Power monitor:** I2C, TI INA228
- **Shunt resistor:** <!-- TBD -->
- **Flight controller supply:** 5V, 3A max (switching regulator)
- **Power distribution:** XT30 ESC outputs <!-- TBD: number of outputs -->
- **Connectors:** XT60 (battery), XT30 (ESC outputs), 6-pin Molex CLIK-Mate (flight controller)
- **Capacitor:** 270µF 63V electrolytic
- **Dimensions:** <!-- TBD -->
- **Mounting hole spacing:** <!-- TBD -->
- **Weight:** 70g
- **Origin:** Designed, manufactured and assembled in India

## Package Contents {#package_contents}

- DPM02 board with XT60 battery connector and XT30 ESC connectors
- 6-pin Molex CLIK-Mate cable to power the flight controller
- 270µF capacitor

## Hardware Setup {#hardware_setup}

### Pinouts {#pinouts}

<!-- TBD: flight controller connector and its pin table, from the module's side. -->

### Wiring {#wiring}

1. Connect the battery to the XT60 input connector.
2. Connect the XT30 outputs to the ESCs.
3. Connect the Molex cable to the flight controller power port.

## Firmware Support {#firmware_support}

The module's INA228 power monitor is read by the [ina228](../modules/modules_driver.md#ina228) driver, which is built into firmware by the `CONFIG_DRIVERS_POWER_MONITOR_INA228=y` key in the [board configuration](../hardware/porting_guide_config.md).
It is included in the firmware for most flight controllers with digital power ports, including [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md), but not in every build.

To check your board, look for the key in its configuration file, `boards/<vendor>/<board>/default.px4board`, or check whether [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) is listed in _QGroundControl_ (parameters are only shown for drivers that are in the firmware).

If the driver is missing, add the key to the board's `default.px4board` file, or enable it in [`boardconfig`](../hardware/porting_guide_config.md#px4-menuconfig-setup) under **Drivers > Power monitor**, and then [build and upload the firmware](../dev_setup/building_px4.md).

## PX4 Configuration {#px4_configuration}

To use the module:

1. Set [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) to `1` (enabled).
   If [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226) is enabled (it is by default on ARK flight controllers), set it to `0`.
1. Reboot the flight controller.

On the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md) the module is detected automatically when no `SENS_EN_*` parameter is set, so step 1 is not needed.

If [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) is not available in _QGroundControl_ then the driver is not in the firmware: see [Firmware Support](#firmware_support).

Do not set the voltage divider or amps per volt ([BAT1_V_DIV](../advanced_config/parameter_reference.md#BAT1_V_DIV), [BAT1_A_PER_V](../advanced_config/parameter_reference.md#BAT1_A_PER_V)): they are only used by analog power modules.
Then set up the battery itself (number of cells, full and empty voltage) as described in [Battery Estimation Tuning](../config/battery.md).

## Testing {#testing}

Check that the battery voltage and current are reported in QGroundControl under **Vehicle Setup > Power**.

## Further Information {#further_information}

- [Agam DPM02 Product Page](https://www.agamrobotics.com/product-page/dpm02-digital-power-module-pdb)
