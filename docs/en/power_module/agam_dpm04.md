# Agam DPM04 Power Module

The [Agam DPM04](https://www.agamrobotics.com/product-page/agam-dpm04-pdb-digital-power-module-bec-5v-and-12v) is a high-current digital power module and power distribution board (PDB), rated at 300A continuous, with two BECs.
It powers the flight controller from its 5V BEC and measures battery voltage and current over I2C.

::: info
This is a digital power module: it must be connected to a flight controller power port that supports I2C power monitors, such as the `POWER1` and `POWER2` ports on [Pixhawk 6X](../flight_controller/pixhawk6x.md) and [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md).
It is not compatible with analog power ports.
:::

![Agam DPM04](../../assets/hardware/power_module/agam/agam_dpm04.webp)

## Where to Buy {#store}

Order this module from:

- [Agam Robotics](https://www.agamrobotics.com/product-page/agam-dpm04-pdb-digital-power-module-bec-5v-and-12v)

## Specifications {#specifications}

- **Input voltage:** 6S–14S
- **Continuous current:** 300A
- **Burst current:** 500A (up to 60s)
- **Power monitor:** I2C, TI INA228
- **Shunt resistor:** Two 0.2mΩ shunt resistors in parallel (0.1mΩ combined), 15W rated each
- **Flight controller supply:** 5V, from the left BEC
- **Power outputs:**
  - Left BEC: 5V
  - Right BEC: 12V by default, 5V or 24V on request
  - 5V and 12V: 8A continuous, 10A short-time (up to 1500s) per BEC
  - 24V: 5A continuous, 6A short-time (up to 1500s)
- **Power distribution:**
  - 10 XT90 female outputs on the bottom side (not all fitted on every unit)
  - 4 vertical XT60 male outputs on the top side
- **Connectors:**
  - Battery input: brass inserts
  - Flight controller: 6-pin Molex CLIK-Mate (custom wiring order, see below)
  - Shipped with AWG8 wires terminated with AS150 connectors, or with loose wires, or without wires
- **Capacitor:** 270µF 63V or 1000µF 100V electrolytic capacitor on each BEC input, depending on the batch
- **Dimensions:** 125 x 120mm
- **Mounting hole spacing:** 108 x 76mm, M3 (3.2mm holes)
- **Weight:** approximately 224g (with all connectors, brass inserts, BECs and both capacitors fitted)
- **Origin:** Designed, manufactured and assembled in India

::: warning
The continuous and burst current ratings are for the PCB and shunt resistors.
The supplied connectors and wires may not support more than 150A.
Above 150A, you are responsible for choosing connectors and wires rated for the current you draw.
:::

## Package Contents {#package_contents}

- 1x DPM04 board with the BECs, capacitors and connectors fitted
- AWG8 wires, with AS150 connector, or loose, or none, depending on your order
- 1x 6-pin Molex CLIK-Mate cable

::: warning
The CLIK-Mate cable supplied with the DPM04 uses a custom wiring order.
Do not use an off-the-shelf CLIK-Mate cable.
:::

## Hardware Setup {#hardware_setup}

### Pinouts {#pinouts}

The flight controller connector is a 6-pin Molex CLIK-Mate.
Its pin order is the reverse of the Pixhawk Connector Standard power port, so the supplied cable crosses it over to the standard order at the flight controller end.

| Pin | Signal |
| --- | ------ |
| 1   | GND    |
| 2   | GND    |
| 3   | SDA    |
| 4   | SCL    |
| 5   | VCC 5V |
| 6   | VCC 5V |

### Wiring {#wiring}

1. Connect the battery to the input wires.
2. Connect the ESCs and other loads to the XT90 and XT60 outputs.
3. Connect the supplied CLIK-Mate cable between the connector on the board and the flight controller's `POWER1` port (or `POWER2` for a second module).
   It powers the flight controller from the 5V BEC and carries the power monitor data.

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
1. If your vehicle can draw more than 327.68A (the default), set [INA228_CURRENT](../advanced_config/parameter_reference.md#INA228_CURRENT) to at least the highest current it draws.
1. Reboot the flight controller.

On the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md) the module is detected automatically when no `SENS_EN_*` parameter is set, so step 1 is not needed.

If [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) is not available in _QGroundControl_ then the driver is not in the firmware: see [Firmware Support](#firmware_support).

::: info
Readings cannot go above the value of [INA228_CURRENT](../advanced_config/parameter_reference.md#INA228_CURRENT).
In PX4 v1.18 and earlier the maximum value of `INA228_CURRENT` is `327.68`, so higher currents can't be measured.

Setting it above `409.6` reduces the resolution from about 0.8mA to about 3mA.
:::

Do not set the voltage divider or amps per volt ([BAT1_V_DIV](../advanced_config/parameter_reference.md#BAT1_V_DIV), [BAT1_A_PER_V](../advanced_config/parameter_reference.md#BAT1_A_PER_V)): they are only used by analog power modules.
Then set up the battery itself (number of cells, full and empty voltage) as described in [Battery Estimation Tuning](../config/battery.md).

## Testing {#testing}

Check that the battery voltage and current are reported in QGroundControl under **Vehicle Setup > Power**.
