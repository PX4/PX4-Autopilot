# Agam DPM02 Power Module

The [Agam DPM02](https://www.agamrobotics.com/product-page/dpm02-digital-power-module-pdb) is a digital power module with an integrated power distribution board (PDB).
It powers the flight controller, distributes battery power to the ESCs, and reports battery voltage and current over I2C.

It is designed for flight controllers with an I2C power-monitor port, including the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md).
It suits quadcopters and other platforms with few motors.

![Agam DPM02](../../assets/hardware/power_module/agam/agam_dpm02_powermodule.png)

## Where to Buy {#store}

- [Agam DPM02 Power Module + PDB](https://www.agamrobotics.com/product-page/dpm02-digital-power-module-pdb)

## Specifications {#specifications}

- **Input voltage:** up to 12S (60V max)
- **Continuous current:** 100A
- **Power monitor:** I2C, TI INA228
- **Shunt resistor:** <!-- TBD -->
- **Flight controller supply:** 5V, 3A max (switching regulator)
- **Power distribution:** <!-- TBD -->
- **Connectors:** <!-- TBD -->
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

<!-- TBD: the ina228 driver, its Kconfig key, and how to check and add it. -->

## PX4 Configuration {#px4_configuration}

On the Agam Autopilot v6X-RT (PX4 v1.15 or later) the module is detected automatically.

On other flight controllers, disable the [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226) parameter if it is enabled, enable [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) and reboot.

The current divider and voltage divider should not be set in the [Battery Configuration](../config/battery.md).

## Testing {#testing}

Check that the battery voltage and current are reported in QGroundControl under **Vehicle Setup > Power**.

## Further Information {#further_information}

- [Agam DPM02 Product Page](https://www.agamrobotics.com/product-page/dpm02-digital-power-module-pdb)
