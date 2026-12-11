# Agam DPM02 Power Module

The [Agam DPM02](https://www.agamrobotics.com/product-page/dpm02-digital-power-module-pdb) is a digital power module with an integrated power distribution board (PDB).
It powers the flight controller, distributes battery power to the ESCs, and reports battery voltage and current over I2C.

It is designed for flight controllers with an I2C power-monitor port, including the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md).
It suits quadcopters and other platforms with few motors.

![Agam DPM02](../../assets/hardware/power_module/agam_robotics_dpm/agam_dpm02_powermodule.png)

## Where to Buy

- [Agam DPM02 Power Module + PDB](https://www.agamrobotics.com/product-page/dpm02-digital-power-module-pdb)

## Specifications

- **Max input voltage**: 60V
- **Battery supported**: up to 12S
- **Rated current**: 100A
- **Switching regulator output**: 5V, 3A max
- **Communication protocol**: I2C
- **Capacitor**: 270µF 63V electrolytic
- **Weight**: 70g
- **IC Used**: TI INA228
- **Origin**: Designed, manufactured and assembled in India

## Package Contents

- DPM02 board with XT60 battery connector and XT30 ESC connectors
- 6-pin Molex CLIK-Mate cable to power the flight controller
- 270µF capacitor

## Wiring/Connections

1. Connect the battery to the XT60 input connector.
2. Connect the XT30 outputs to the ESCs.
3. Connect the Molex cable to the flight controller power port.

## PX4 Configuration

On the Agam Autopilot v6X-RT (PX4 v1.15 or later) the module is detected automatically.

On other flight controllers, disable the [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226) parameter if it is enabled, enable [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228) and reboot.

The current divider and voltage divider should not be set in the [Battery Configuration](../config/battery.md).

Check that the battery voltage and current are reported in QGroundControl under **Vehicle Setup > Power**.

## See Also

- [Agam DPM02 Product Page](https://www.agamrobotics.com/product-page/dpm02-digital-power-module-pdb)
