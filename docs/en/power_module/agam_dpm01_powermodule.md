# Agam DPM01 Power Module

The [Agam DPM01](https://www.agamrobotics.com/product-page/digital-power-module-dpm01) is a digital power module that powers the flight controller and reports battery voltage and current over I2C.

It is designed for flight controllers with an I2C power-monitor port, including the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md).

![Agam DPM01](../../assets/hardware/power_module/agam_robotics_dpm/agam_dpm01_powermodule.png)

## Where to Buy

- [Agam DPM01 Power Module](https://www.agamrobotics.com/product-page/digital-power-module-dpm01)

## Specifications

- **Variants**: DPM01-6S (2S–6S battery), DPM01-12S (2S–12S battery)
- **Max input voltage**: 36V (DPM01-6S), 50V (DPM01-12S)
- **Rated current**: 60A
- **Max current**: 120A (<60s)
- **Switching regulator output**: 5V, 3A max
- **Communication protocol**: I2C
- **Capacitor**: 270µF 63V electrolytic
- **Weight**: 33g
- **IC Used**: TI INA226 (DPM01-6S), TI INA228 (DPM01-12S)
- **Origin**: Designed, manufactured and assembled in India

## Package Contents

- DPM01 board with XT60 connectors
- 6-pin Molex CLIK-Mate cable to power the flight controller
- 270µF capacitor

## Wiring/Connections

1. Connect the battery to the XT60 input connector.
2. Connect the XT60 output connector to the ESC or power distribution board.
3. Connect the Molex cable to the flight controller power port.

## PX4 Configuration

On the Agam Autopilot v6X-RT (PX4 v1.15 or later) the module is detected automatically, and no parameter needs to be set.

On other flight controllers, enable the parameter for the IC on your variant and reboot:

- DPM01-6S: [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226)
- DPM01-12S: [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228)

The current divider and voltage divider should not be set in the [Battery Configuration](../config/battery.md).

Check that the battery voltage and current are reported in QGroundControl under **Vehicle Setup > Power**.

## See Also

- [Agam DPM01 Documentation](https://agamrobotics.gitbook.io/docs/digital-power-modules-dpm/dpm01-6s) (Manufacturer docs)
