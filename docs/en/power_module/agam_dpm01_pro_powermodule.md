# Agam DPM01 Pro Power Module

The [Agam DPM01 Pro](https://www.agamrobotics.com/product-page/dpm01-pro-2s-12s-digital-power-module) is the high-current version of the [Agam DPM01](agam_dpm01_powermodule.md).
It powers the flight controller and reports battery voltage and current over I2C.

It is designed for flight controllers with an I2C power-monitor port, including the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md).

![Agam DPM01 Pro](../../assets/hardware/power_module/agam/agam_dpm01_pro_powermodule.png)

## Where to Buy {#store}

- [Agam DPM01 Pro Power Module](https://www.agamrobotics.com/product-page/dpm01-pro-2s-12s-digital-power-module)

## Specifications {#specifications}

- **Input voltage:** 2S–12S (50V max)
- **Continuous current:** 200A
- **Burst current:** 300A (<60s)
- **Power monitor:** I2C, TI INA228
- **Shunt resistor:** <!-- TBD -->
- **Flight controller supply:** 5V, 3A max (switching regulator)
- **Connectors:** XT90 or AS150, pre-soldered on both sides, and a Molex interface connector
- **Capacitor:** 270µF 63V electrolytic
- **Weight:** 70g
- **Origin:** Designed, manufactured and assembled in India

## Package Contents {#package_contents}

- DPM01 Pro board with XT90 or AS150 connectors and the capacitor fitted

## Hardware Setup {#hardware_setup}

### Pinouts {#pinouts}

<!-- TBD: flight controller connector and its pin table, from the module's side. -->

### Wiring {#wiring}

1. Connect the battery to the input connector.
2. Connect the output connector to the ESC or power distribution board.
3. Connect the Molex cable to the flight controller power port.

## Firmware Support {#firmware_support}

<!-- TBD: the ina228 driver, its Kconfig key, and how to check and add it. -->

## PX4 Configuration {#px4_configuration}

- Disable the `SENS_EN_INA226` parameter if it is enabled.
- Enable the `SENS_EN_INA228` parameter (not needed on the Agam Autopilot v6X-RT with PX4 v1.15 or later, which detects the module automatically).
- Reboot the flight controller.
- Set the `INA228_SHUNT` parameter to 0.0001.
- Reboot the flight controller.

The current divider and voltage divider should not be set in the [Battery Configuration](../config/battery.md).

## Testing {#testing}

<!-- TBD: how to check the battery voltage and current are reported. -->

## Further Information {#further_information}

- [Agam DPM01 Pro Documentation](https://agamrobotics.gitbook.io/docs/digital-power-modules-dpm/dpm01-pro-12s) (Manufacturer docs)
