# Agam DPM01 Power Module

The [Agam DPM01](https://www.agamrobotics.com/product-page/digital-power-module-dpm01) is a digital power module that powers the flight controller and reports battery voltage and current over I2C.

It is designed for flight controllers with an I2C power-monitor port, including the [Agam Autopilot v6X-RT](../flight_controller/agam_v6xrt.md).

![Agam DPM01](../../assets/hardware/power_module/agam/agam_dpm01_powermodule.png)

## Supported Models {#supported_models}

<!-- TBD: table of the DPM01-6S and DPM01-12S variants (cells, continuous current, monitor chip). -->

## Where to Buy {#store}

- [Agam DPM01 Power Module](https://www.agamrobotics.com/product-page/digital-power-module-dpm01)

## Specifications {#specifications}

- **Variants:** DPM01-6S (2S–6S battery), DPM01-12S (2S–12S battery)
- **Input voltage:** 36V max (DPM01-6S), 50V max (DPM01-12S)
- **Continuous current:** 60A
- **Burst current:** 120A (<60s)
- **Power monitor:** I2C, TI INA226 (DPM01-6S), TI INA228 (DPM01-12S)
- **Shunt resistor:** <!-- TBD -->
- **Flight controller supply:** 5V, 3A max (switching regulator)
- **Connectors:** <!-- TBD -->
- **Capacitor:** 270µF 63V electrolytic
- **Weight:** 33g
- **Origin:** Designed, manufactured and assembled in India

## Package Contents {#package_contents}

- DPM01 board with XT60 connectors
- 6-pin Molex CLIK-Mate cable to power the flight controller
- 270µF capacitor

## Hardware Setup {#hardware_setup}

### Pinouts {#pinouts}

<!-- TBD: flight controller connector and its pin table, from the module's side. -->

### Wiring {#wiring}

1. Connect the battery to the XT60 input connector.
2. Connect the XT60 output connector to the ESC or power distribution board.
3. Connect the Molex cable to the flight controller power port.

## Firmware Support {#firmware_support}

<!-- TBD: the ina226 and ina228 drivers, their Kconfig keys, and how to check and add them. -->

## PX4 Configuration {#px4_configuration}

On the Agam Autopilot v6X-RT (PX4 v1.15 or later) the module is detected automatically, and no parameter needs to be set.

On other flight controllers, enable the parameter for the IC on your variant and reboot:

- DPM01-6S: [SENS_EN_INA226](../advanced_config/parameter_reference.md#SENS_EN_INA226)
- DPM01-12S: [SENS_EN_INA228](../advanced_config/parameter_reference.md#SENS_EN_INA228)

The current divider and voltage divider should not be set in the [Battery Configuration](../config/battery.md).

## Testing {#testing}

Check that the battery voltage and current are reported in QGroundControl under **Vehicle Setup > Power**.

## Further Information {#further_information}

- [Agam DPM01 Documentation](https://agamrobotics.gitbook.io/docs/digital-power-modules-dpm/dpm01-6s) (Manufacturer docs)
