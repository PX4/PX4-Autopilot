# Agam DPM04 Power Module

The [Agam DPM04](https://www.agamrobotics.com/product-page/agam-dpm04-pdb-digital-power-module-bec-5v-and-12v) is a high-current power distribution board with a digital power monitor and two BECs. It measures battery voltage and current through an I2C interface.

![Agam DPM04](../../assets/hardware/power_module/agam/agam_dpm04_powermodule.png)

## Where to Buy {#store}

Order this module from:

- [Agam Robotics](https://www.agamrobotics.com/product-page/agam-dpm04-pdb-digital-power-module-bec-5v-and-12v)

## Specifications {#specifications}

- **Input voltage:** 6S–14S
- **Continuous current:** 300A (the usable current is limited by the wires and connectors you use)
- **Burst current:** 500A
- **Power monitor:** I2C, TI INA228
- **Shunt resistor:** Two 0.2mΩ shunt resistors in parallel (0.1mΩ combined), 15W rated each
- **Flight controller supply:** 5V, from the left BEC
- **Power outputs:**
  - Left BEC: 5V
  - Right BEC: 12V by default, 5V or 24V on request
  - 10A per BEC (6A for the 24V version)
- **Power distribution:**
  - 10 XT90 female outputs on the bottom side (not all fitted on every unit)
  - 4 vertical XT60 male outputs on the top side
- **Connectors:**
  - Battery input: brass inserts
  - Flight controller: <!-- TBD -->
  - Shipped with AWG8 wires terminated with AS150 connectors, or with loose wires, or without wires
- **Capacitor:** 270µF 63V electrolytic capacitor on each BEC input
- **Dimensions:** 125mm x 120mm
- **Mounting hole spacing:** <!-- TBD -->
- **Weight:** approximately 224g (with all connectors, brass inserts, BECs and both capacitors fitted)
- **Origin:** Designed, manufactured and assembled in India

## Package Contents {#package_contents}

- DPM04 board with the BECs, capacitors and connectors fitted
- AWG8 wires, with AS150 connector, or loose, or none, depending on your order
- 1x 6-pin Molex CLIK-Mate cable

::: warning
The CLIK-Mate cable supplied with the DPM04 uses a custom wiring order.
Do not use an off-the-shelf CLIK-Mate cable.
:::

## Hardware Setup {#hardware_setup}

### Pinouts {#pinouts}

<!-- TBD: pin table of the supplied CLIK-Mate cable's custom wiring order, from the module's side. -->

### Wiring {#wiring}

1. Connect the battery to the input wires.
2. Connect the ESCs and other loads to the XT90 and XT60 outputs.
3. Connect the supplied CLIK-Mate cable between the connector on the board and the flight controller power port. It powers the flight controller from the 5V BEC and carries the power monitor data.

## Firmware Support {#firmware_support}

<!-- TBD: the ina228 driver, its Kconfig key, and how to check and add it. -->

## PX4 Configuration {#px4_configuration}

- Disable the `SENS_EN_INA226` parameter if it is enabled.
- Enable the `SENS_EN_INA228` parameter (not needed on the Agam Autopilot v6X-RT with PX4 v1.15 or later, which detects the module automatically).
- Reboot the flight controller.
- Set the `INA228_SHUNT` parameter to 0.0001.
- Set the `INA228_CURRENT` parameter to the highest current your setup can draw, for example 500.
- Reboot the flight controller.

::: info
Readings cannot go above the value you set, so set `INA228_CURRENT` to at least the highest current you expect.
Up to 409.6 the resolution is finest, about 0.8mA. Above 409.6 it is about 3mA, however high the value is set.
:::

## Testing {#testing}

<!-- TBD: how to check the battery voltage and current are reported. -->

## Further Information {#further_information}

- [Agam Robotics](https://www.agamrobotics.com/)
