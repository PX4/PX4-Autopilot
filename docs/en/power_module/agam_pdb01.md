# Agam PDB01 Power Distribution Board

The [Agam PDB01](https://www.agamrobotics.com/product-page/agampdb) is a power distribution board for use with the [Agam DPM01](agam_dpm01.md) power module, rated at 60A continuous.
It shares battery power between the ESCs and other devices.
It has no voltage or current monitor of its own.

![Agam PDB01](../../assets/hardware/power_module/agam/agam_pdb01.webp)

## Where to Buy {#store}

- [Agam PDB01](https://www.agamrobotics.com/product-page/agampdb)

The PDB01 is available in two variants:

- Plain PDB01, with no XT30 connectors soldered
- PDB01 with XT30 connectors pre-soldered

## Specifications {#specifications}

- **Input voltage:** no limit from the board itself (the XT60 input connector is rated to 500V)
- **Continuous current:** 60A
- **Burst current:** 120A (up to 60s)
- **Power distribution:** 6 XT30 connectors, one per device
- **Connectors:** XT60 input
- **Dimensions:** 50 x 50mm
- **Mounting hole spacing:** 45 x 45mm
- **Origin:** Designed, manufactured and assembled in India

## Hardware Setup {#hardware_setup}

1. Connect the output of the power module (such as the XT60 output of the [Agam DPM01](agam_dpm01.md)) to the XT60 input.
2. On the plain variant, solder XT30 connectors to the outputs.
3. Connect the ESCs and other devices to the XT30 outputs.

## Further Information {#further_information}

- [Agam PDB Documentation](https://agamrobotics.gitbook.io/docs/digital-power-modules-dpm/power-distribution-board-pdb) (Manufacturer docs)
