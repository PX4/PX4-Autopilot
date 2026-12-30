# Benewake TF02-Pro LiDAR

<Badge type="tip" text="PX4 v1.14" />

The Benewake [TF02-Pro](https://en.benewake.com/TF02Pro/index.html) is a time-of-flight LiDAR [rangefinder](../sensor/rangefinders.md) with a range of 0.1–40m (PX4 caps this to 35m).
It connects to the flight controller using I2C or a serial port (UART).

<!-- TBD: hero photo of the sensor, in docs/assets/hardware/sensors/tf02pro/ -->

## Specifications {#specifications}

- **Technology:** Time-of-flight, 850nm infrared laser (VCSEL)
- **Range:** 0.1–40m at 90% reflectivity, 0.1–13.5m at 10% reflectivity; PX4 uses 0.1–35m
- **Update rate:** 100Hz by default, adjustable 1–1000Hz (PX4 reads the sensor at 10Hz over I2C)
- **Field of view:** 3°
- **Accuracy:** ±5cm from 0.1–5m, ±1% from 5–40m
- **Resolution:** 1cm
- **Interface:** UART (default) at 115200 baud, 8N1, or I2C at up to 400kbps (default address `0x10`); 3.3V (LVTTL)
- **Input voltage:** 5–12V
- **Current draw:** ≤200mA average, 300mA peak
- **Dimensions:** 69 x 41.5 x 26mm
- **Weight:** 50g (with cable)
- **Operating temperature:** -20°C to 60°C
- **Ingress protection:** IP65
- **Laser class:** Class 1 (IEC 60825)

## Where to Buy {#store}

- [Benewake](https://en.benewake.com/TF02Pro/index.html)

## Sensor Configuration {#sensor_configuration}

<!-- TBD: how to switch the sensor to I2C mode, and how to restore the serial settings the driver needs -->

The driver uses the sensor's factory output settings: 100 Hz frames with the distance in centimetres.
It does not change the sensor's configuration.
If the sensor was set to millimetre output (for example with the Benewake PC software), set it back to centimetres, or the distance reads 10 times too large.

## Hardware Setup {#hardware_setup}

### Mounting {#mounting}

<!-- TBD: orientation, and what must be kept clear of the lens -->

### Pinouts {#pinouts}

<!-- TBD: connector type, and a table of wires and signals -->

### Wiring {#wiring}

#### I2C {#wiring_i2c}

<!-- TBD: port, wiring table, power and address -->

#### Serial {#wiring_serial}

<!-- TBD: port, wiring table and power -->

## Firmware Support {#firmware_support}

The rangefinder is supported by two drivers:

- [tf02pro](../modules/modules_driver_distance_sensor.md#tf02pro) for I2C.
- [tf02pro_serial](../modules/modules_driver_distance_sensor.md#tf02pro-serial) for a serial port.

They are built into firmware by either of the following [board configuration](../hardware/porting_guide_config.md) keys:

- `CONFIG_COMMON_DISTANCE_SENSOR=y`: the common set of rangefinder drivers, which includes both.
- `CONFIG_DRIVERS_DISTANCE_SENSOR_TF02PRO=y` (I2C) or `CONFIG_DRIVERS_DISTANCE_SENSOR_TF02PRO_SERIAL=y` (serial): one driver on its own.

## PX4 Configuration {#px4_configuration}

The configuration that is common to all rangefinders, such as the sensor position offsets used by the estimator, is covered in [Rangefinders > Configuration/Setup](../sensor/rangefinders.md#configuration).

### I2C {#px4_configuration_i2c}

Connect the sensor to an I2C bus (default address `0x10`), set [SENS_EN_TF02PRO](../advanced_config/parameter_reference.md#SENS_EN_TF02PRO) to `1` and reboot.

### Serial {#px4_configuration_serial}

Connect the sensor to a serial port, [configure the port](../peripherals/serial_configuration.md) using [SENS_TF02PRO_CFG](../advanced_config/parameter_reference.md#SENS_TF02PRO_CFG), and reboot.
The baud rate (115200) is set by the driver.

## Testing {#testing}

Check that the driver is running, and see its error counters, using the _QGroundControl MAVLink Console_:

```sh
tf02pro status          # I2C
tf02pro_serial status   # serial
listener distance_sensor
```

## Developer Information {#developer_information}

Weak (strength below 60) and saturated readings, and the 45 m value the sensor reports when it has no target, are dropped.
If no valid frame arrives for 300 ms (for example when the sensor loses power), the driver reopens the serial port and continues when data returns.

## Further Information {#further_information}

<!-- TBD: module references, datasheet and user manual -->
