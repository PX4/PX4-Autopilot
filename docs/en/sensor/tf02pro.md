# Benewake TF02 Pro LiDAR

The Benewake [TF02 Pro](https://en.benewake.com/) is a time-of-flight LiDAR [rangefinder](../sensor/rangefinders.md) with a range of 0.1–35 m (as limited by PX4).
It connects to the flight controller over I2C or a serial port (UART).

## Firmware Support {#firmware_support}

The rangefinder is supported by two drivers:

- [tf02pro](../modules/modules_driver_distance_sensor.md#tf02pro) for I2C.
- [tf02pro_serial](../modules/modules_driver_distance_sensor.md#tf02pro-serial) for a serial port.

They are built into firmware by either of the following [board configuration](../hardware/porting_guide_config.md) keys:

- `CONFIG_COMMON_DISTANCE_SENSOR=y`: the common set of rangefinder drivers, which includes both.
- `CONFIG_DRIVERS_DISTANCE_SENSOR_TF02PRO=y` (I2C) or `CONFIG_DRIVERS_DISTANCE_SENSOR_TF02PRO_SERIAL=y` (serial): one driver on its own.

## PX4 Configuration {#px4_configuration}

### I2C

Connect the sensor to an I2C bus (default address `0x10`), set [SENS_EN_TF02PRO](../advanced_config/parameter_reference.md#SENS_EN_TF02PRO) to `1` and reboot.

### UART

Connect the sensor to a serial port, [configure the port](../peripherals/serial_configuration.md) using [SENS_TF02PRO_CFG](../advanced_config/parameter_reference.md#SENS_TF02PRO_CFG), and reboot.
The baud rate (115200) is set by the driver.

The driver uses the sensor's factory output settings: 100 Hz frames with the distance in centimetres.
It does not change the sensor's configuration.
If the sensor was set to millimetre output (for example with the Benewake PC software), set it back to centimetres, or the distance reads 10 times too large.

Weak (strength below 60) and saturated readings, and the 45 m value the sensor reports when it has no target, are dropped.
If no valid frame arrives for 300 ms (for example when the sensor loses power), the driver reopens the serial port and continues when data returns.

The configuration that is common to all rangefinders, such as the sensor position offsets used by the estimator, is covered in [Rangefinders > Configuration/Setup](../sensor/rangefinders.md#configuration).

## Testing {#testing}

Check that the driver is running, and see its error counters, using the _QGroundControl MAVLink Console_:

```sh
tf02pro status          # I2C
tf02pro_serial status   # serial
listener distance_sensor
```
