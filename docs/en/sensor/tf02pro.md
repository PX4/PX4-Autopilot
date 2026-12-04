# Benewake TF02 Pro LiDAR

The Benewake [TF02 Pro](https://en.benewake.com/) is a time-of-flight LiDAR [rangefinder](../sensor/rangefinders.md) with a range of 0.1–35m (as limited by PX4).
It connects to the flight controller over I2C or a serial port (UART).

## Firmware Support {#firmware_support}

The rangefinder is supported by the [tf02pro](../modules/modules_driver_distance_sensor.md#tf02pro) driver, which is built into firmware by either of the following [board configuration](../hardware/porting_guide_config.md) keys:

- `CONFIG_COMMON_DISTANCE_SENSOR=y`: the common set of rangefinder drivers, which includes this one.
- `CONFIG_DRIVERS_DISTANCE_SENSOR_TF02PRO=y`: this driver on its own.

## PX4 Configuration {#px4_configuration}

### I2C

Connect the sensor to an I2C bus (default address `0x10`), set [SENS_EN_TF02PRO](../advanced_config/parameter_reference.md#SENS_EN_TF02PRO) to `1` and reboot.

### UART

Connect the sensor to a serial port, [configure the port](../peripherals/serial_configuration.md) using [SENS_TF02PRO_CFG](../advanced_config/parameter_reference.md#SENS_TF02PRO_CFG), and reboot.
The baud rate (115200) is set by the driver.

On start, the driver sets the sensor to centimetre output and a 250Hz frame rate.
These settings are not saved to the sensor's flash memory, so they are applied again on every boot.

The configuration that is common to all rangefinders, such as the sensor position offsets used by the estimator, is covered in [Rangefinders > Configuration/Setup](../sensor/rangefinders.md#configuration).

## Testing {#testing}

Check that the driver is running, and see its error counters, using the _QGroundControl MAVLink Console_:

```sh
tf02pro status
listener distance_sensor
```
