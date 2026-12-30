# Benewake TF02-Pro LiDAR

<Badge type="tip" text="PX4 v1.14" />

The Benewake [TF02-Pro](https://en.benewake.com/TF02Pro/index.html) is a time-of-flight LiDAR [rangefinder](../sensor/rangefinders.md) with a range of 0.1–40m (the PX4 driver limits this to 35m).
It connects to the flight controller using I2C or a serial port (UART).

<!-- TBD: hero photo of the sensor, in docs/assets/hardware/sensors/tf02pro/ -->

## Specifications {#specifications}

- **Technology:** Time-of-flight, 850nm infrared laser (VCSEL)
- **Range:** 0.1–40m at 90% reflectivity, 0.1–13.5m at 10% reflectivity; PX4 uses 0.1–35m.
  This limit is set in the driver and cannot be configured.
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
- [Mouser](https://www.mouser.com/en/ProductDetail/Benewake/TF02-Pro-Uart?qs=DPoM0jnrROW%252BoLJwOwmOVA%3D%3D)

## Sensor Configuration {#sensor_configuration}

The PX4 drivers do not change the sensor's configuration.
If it needs to be changed, send commands to the sensor over its UART, for example using **CUSTOM COMMAND** in Benewake's _TF02-Pro GUI_ (Windows only), which you can get from [Benewake's TF02-Pro downloads](https://en.benewake.com/DataDownload/index_pid_20_lcid_74.html).
You will need a 3.3V TTL-USB adapter to connect the sensor to the computer.
After changing a setting, send `5A 04 11 6F` to save it, or it will not take effect.

- **I2C:** The sensor is supplied in UART mode, and must be switched to I2C mode before you connect it to an I2C port.
  Send `5A 05 0A 01 6A`, then save.
- **Serial:** The sensor must use its factory settings: UART mode, 115200 baud, and the `Standard 9 bytes (cm)` output format.
  If it was set to millimetre output, distances read 10 times too large and targets beyond 4.5m are dropped.
  Send `5A 05 05 01 65` to set it back to centimetres, then save.
  If it was switched to I2C mode, send `5A 05 0A 00 69` over I2C to return it to UART mode, then save.

To restore all factory settings, send `5A 04 10 6E`.
For more information see section 4.2 of the [user manual](#further_information).

## Hardware Setup {#hardware_setup}

### Mounting {#mounting}

Mount the sensor facing down: PX4 assumes a downward-facing sensor, and the orientation cannot be configured.
Mount it with the lens more than 10cm above the ground when landed, as closer readings are reported as invalid.

Remove the protective film from the lens before use, and do not cover the front of the sensor.
Avoid metal around the lens barrel, as it can reduce accuracy at long range.
Readings over reflective or transparent surfaces, such as water, glass and mirrors, can be wrong.

### Pinouts {#pinouts}

The sensor has an 80cm cable ending in a JST 1.25mm 4-pin connector (Molex 51021-0400).
This is not the JST-GH connector used by flight controllers that follow the [Pixhawk Connector Standard](https://github.com/pixhawk/Pixhawk-Standards/blob/master/DS-009%20Pixhawk%20Connector%20Standard.pdf), so you will need an adapter cable to connect to those ports.

| Wire colour | UART signal         | I2C signal  |
| ----------- | ------------------- | ----------- |
| Red         | VCC (5–12V)         | VCC (5–12V) |
| White       | RX (receive, 3.3V)  | SDA (3.3V)  |
| Green       | TX (transmit, 3.3V) | SCL (3.3V)  |
| Black       | GND                 | GND         |

### Wiring {#wiring}

The sensor needs a 5–12V supply that can provide 200mA (300mA peak).
Check that the flight controller port can supply this, or use a separate supply that shares a ground with the flight controller.
The sensor has no over-voltage or reverse-polarity protection.

#### I2C {#wiring_i2c}

Connect the sensor to an external `I2C` port on the flight controller.
The sensor must first be [switched to I2C mode](#sensor_configuration).

| TF02-Pro wire | Connect to                |
| ------------- | ------------------------- |
| Red (VCC)     | 5–12V supply              |
| White (SDA)   | Flight controller I2C SDA |
| Green (SCL)   | Flight controller I2C SCL |
| Black (GND)   | Flight controller GND     |

PX4 expects the sensor at its default I2C address, `0x10`.
This is also the default address of the BMM150 magnetometer, so do not connect both to the same bus.

#### Serial {#wiring_serial}

<Badge type="tip" text="main (PX4 v2.0)" />

The TF02-Pro can be connected to any unused serial port (UART), such as `TELEM2`, `TELEM3` or `GPS2`.

| TF02-Pro wire | Connect to                           |
| ------------- | ------------------------------------ |
| Red (VCC)     | 5–12V supply                         |
| White (RX)    | Flight controller UART TX (optional) |
| Green (TX)    | Flight controller UART RX            |
| Black (GND)   | Flight controller GND                |

The driver only reads from the sensor, so the sensor's RX wire does not need to be connected.

## Firmware Support {#firmware_support}

The rangefinder is supported by a different driver for each connection, as described below.
Both are in the common set of rangefinder drivers, which is built into firmware by the [board configuration](../hardware/porting_guide_config.md) key `CONFIG_COMMON_DISTANCE_SENSOR=y`.
Each can also be built on its own, using its own key.

Most boards set `CONFIG_COMMON_DISTANCE_SENSOR`, so the drivers are present in most firmware.
To check your board, look for the keys in its configuration file, `boards/<vendor>/<board>/default.px4board`, or check whether the driver's parameter (see [PX4 Configuration](#px4_configuration)) is listed in _QGroundControl_ (parameters are only shown for drivers that are in the firmware).

If the driver is missing, add the common key or the driver's own key to the board's `default.px4board` file, or enable it in [`boardconfig`](../hardware/porting_guide_config.md#px4-menuconfig-setup) under **Drivers > Distance sensors**, and then [build and upload the firmware](../dev_setup/building_px4.md).

The drivers do not start until they are enabled using the parameters in [PX4 Configuration](#px4_configuration).

### I2C {#firmware_support_i2c}

The driver is [tf02pro](../modules/modules_driver_distance_sensor.md#tf02pro).
Its own key is `CONFIG_DRIVERS_DISTANCE_SENSOR_TF02PRO=y`.

### Serial {#firmware_support_serial}

<Badge type="tip" text="main (PX4 v2.0)" />

The driver is [tf02pro_serial](../modules/modules_driver_distance_sensor.md#tf02pro-serial).
Its own key is `CONFIG_DRIVERS_DISTANCE_SENSOR_TF02PRO_SERIAL=y`.

## PX4 Configuration {#px4_configuration}

Set the parameter for your connection, as described below.
If the parameter is not available in _QGroundControl_ then the driver is not in the firmware: see [Firmware Support](#firmware_support).

The configuration that is common to all rangefinders, such as the sensor position offsets used by the estimator, is covered in [Rangefinders > Configuration/Setup](../sensor/rangefinders.md#configuration).

### I2C {#px4_configuration_i2c}

Set [SENS_EN_TF02PRO](../advanced_config/parameter_reference.md#SENS_EN_TF02PRO) to `1` and reboot.

### Serial {#px4_configuration_serial}

<Badge type="tip" text="main (PX4 v2.0)" />

[Configure the serial port](../peripherals/serial_configuration.md) on which the rangefinder will run using [SENS_TF02PRO_CFG](../advanced_config/parameter_reference.md#SENS_TF02PRO_CFG), and then reboot.
There is no need to set the baud rate for the port, as this is configured by the driver.
If the port is already used by another function, see [Deconflicting Ports](../peripherals/serial_configuration.md#deconflicting-ports) in _Serial Port Configuration_.

## Testing {#testing}

You can check that the driver is running, and see its error counters, using the [_QGroundControl_ MAVLink Console](../debug/mavlink_shell.md#qgroundcontrol-mavlink-console):

```sh
tf02pro status          # I2C
tf02pro_serial status   # serial
```

You can observe the published measurements with:

```sh
listener distance_sensor
```

The sensor type is reported as laser, with minimum and maximum distances of 0.1m and 35m.

For more information see [Rangefinders > Testing](../sensor/rangefinders.md#testing).

## Developer Information {#developer_information}

Both drivers publish the [distance_sensor](../msg_docs/DistanceSensor.md) topic.

Both drop readings with a signal strength below 60, and the 45m value that the sensor reports when it has no target.
The `tf02pro_serial` driver also drops saturated readings.
If no frame with a correct checksum arrives for 300ms (for example when the sensor loses power), it reopens the serial port and continues when data returns.

## Further Information {#further_information}

- [Modules Reference: Distance Sensor (Driver): tf02pro](../modules/modules_driver_distance_sensor.md#tf02pro)
- [Modules Reference: Distance Sensor (Driver): tf02pro_serial](../modules/modules_driver_distance_sensor.md#tf02pro-serial)
- [TF02-Pro Datasheet](https://en.benewake.com/uploadfiles/2025/04/20250430175448637.pdf) (Benewake)
- [TF02-Pro User Manual](https://en.benewake.com/uploadfiles/2025/04/20250430175509935.pdf) (Benewake)
