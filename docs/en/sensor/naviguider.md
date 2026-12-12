# NaviGuider
NaviGuider is PNI Sensor’s compact Attitude and Heading Reference System (AHRS), combining continuous background calibration, magnetic anomaly rejection, and 9-axis sensor fusion in a single module for drone applications. It integrates PNI’s RM3100 magnetometer with a MEMS accelerometer and gyroscope, plus a dedicated sensor fusion coprocessor, to provide ultra low-power accurate heading, pitch, and roll through dynamic motion.

Manual compass calibration typically requires lifting and rotating the drone through multiple orientations—a time-consuming process that becomes especially difficult with large or heavy platforms. NaviGuider eliminates this dedicated calibration routine by continuously calibrating in the background as the platform moves. Its hard- and soft-iron auto-calibration compensates for magnetic distortions introduced by the host platform and adapts as those distortions change, reducing setup time and helping maintain heading accuracy throughout operation.

Complementing this continuous calibration, PNI’s 9-axis sensor fusion algorithms reject magnetic anomalies and combine magnetic, acceleration, and angular-rate measurements to maintain reliable orientation estimates during motion. Together, these capabilities address both platform-induced magnetic distortions and transient magnetic disturbances, providing a practical, integrated solution for drone attitude and heading sensing.

The embedded coprocessor runs a 15-state Kalman filter and calibration algorithms within the module, reducing the host processor’s computational workload and simplifying system integration. NaviGuider provides fused orientation outputs alongside magnetometer, accelerometer, and gyroscope data. UART and I²C versions are available.

![naviguider](../../assets/hardware/sensors/inertial/NaviGuider-I2C-module.png)

For PX4 developers, NaviGuider brings together:

- Continuous background calibration that removes the need for a dedicated manual compass calibration routine.
- Magnetic anomaly rejection to help preserve heading accuracy in challenging magnetic environments.
- Integrated 9-axis sensor fusion for accurate heading, pitch, and roll during dynamic motion.
- Onboard processing that reduces host workload and the need to develop separate orientation and calibration algorithms.

## PX4 Integration
The PNI Sensor NaviGuider driver simplifies integration with PX4 by connecting the module’s sensor and orientation outputs to the flight-control system. Available outputs include heading, pitch, roll, quaternions, and individual sensor measurements. Their use within PX4 depends on the driver implementation and estimator configuration.

## Where to Buy

NaviGuider is available directly from [PNI Sensor](https://www.pnisensor.com/product-second/) (US) or through their Global Sales Representatives.

[Purchase Naviguider - UART Version](https://www.pnisensor.com/naviguider-modules/)

For international orders, volume purchases, or the I²C version, contact sales@pnisensor.com.


## Hardware Setup

### Wiring
Connect any unused flight controller I2C interface. The NaviGuider `AVDD` and `DVDD2` is connected to I2C `VCC`. The NaviGuider `GND` is connected to I2C `GND`. The NaviGuider `SDAS` and `SCLS` is connected to I2C `SCL` and `SDA` respectively. `VCC`, `SCL`, `SDA`, and `GND` corresponds to pin 1, 2, 3, and 4 of the I2C2 connector on the Cube Orange/+ ADS-B Carrier Board. A breakout board is available from PNI Sensor.

### Mounting
The NaviGuider sensor can be mounted in any orientation, but was tested with the coordinate frame aligned with the Cube Orange.

## Firmware Configuration
The NaviGuider is configured to broadcast heading from the AHRS as an external vision heading input to the PX4 EKF, which is to be used in lieu of of the on-board magnetometer.

### PX4 Configuration
1. Disable magnetometers within PX4. In QGCS, set `CAL_MAGx_PRIO` to `disabled`, and `SYS_HAS_MAG` to 0.

2. Enable external vision (EV) fusion support. In QGCS, set `EKF2_EV_CTRL` to 8 (YAW)

3. Enable NaviGuider in the [kconfig board configuration](../hardware/porting_guide_config.md#px4-board-configuration-kconfig) by setting the kconfig variables: `CONFIG_DRIVERS_INS_NAVIGUIDER` and `CONFIG_NAVIGUIDER_AHRS`. If using kconfig, the parameter can be found in modules > ekf2 > external vision (EV) fusion support

4. Allow the NaviGuider driver to initialize by restarting PX4.

5. Restart PX4.

Once enabled, the module will be detected on boot.

## NaviGuider Configuration

Definitions for all commands and registers referenced in this section can be found in the respective [NaviGuider ICD](https://www.pnicorp.com/wp-content/uploads/NaviGuider-I2C-Users-Manual-V1.2.pdf).

Upon initialization, PX4 configures the NaviGuider unit to publish the quaternion from the AHRS as an external vision, which can be used for external heading in EKF2. Current implementation still uses the flight computer's accelerometer and gyroscope.

## Published Data

Upon initialization, the driver should print the following information to console (printed using `PX4_INFO`)

- Unit model number
- Unit hardware version
- Unit serial number
- Unit firmware number

## Hardware Specifications
- [Product Brief and Datasheet](https://www.pnisensor.com/naviguider-modules/)
