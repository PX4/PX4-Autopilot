# SIH IMU Noise and Bias

[SIH](../sim_sih/index.md) adds white noise and a slowly drifting bias to every simulated accelerometer and gyroscope.
Both are set with parameters and are independent of the simulation loop rate: the same settings give the same noise in lockstep and real-time mode, and at any `IMU_GYRO_RATEMAX`.

This page describes the noise model and how to derive the parameter values from an IMU datasheet.

:::info
The noise model is part of the build when the board option `CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL` is enabled, which is the default for POSIX builds: [SIH as SITL](../sim_sih/index.md#sih-as-sitl-no-fc) and Linux-based boards.
For [SIH on NuttX flight controller hardware](../sim_sih/hardware.md), add `CONFIG_SIMULATOR_SIH_IMU_ERROR_MODEL=y` to the board configuration (`.px4board` file).
Without the option, the parameters on this page do not exist and every IMU sample gets a fixed white noise of 0.1 m/s² (accelerometer) and 0.01 rad/s (gyroscope), whose effect changes with the simulation rate.
:::

## Noise Model

Each axis of each sensor is simulated independently as:

```txt
measurement = true value + bias + white noise
```

where the true value is the specific force (accelerometer) or the angular rate including the Earth rotation (gyroscope).
With several simulated IMUs ([SIH_IMU_COUNT](../advanced_config/parameter_reference.md#SIH_IMU_COUNT)), each IMU has its own independent noise and bias, configured by its own parameters.

### White Noise

The white noise is set as a noise density `N`.
Each sample is drawn from a zero-mean Gaussian distribution with standard deviation:

```txt
sigma_sample = N / sqrt(dt)
```

where `dt` is the time since the previous sample.
The power spectral density of the noise is therefore `N²` at any loop rate: at a higher rate each sample is noisier, but the noise averaged over a given time is the same.

### Drifting Bias

The bias is a first-order Gauss-Markov process with steady-state standard deviation `sigma_b` and correlation time `tau`.
It is propagated with the exact discrete-time solution of the continuous process:

```txt
phi = exp(-dt / tau)
b[k] = phi * b[k-1] + sigma_b * sqrt(1 - phi²) * w[k]
```

where `w[k]` is a zero-mean, unit-variance Gaussian sample.
Because the step is exact for any `dt`, the bias keeps the standard deviation `sigma_b` and the autocorrelation `exp(-|Δt| / tau)` at any loop rate, also with irregular time steps.

The bias is drawn from its steady-state distribution when the simulation starts, so it also acts as a turn-on bias.
The random number generator has a fixed seed, so runs are repeatable.

## Параметри

Each simulated IMU has its own six parameters, numbered from 0 like the `sensor_accel` and `sensor_gyro` instances.
The table lists the parameters of IMU 0: for IMU 1 and IMU 2 replace the `0` with `1` or `2` (e.g. `SIH_GYR1_NOISE`).
Only the parameters of the IMUs enabled with `SIH_IMU_COUNT` are used.

| Parameter                           | Unit      | Default | Опис                                                                                       |
| ----------------------------------- | --------- | ------- | ------------------------------------------------------------------------------------------ |
| [SIH\_ACC0\_NOISE][SIH_ACC0_NOISE]  | m/s²/√Hz  | 0.007   | Accelerometer white noise density. Установіть значення 0 для відключення.                  |
| [SIH\_ACC0\_B\_STD][SIH_ACC0_B_STD] | m/s²      | 0.03    | Accelerometer bias steady-state standard deviation. Установіть значення 0 для відключення. |
| [SIH\_ACC0\_B\_TAU][SIH_ACC0_B_TAU] | s         | 300     | Accelerometer bias correlation time.                                                       |
| [SIH\_GYR0\_NOISE][SIH_GYR0_NOISE]  | rad/s/√Hz | 0.0007  | Gyroscope white noise density. Установіть значення 0 для відключення.                      |
| [SIH\_GYR0\_B\_STD][SIH_GYR0_B_STD] | rad/s     | 0.003   | Gyroscope bias steady-state standard deviation. Установіть значення 0 для відключення.     |
| [SIH\_GYR0\_B\_TAU][SIH_GYR0_B_TAU] | s         | 1000    | Gyroscope bias correlation time.                                                           |

[SIH_ACC0_NOISE]: ../advanced_config/parameter_reference.md#SIH_ACC0_NOISE
[SIH_ACC0_B_STD]: ../advanced_config/parameter_reference.md#SIH_ACC0_B_STD
[SIH_ACC0_B_TAU]: ../advanced_config/parameter_reference.md#SIH_ACC0_B_TAU
[SIH_GYR0_NOISE]: ../advanced_config/parameter_reference.md#SIH_GYR0_NOISE
[SIH_GYR0_B_STD]: ../advanced_config/parameter_reference.md#SIH_GYR0_B_STD
[SIH_GYR0_B_TAU]: ../advanced_config/parameter_reference.md#SIH_GYR0_B_TAU

The parameters can be changed at runtime.
When a bias standard deviation changes, the current bias is rescaled to the new value.

With the default noise densities, the noise of a sample at 200 Hz is about 0.1 m/s² and 0.01 rad/s, the same as the fixed noise used without the noise model.

:::warning
With both the noise and the bias of a sensor set to 0, its output is constant while the vehicle is at rest.
The sensor validation of the `sensors` module then reports the sensor as stale and failed.
Keep a small noise or bias on each sensor, for example `SIH_ACC0_NOISE` = 0.0001.
:::

## Deriving Values from a Datasheet

### White Noise Density

Use the noise density (or the angle and velocity random walk) of the datasheet, converted to SI units:

| Datasheet quantity                    | Conversion to SIH units  |
| ------------------------------------- | ------------------------ |
| Gyroscope noise density in °/s/√Hz    | × π/180 → rad/s/√Hz      |
| Angle random walk in °/√h             | × π/180 / 60 → rad/s/√Hz |
| Accelerometer noise density in µg/√Hz | × 9.80665e-6 → m/s²/√Hz  |
| Velocity random walk in m/s/√h        | ÷ 60 → m/s²/√Hz          |

For example, a gyroscope noise density of 0.014 °/s/√Hz gives `SIH_GYR0_NOISE` = 0.014 × π/180 ≈ 0.00024 rad/s/√Hz, and an accelerometer noise density of 175 µg/√Hz gives `SIH_ACC0_NOISE` ≈ 0.0017 m/s²/√Hz.

If the datasheet gives an RMS noise over a bandwidth `BW` instead, the density is approximately `RMS / sqrt(BW)`.

### Bias from an Allan Deviation Plot

The Allan deviation of a first-order Gauss-Markov process has a single peak of about `0.62 × sigma_b` at an averaging time of about `1.89 × tau`.
Match it to the flat bottom of the Allan deviation curve of the datasheet:

```txt
tau     ≈ T_min / 1.89
sigma_b ≈ sigma_A_min / 0.62
```

where `T_min` is the averaging time at the minimum of the curve and `sigma_A_min` is the Allan deviation there.

### Bias from a Bias Instability Value

Datasheets often give only a "bias instability" (or "in-run bias stability") `B`, for example 0.1 °/h.
It is the minimum of the Allan deviation curve, usually reported with the IEEE convention where the curve minimum is `0.664 × B`.
That gives `sigma_b ≈ 0.664 × B / 0.62 ≈ B`, converted with °/h × π/180 / 3600 → rad/s.

The value alone does not determine `tau`, which has to come from the averaging time at the minimum of the curve.
Without a plot, use a typical value: for MEMS IMUs the minimum is usually at an averaging time between 10 s and 1000 s, so `tau` is between about 5 s and 500 s.

Bias instability is very small for most IMUs (0.1 °/h is about 5e-7 rad/s) and has no visible effect on the estimator.

### Bias from a Bias Random Walk Value

Some tools, such as Kalibr and the Gazebo Classic IMU plugin, set the bias as a random walk density `sigma_rw` (rad/s²/√Hz or m/s³/√Hz) together with a correlation time.
The equivalent steady-state standard deviation is:

```txt
sigma_b = sigma_rw × sqrt(tau / 2)
```

### Temperature Drift

For consumer MEMS IMUs, the bias the estimator has to follow in flight comes mostly from temperature changes and from the residual turn-on offset, not from bias instability.
To simulate it:

- `sigma_b` ≈ bias temperature coefficient × expected temperature change.
  For example, 0.005 °/s/°C over 10 °C gives 0.05 °/s ≈ 0.001 rad/s.
- `tau` ≈ thermal time constant of the flight controller, typically a few minutes to tens of minutes.

The default values model this drift for an uncalibrated MEMS IMU.

## Checking the Tuning

Record a log with the vehicle disarmed on the ground, then:

- Compute the power spectral density of `sensor_accel` and `sensor_gyro`.
  It should be flat at about `N²`, at any loop rate.
- Compare the bias estimated by EKF2 in `estimator_sensor_bias` with the simulated bias.
  It should converge to values of the order of `sigma_b`.

Keep the EKF2 bias settings consistent with the simulated values:
the bias limits [EKF2_ABL_LIM](../advanced_config/parameter_reference.md#EKF2_ABL_LIM) and [EKF2_GYR_B_LIM](../advanced_config/parameter_reference.md#EKF2_GYR_B_LIM) must be well above `sigma_b`,
and the bias process noise [EKF2_ACC_B_NOISE](../advanced_config/parameter_reference.md#EKF2_ACC_B_NOISE) and [EKF2_GYR_B_NOISE](../advanced_config/parameter_reference.md#EKF2_GYR_B_NOISE) sets how fast the estimate follows the drift.

## Comparison with Gazebo

Gazebo IMU sensors (SDF `<noise type="gaussian">`) set `stddev` as the standard deviation of each sample, so the noise changes with the sensor update rate.
SIH uses a noise density instead.
To reproduce a Gazebo model in SIH, divide its `stddev` by `sqrt(update_rate)`: for example, 0.0008727 rad/s at 250 Hz is a density of 0.0008727 / √250 ≈ 5.5e-5 rad/s/√Hz.
