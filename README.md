# LADRC Drone Controller

## Overview

Examples 1-4 implements the steps described in the tutorial provided in the docs/ folder.

Example 5 implements a Linear Active Disturbance Rejection Controller (LADRC) for the three rotational axes of a drone:

- Roll
- Pitch
- Yaw

Each axis has an independent controller that estimates angular velocity and external disturbances using an Extended State Observer (ESO).

The goal is to replace the existing PID rate controllers with LADRC while keeping the rest of the flight-control system unchanged.

## Requirements

- Arduino-compatible microcontroller
- IMU with gyroscope measurements
- Existing receiver and flight-control system
- Existing motor mixer and ESC interface

Required libraries:

```cpp
#include <Arduino.h>
#include <math.h>
```

No additional external libraries are required.

## Integration

### 1. Add the LADRC code

Copy the following components into your existing flight-controller project:

- `LADRC` structure
- `resetLADRC()` function
- `calculateLADRC()` function
- Roll, pitch, and yaw controller instances

### 2. Connect IMU measurements

Replace the simulated angular rates with real gyroscope measurements.

Example:

```cpp
float rollRate = imu.gyroX;
float pitchRate = imu.gyroY;
float yawRate = imu.gyroZ;
```

Adjust the variable names to match your IMU implementation.

Make sure measurements and setpoints use the same units.

### 3. Connect receiver setpoints

Replace the test setpoints with the desired angular rates from your existing flight-control system.

Example:

```cpp
float rollSetpoint = desiredRollRate;
float pitchSetpoint = desiredPitchRate;
float yawSetpoint = desiredYawRate;
```

### 4. Update the controllers

Call the three controllers inside your existing flight-control loop:

```cpp
float rollOutput = calculateLADRC(
    rollController, rollSetpoint,
    rollRate, previousRollInput, dt
);

float pitchOutput = calculateLADRC(
    pitchController, pitchSetpoint,
    pitchRate, previousPitchInput, dt
);

float yawOutput = calculateLADRC(
    yawController, yawSetpoint,
    yawRate, previousYawInput, dt
);
```

The outputs are then passed to your existing motor mixer.

### 5. Remove simulation code

The original code includes a simulated drone plant for testing.

Remove the following when integrating with real hardware:

- Simulated angular rates
- Simulated disturbances
- `updateSimulationPlant()`
- Test setpoint generation

Use real IMU measurements and actual controller inputs instead.

## Configuration

The initial controller parameters are:

| Parameter | Roll | Pitch | Yaw |
|---|---:|---:|---:|
| Controller bandwidth (wc) | 5.0 | 5.0 | 3.0 |
| Observer bandwidth (wo) | 15.0 | 15.0 | 10.0 |
| Control effectiveness (b0) | 1.0 | 1.0 | 1.0 |

Other configuration values:

```cpp
#define CONTROL_DT 0.004f
#define OUTPUT_LIMIT 400.0f
```

The nominal control frequency is 250 Hz.

These values are initial simulation parameters and must be validated and tuned for the actual drone.

## Telemetry

The original implementation provides serial telemetry at 115200 baud.

The output contains:

- Axis
- Desired angular rate
- Measured angular rate
- Estimated angular rate
- Estimated disturbance
- Controller output

This information can be used to monitor controller performance.

## Important Notes

Before using LADRC on a real drone:

- Verify gyro axis directions and units.
- Validate the `b0` control effectiveness parameter.
- Check controller output scaling.
- Account for motor mixer saturation.
- Feed the observer the actual applied control input.
- Verify timing and controller stability.
- Preserve existing failsafe and emergency-stop systems.

Test the controller in simulation and with propulsion safely disabled before attempting flight.

## Summary

This LADRC implementation provides an alternative to conventional PID rate control for roll, pitch, and yaw.

It is designed to integrate into an existing drone project by replacing the inner rate-control calculations while keeping the existing IMU, receiver, attitude controller, motor mixer, and ESC systems.
