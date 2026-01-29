# IMU-Based Fall Detection Device for Elderly Support (STM32)

[![Fall detection demo](https://img.youtube.com/vi/arZBYArGw9g/0.jpg)](https://www.youtube.com/watch?v=arZBYArGw9g)

## Task

**Fall Detection for Elderly Support**  
The STM32 student platform is programmed to operate as a **wearable fall detection device**, capable of detecting whether a person has fallen and signaling the event.

---

## Overview

This project implements a **low-power fall detection system** based on an **STM32L476 microcontroller** interfaced with an **LSM6 IMU** over **SPI**.  
The system is designed to alternate between two distinct operating modes:

- **NORMAL (High-performance) mode**:  
  Active sensing and processing with high temporal resolution.
- **LOW-power mode**:  
  Event-driven operation where the IMU autonomously monitors motion and wakes the MCU only when necessary.

This dual-mode strategy significantly reduces energy consumption while maintaining reliable fall detection performance.

---

## System Description

### Hardware Platform

- **Microcontroller**
  - STM32L476
  - HCLK = 80 MHz
  - ARM Cortex-M4

- **Sensor**
  - LSM6 IMU (accelerometer + gyroscope)
  - SPI interface

- **Peripherals**
  - IMU interrupt line (INT1)
  - LED and UART for event signaling and debugging

---

## Operating Modes

The application alternates between a **HIGH (NORMAL)** phase and a **LOW (LOW-POWER)** phase.

---

## NORMAL Mode (High-Performance / MCU Active)

In NORMAL mode, the MCU actively reads sensor data and performs signal processing.

### Sensor Configuration

- Accelerometer + gyroscope enabled
- Sampling frequency: **30 Hz**
- IMU current consumption: **0.6 mA** (datasheet value)

### Computation

For each sample, the MCU computes:

- Accelerometer L1 norm:
  \[
  \sum |a_i|
  \]
- Gyroscope L1 norm:
  \[
  \sum |g_i|
  \]

The computed amplitudes are compared against predefined thresholds to detect potential fall events.

### Performance Profiling

- Profiling tool: **Cortex-M4 DWT cycle counter**
- Measured processing cost:
  - **3550 cycles per sample**
  - **44.375 µs per sample** at 80 MHz

At an **effective sampling rate of 15 Hz**:
- MCU compute duty cycle ≈ **0.06%**
- MCU active current contribution ≈ **5.88 µA**
- Total current (MCU + IMU):
  - **≈ 0.606 mA**

This mode provides maximum flexibility and visibility for debugging, validation, and algorithm tuning.

---

## LOW-POWER Mode (Event-Driven / MCU Sleeping)

In LOW-power mode, the MCU is placed in sleep while motion monitoring is delegated to the IMU hardware.

### Sensor Configuration

- Accelerometer only (gyroscope disabled)
- Sampling frequency: **15 Hz**
- Embedded event detection enabled
- Interrupt routed to **INT1**

### Embedded IMU Processing

- The IMU internally computes the **L2 norm of acceleration**
- Threshold comparison is performed **inside the sensor hardware**
- Free-fall detection generates an interrupt

This computation is **hardware-immediate**, requiring **no CPU cycles**.

### Power Consumption

From the IMU datasheet:
- IMU current: **17 µA at 60 Hz**  
  (lower at 15 Hz)
- MCU in sleep mode: ≈ **1 µA**

Total system consumption:
- **< 18.1 µA**

### Energy Efficiency

Compared to NORMAL mode:
- Power consumption is reduced by **more than a factor of 30**
- MCU wakes up only:
  - Periodically (every 5 seconds), or
  - When a fall event is detected

---

## Mode Comparison Summary

| Mode        | MCU State | IMU Mode                  | Sampling | Current Consumption |
|-------------|----------|---------------------------|----------|---------------------|
| NORMAL      | Active   | Acc + Gyro                | 30 Hz    | ~0.606 mA           |
| LOW-POWER   | Sleeping | Acc only + embedded logic | 15 Hz    | <18.1 µA            |

---

## Detection Strategy

1. **LOW-power monitoring**
   - IMU autonomously detects free-fall
   - MCU remains asleep

2. **Wake-up event**
   - IMU interrupt wakes the MCU

3. **NORMAL mode confirmation**
   - Detailed sensor readout
   - L1 norm computation
   - Threshold validation

4. **Fall detection**
   - Event signaled via LED and UART

---

## Key Results

- Deterministic real-time execution
- Extremely low energy consumption in idle monitoring
- Efficient use of IMU embedded features
- Clear separation between performance and low-power phases

---

## Author

Mathieu Pardoux
