# Embedded Drone Telemetry & Black-Box Monitoring System

**Authors:** David Márquez & David Suárez
**Course:** Embedded Platforms and Communications for IoT (EPC4IoT)  
**Project:** Embedded Subsystem for Drone Tracking and Telemetry  
**Target board:** STM32WL55JC Nucleo (`nucleo_wl55jc`)  
**RTOS:** Zephyr

## 1. Project Overview

This project implements an embedded monitoring and telemetry subsystem for a drone. It runs on an STM32WL55JC microcontroller using Zephyr RTOS and collects data from several sensors:

- **MPU6050 IMU:** 3-axis acceleration and angular velocity over I2C.
- **PA6H GPS receiver:** NMEA data over UART.
- **Si7021:** temperature and relative humidity over I2C.
- **LDR:** ambient-light measurement through the ADC.

The firmware processes sensor measurements, estimates motion and attitude, detects selected IMU events, classifies the tracker state, and publishes telemetry through a serial interface.

The system is a monitoring subsystem: **it does not control the drone's motors or flight actuators**.

### Main capabilities

- Sensor acquisition and processing.
- Tracker-state classification: `IDLE`, `FLYING`, and `PROBLEM`.
- Operating modes: `TEST`, `NORMAL`, `SIMU`, and `ADVANCED`.
- IMU event detection, including motion, free fall, and impact.
- Periodic telemetry and statistics output.
- RGB LED status indication.
- Zephyr-based concurrent execution and synchronization.

## 2. Hardware Platform

The firmware targets the **NUCLEO-WL55JC** development board based on the STM32WL55JC.

### 2.1 Sensors and interfaces

| Component | Purpose | Interface | Configuration |
|---|---|---|---|
| MPU6050 | Acceleration and angular velocity | I2C1 | Address `0x68`; Data Ready interrupt on PA6 |
| Si7021 | Temperature and relative humidity | I2C1 | Address `0x40` |
| PA6H GPS | Geographic position | USART1 | 9600 baud; NMEA input |
| LDR | Ambient light | ADC1 | Channel 5, 12-bit conversion |
| User button | Operating-mode selection | GPIO | Devicetree alias `sw0` |

### 2.2 Pin mapping

The following mapping corresponds to the project overlay and board configuration.

| Function | MCU pin | Board/header connection | Notes |
|---|---|---|---|
| I2C1 SCL | PA9 | D9 | Shared by MPU6050 and Si7021 |
| I2C1 SDA | PA10 | A2 | Shared by MPU6050 and Si7021 |
| MPU6050 INT | PA6 | D12 | Data Ready signal |
| GPS USART1 RX | PB7 | D0 | Connected to GPS TX |
| GPS USART1 TX | PB6 | D1 | Connected to GPS RX; receive-only operation does not require this wire |
| LDR ADC input | PB1 | A0 | ADC1 channel 5 |
| LDR power control | PB2 | A1 | GPIO-controlled divider supply |
| RGB red | PB3 | D3 | Active-low GPIO |
| RGB green | PC2 | D8 | Active-low GPIO |
| RGB blue | PA4 | D10 | Active-low GPIO |
| User button (`sw0`) | PA0 | On-board user button | Resolved through the board Devicetree |

The authoritative pin configuration is defined in `boards/nucleo_wl55jc.overlay` together with the board's base Devicetree.

### 2.3 Hardware configuration

- I2C1 is configured for standard-mode operation at **100 kHz**.
- The GPS UART is configured for **9600 baud**.
- The LDR uses a **12-bit ADC** conversion.
- The MPU6050 uses its Data Ready interrupt to signal sample availability.

## 3. Software Architecture

The firmware is divided into modules with separate responsibilities:

| Module | Responsibility |
|---|---|
| `app/` | Application events and operating-mode state machine |
| `input/` | Button input handling |
| `sensors/` | Sensor services and low-level acquisition |
| `sensors/imu/` | MPU6050 driver, interrupt handling, calibration, processing, recovery, and event detection |
| `processing/` | Tracker-state logic, attitude, motion, and statistics |
| `telemetry/` | Shared telemetry data, report formatting, and SIMU frame generation |
| `output/` | LED handling and serial output |
| `main.c` | System initialization and main application loop |

### 3.1 Data flow

```mermaid
flowchart TD
    IMU["MPU6050"] --> IMUT["IMU acquisition thread"]
    GPS["PA6H GPS"] --> GPST["GPS thread"]
    LDR["LDR / ADC"] --> MAIN["Main thread"]
    ENV["Si7021 / I2C"] --> MAIN
    BTN["User button / GPIO"] --> MAIN

    IMUT --> IMP["IMU processing"]
    IMP --> EVENTS["IMU event detection"]
    IMP --> TRACK["Tracker-state processing"]

    GPST --> SHARED["Shared telemetry data"]
    MAIN --> SHARED
    IMP --> SHARED

    SHARED --> OUT["Output thread"]
    OUT --> UART["Serial telemetry output"]

    MAIN --> MODE["Operating-mode FSM"]
    MODE --> LED["RGB LED"]
```

The sensor services acquire data, processing modules interpret it, and the telemetry layer exposes a shared snapshot to the output subsystem.

### 3.2 Execution contexts

The application uses four principal application threads:

| Context | Main responsibility |
|---|---|
| Main thread | Initialization, periodic LDR and Si7021 acquisition, and mode FSM processing |
| IMU thread | MPU6050 initialization, calibration, and sample acquisition/processing |
| GPS thread | Receiving and parsing GPS NMEA data |
| Output thread | Periodic reports, SIMU frames, and statistics output |

Interrupt handlers and timer callbacks are execution contexts, but they are **not additional application threads**.

### 3.3 Synchronization

The implementation uses Zephyr synchronization primitives where shared data or asynchronous events require coordination. These include message queues, semaphores, mutexes, atomic variables, timers, and GPIO/UART interrupt callbacks.

Examples include:

- A semaphore to wake the IMU thread when Data Ready is signalled.
- A message queue for GPS lines.
- An event queue for application input events.
- Mutex protection for shared telemetry and tracker/statistics data.
- A timer/semaphore mechanism to wake the output thread periodically.

## 4. Tracker State Machine

The tracker state represents the assessed operational condition of the monitored platform. It is distinct from the operating mode (`TEST`, `NORMAL`, `SIMU`, or `ADVANCED`).

| State | Meaning |
|---|---|
| `IDLE` | Motion is below the configured movement thresholds |
| `FLYING` | Sustained movement is detected |
| `PROBLEM` | A configured critical condition has been detected |

### 4.1 Main transition conditions

- `IDLE` to `FLYING`: angular velocity or acceleration deviation exceeds its movement threshold for the configured confirmation interval.
- `FLYING` to `IDLE`: low angular velocity and low acceleration deviation persist for the idle confirmation interval.
- Any state to `PROBLEM`: an IMU error, a sustained critical angular velocity, or an impact in `ADVANCED` mode.
- Recovery from `PROBLEM`: healthy IMU samples must be observed for the configured recovery interval; normal state evaluation then resumes.

An impact event is detected by the IMU event detector, but it only causes a tracker transition to `PROBLEM` in `ADVANCED` mode. Free-fall detection is available as an IMU event and does not directly cause a `PROBLEM` transition.

## 5. Operating Modes

The application supports four operating modes:

| Mode | Purpose | Output behaviour |
|---|---|---|
| `TEST` | Sensor/system test and diagnostic observation | Human-readable diagnostic report |
| `NORMAL` | Standard tracker monitoring | Periodic telemetry report and statistics |
| `SIMU` | Machine-readable simulator interface | Fixed-format `$SIMU1` frames at 10 Hz |
| `ADVANCED` | Extended monitoring and event statistics | Periodic report including advanced event counters |

The operating-mode state machine is separate from the tracker-state machine. The mode determines the output and mode-specific behaviour; the tracker state describes the monitored system condition.

## 6. IMU Processing and Event Detection

The MPU6050 provides three-axis acceleration and angular velocity samples. The firmware:

1. Reads the sensor output registers over I2C.
2. Converts raw signed 16-bit measurements into physical units.
3. Performs startup gyro calibration.
4. Applies gyro offset correction.
5. Calculates acceleration and angular-velocity magnitudes.
6. Processes attitude and motion estimates.
7. Evaluates IMU events and updates tracker/telemetry data.

### 6.1 MPU6050 configuration

The current driver configuration includes:

| Register | Configured value | Meaning |
|---|---:|---|
| `WHO_AM_I` (`0x75`) | Expected `0x68` | Device identity check |
| `PWR_MGMT_1` (`0x6B`) | `0x00` | Wake-up |
| `SMPLRT_DIV` (`0x19`) | `19` | 50 Hz sample rate with the configured filter |
| `CONFIG` (`0x1A`) | `0x03` | Digital low-pass filter configuration |
| `GYRO_CONFIG` (`0x1B`) | `0x00` | ±250 °/s |
| `ACCEL_CONFIG` (`0x1C`) | `0x10` | ±8 g |
| `INT_ENABLE` (`0x38`) | `0x01` | Data Ready interrupt |

The driver reads the contiguous sensor output block beginning at `ACCEL_XOUT_H` (`0x3B`).

### 6.2 Detected IMU events

| Event | Detection condition | Additional timing |
|---|---|---|
| `FREE_FALL` | Acceleration magnitude below `0.20 g` | Must persist for 100 ms |
| `MOTION` | Acceleration-magnitude deviation above `0.30 g` or gyro magnitude above `25 °/s` | Must persist for 500 ms |
| `IMPACT` | Acceleration magnitude above `3.50 g` | Immediate event, with rearm and cooldown logic |

The detector uses sample timestamps. If the interval between consecutive samples exceeds its configured maximum, persistence timing is reset rather than treating the missing interval as continuous detection.

## 7. GPS and Telemetry

The PA6H GPS receiver sends NMEA data to the MCU through USART1. The current parser processes **GGA sentences** to obtain GPS fix and position-related information.

The firmware shares sensor and processing results through the telemetry data module. Output formatting depends on the active operating mode.

### 7.1 SIMU protocol

In `SIMU` mode, the firmware emits fixed-format `$SIMU1` ASCII frames at **10 Hz**. Frames contain a sequence number, timestamp, available GPS and inertial data, environmental measurements, tracker state, and status flags.

The frame includes an XOR checksum. The SIMU output is written through the UART polling interface to preserve the required frame formatting.

### 7.2 Other output modes

`TEST`, `NORMAL`, and `ADVANCED` use human-readable reports. `NORMAL` includes the standard monitoring information and statistics; `ADVANCED` additionally exposes event-related counters.

## 8. Build and Flash

### 8.1 Requirements

- Zephyr development environment installed and configured.
- Zephyr SDK/toolchain supported by the project.
- CMake and Ninja.
- West (`west`).
- STM32 Nucleo board support for `nucleo_wl55jc`.
- A supported flashing/debugging connection, such as the on-board ST-LINK.

### 8.2 Build

From the project root, build for the target board using the project configuration:

```sh
west build -b nucleo_wl55jc -d build -- -DCONF_FILE=confs/prj_nucleo_wl55jc.conf
```

If the build directory already contains a configuration for a different board or configuration, perform a pristine build:

```sh
west build -p always -b nucleo_wl55jc -d build -- -DCONF_FILE=confs/prj_nucleo_wl55jc.conf
```

### 8.3 Flash

```sh
west flash -d build
```

Connect to the board's serial console using the configured console UART settings. The SIMU protocol uses 115200 baud on the console output.

## 9. Project Structure

```text
.
├── boards/
│   └── nucleo_wl55jc.overlay
├── confs/
│   └── prj_nucleo_wl55jc.conf
├── docs/
├── src/
│   ├── app/
│   ├── input/
│   ├── output/
│   ├── processing/
│   ├── sensors/
│   │   └── imu/
│   ├── telemetry/
│   └── main.c
├── tests/
├── tools/
├── CMakeLists.txt
└── README.md
```

## 10. Known Limitations

- **GPS parsing:** the NMEA parser currently supports GGA sentences only.
- **Local velocity and position:** these are estimated through IMU integration and therefore accumulate drift over time.
- **Yaw reference:** there is no magnetometer or barometer available to provide an additional absolute heading reference or altitude measurement.
- **IMU failure handling:** an IMU failure immediately sets the tracker state to `PROBLEM`; recovery requires 3 seconds of healthy samples.
- **Power measurement:** the project does not measure its actual power consumption. The GPS keeps a power-management lock active.

## 11. Further Documentation

Additional project documentation, validation notes, and development tools are available in the repository under `docs/` and `tools/`.

For implementation details, consult the source modules under `src/`, the board overlay under `boards/`, and the Zephyr configuration under `confs/`.
