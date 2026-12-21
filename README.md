# Autonomous Rover on STM32 (FreeRTOS)

Firmware for a small autonomous rover. The rover moves on a grid, finds obstacles with ultrasonic sensors, builds a simple map and sends its position to a ground station with **MAVLink**.

Final-year project, made in a team of two with **Idir Bouindour**. Written in **C** with **STM32CubeIDE**, the **STM32 HAL** and **FreeRTOS**.

## Hardware

| Part | Role | Interface |
|---|---|---|
| STM32F103RB | Main microcontroller | |
| 3 × ultrasonic sensors (front, left, right) | Measure the distance to obstacles | GPIO trigger + timer **input capture** (TIM1) |
| LSM6DS IMU (accelerometer + gyroscope) | Measure the rotation of the rover | **I2C** (address `0x6A`) |
| HMC5883L compass | Measure the heading | **I2C** (address `0x1E`) |
| 2 × DC motors | Move and turn the rover | **PWM** (TIM2) |
| Ground station link | Send and receive MAVLink messages | **UART** (USART1) |

## How it works

The firmware is split into **FreeRTOS tasks**:

| Task | What it does |
|---|---|
| `visionTask` | Triggers the 3 ultrasonic sensors one after the other. The echo time is measured with timer input capture interrupts. |
| `motionTask` | State machine that drives the motors with PWM: go straight, turn to a target angle (using the gyroscope angle), stop. |
| `OrientationTask` | Reads the gyroscope every 10 ms and integrates the angular speed to get the rotation angle. |
| `CompassTask` | Reads the HMC5883L compass. The raw data is corrected with a hard-iron offset and a soft-iron matrix (calibration). |
| `obstacleHandler` | When an obstacle is closer than 20 cm, computes its position and marks it on the map. |
| `positionTask` | Packs the rover position and the obstacle positions into MAVLink messages and sends them over UART. |

The tasks share data with **queues** (positions, obstacles) and protect shared resources with **mutexes** (the map and the UART).

**Path planning:** the area is a 5 × 5 grid. The rover looks for the nearest cell that is not explored yet and uses the **A\*** algorithm (Manhattan distance) to find a path that avoids the known obstacles.

**MAVLink:** the rover sends `LOCAL_POSITION_NED` (its position) and `VISION_POSITION_ESTIMATE` (obstacle positions). It also reads incoming messages in the UART receive interrupt (`HEARTBEAT`, `COMMAND_INT`, `COMMAND_LONG`, `BATTERY_STATUS`, ...).

## Project structure

```
Core/Src/main.c        Application code: sensor drivers, tasks, A*, MAVLink
Core/Src/stm32f1xx_it.c   Interrupt handlers
Core/Inc/FreeRTOSConfig.h FreeRTOS settings
RTOS_mov_1.ioc         STM32CubeMX configuration (pins, timers, I2C, UART, FreeRTOS)
```

## Build

1. Open the folder in **STM32CubeIDE**.
2. Open `RTOS_mov_1.ioc` and click **Generate Code**. This adds the STM32 HAL drivers and FreeRTOS (they are not stored in this repository).
3. Next to this project folder, add:
   - `c_library_v2/`: the MAVLink C library, from [mavlink/c_library_v2](https://github.com/mavlink/c_library_v2)
   - `Lib_printf/`: a small helper that sends `printf` output to the UART (not included here)
4. Build and flash with an ST-Link.

## What I learned

- Splitting a robot program into FreeRTOS tasks, and sharing data safely with queues and mutexes
- Measuring a pulse width with timer input capture
- Reading I2C sensors and calibrating a magnetometer
- Writing a simple state machine to control DC motors with PWM
- Sending and parsing MAVLink messages over UART

## What I would improve

- Move the code out of `main.c` into separate files (one driver per sensor, one file per task)
- Finish the PID controller (`pid_compute()` is written, but not used yet in the motion code)
- Add unit tests for the A* and PID code, which do not need the hardware
