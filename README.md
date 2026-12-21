# Autonomous Rover on STM32 (FreeRTOS)

Firmware for a small autonomous rover. The rover moves on a grid, finds obstacles with ultrasonic sensors, builds a simple map and shares its position and the obstacles over Wi-Fi with **MAVLink**.

Final-year project, made in a team of two with **Idir Bouindour**. Written in **C**.

## 🎥 Video

[![Project presentation video](https://img.youtube.com/vi/UHLZPz7deHc/hqdefault.jpg)](https://youtu.be/UHLZPz7deHc)

[Watch the project presentation on YouTube](https://youtu.be/UHLZPz7deHc)

The rover has two boards:

| Folder | Board | Job | Tools |
|---|---|---|---|
| [`stm32-firmware/`](stm32-firmware) | STM32F103RB | Sensors, motors, map, path planning | STM32CubeIDE, STM32 HAL, FreeRTOS |
| [`esp32-bridge/`](esp32-bridge) | ESP32 | Wi-Fi link: UART ⇄ UDP bridge for MAVLink | ESP-IDF, FreeRTOS, lwIP sockets |

```
                 UART 115200                Wi-Fi / UDP port 16000
  STM32 rover  <-------------->  ESP32  <------------------------->  Ground station (MAVProxy)
  (sensors,       MAVLink                  MAVLink                   or the other rover's ESP32
   motors, map)
```

## Hardware

| Part | Role | Interface |
|---|---|---|
| STM32F103RB | Main microcontroller | |
| 3 × ultrasonic sensors (front, left, right) | Measure the distance to obstacles | GPIO trigger + timer **input capture** (TIM1) |
| LSM6DS IMU (accelerometer + gyroscope) | Measure the rotation of the rover | **I2C** (address `0x6A`) |
| HMC5883L compass | Measure the heading | **I2C** (address `0x1E`) |
| 2 × DC motors | Move and turn the rover | **PWM** (TIM2) |
| ESP32 | Wi-Fi link (see below) | **UART** (USART1) |

## STM32 firmware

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

## ESP32 Wi-Fi bridge

The STM32 has no Wi-Fi, so an ESP32 is connected to it by UART. The ESP32 joins a Wi-Fi network and moves MAVLink messages between the UART and **UDP sockets**.

| File | What it does |
|---|---|
| `main.c` | Starts Wi-Fi and UART, opens the UDP sockets, creates the FreeRTOS tasks |
| `network.c` | Wi-Fi station mode with an event handler (connect, reconnect, get IP) |
| `socket_def.c` | Creates the UDP sockets (ground station, other rover, own address, broadcast) |
| `uart_functions.c` | `uart_event_task`: reads UART events from a queue, rebuilds MAVLink messages byte by byte with `mavlink_parse_char()`, and sends them over UDP |
| `task_struct.c` | `send_heartBeat`: sends a MAVLink `HEARTBEAT` every second. `Receive`: reads UDP packets, decodes the MAVLink messages and sends positions and obstacles back to the STM32 by UART |

**Two rovers working together:** each ESP32 sends the rover messages to the ground station **and** to the other rover's ESP32. When an ESP32 receives a position (`LOCAL_POSITION_NED`) or an obstacle (`VISION_POSITION_ESTIMATE`) from the other rover, it sends it to its own STM32. So each rover knows where the other one is and which cells are blocked.

**Choosing where to send:** a custom MAVLink command (`COMMAND_LONG`, command `10010`) changes the target at run time: ground station, other rover, own address or broadcast.

**Status LEDs:** GPIO5 turns on when a message is sent, GPIO23 turns on when sending fails.

## Project structure

```
stm32-firmware/
  Core/Src/main.c           Application code: sensor drivers, tasks, A*, MAVLink
  Core/Src/stm32f1xx_it.c   Interrupt handlers
  Core/Inc/FreeRTOSConfig.h FreeRTOS settings
  RTOS_mov_1.ioc            STM32CubeMX configuration (pins, timers, I2C, UART, FreeRTOS)
esp32-bridge/
  main/                     ESP-IDF code of the Wi-Fi bridge
```

## Build

Both boards use the MAVLink C library. Clone it at the root of this repository:

```bash
git clone https://github.com/mavlink/c_library_v2
```

**STM32**

1. Open `stm32-firmware/` in **STM32CubeIDE**.
2. Open `RTOS_mov_1.ioc` and click **Generate Code**. This adds the STM32 HAL drivers and FreeRTOS (they are not stored in this repository).
3. Add `Lib_printf/` at the root of the repository: a small helper that sends `printf` output to the UART (not included here).
4. Build and flash with an ST-Link.

**ESP32**

1. Copy `esp32-bridge/main/wifi_secrets.example.h` to `wifi_secrets.h` and write your Wi-Fi name and password in it.
2. Change the IP addresses in `network.h` to match your network.
3. Build and flash:
   ```bash
   cd esp32-bridge
   idf.py set-target esp32
   idf.py build flash monitor
   ```

## What I learned

- Splitting a robot program into FreeRTOS tasks, and sharing data safely with queues and mutexes
- Measuring a pulse width with timer input capture
- Reading I2C sensors and calibrating a magnetometer
- Writing a simple state machine to control DC motors with PWM
- Sending and parsing MAVLink messages over UART and UDP
- Wi-Fi station mode and UDP sockets on the ESP32 (ESP-IDF, lwIP)
- Making two embedded boards work together

## What I would improve

- Move the code out of `main.c` into separate files (one driver per sensor, one file per task)
- Finish the PID controller (`pid_compute()` is written, but not used yet in the motion code)
- Add unit tests for the A* and PID code, which do not need the hardware
- On the ESP32, protect the shared buffers with a mutex and remove the busy loops that wait for the socket
