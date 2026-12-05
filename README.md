# Underground Mine Safety Rescue Rover

An educational ESP32-S3 camera rover prototype with a browser-based dashboard for remote observation, movement control, sensor monitoring and experimental environment mapping.

> **Prototype and safety notice:** This project is for classroom, lab and controlled demonstration use only. It is **not certified mine-rescue, gas-detection, explosion-proof or life-safety equipment**. Do not deploy it in an actual mine, tunnel, fire zone or hazardous atmosphere. Real mine operations require professionally engineered and certified equipment, risk assessment and qualified supervision.

## Features implemented in the supplied firmware

- ESP32-S3 Wi-Fi access point and web dashboard.
- Live camera view, snapshot capture and browser-side video recording.
- Forward, reverse, left, right and stop controls with a motor-command timeout.
- Camera pan and tilt servos.
- DHT11 temperature and humidity readings.
- MQ-6 analog gas-sensor raw reading and configurable dashboard alert bands.
- MPU6500 accelerometer-based pitch and roll display, with level calibration.
- HC-SR04 distance measurement with a servo-driven scan mode.
- Left and right wheel pulse counts and calculated RPM.
- Two analog voltage inputs, intended for motor-battery and logic/servo-supply monitoring.
- Dashboard graphs, event log, sensor status, 2D/3D-style environment view and odometry-derived return-to-base estimate.
- CSV export of telemetry from the browser.

## Important interpretation limits

- The MQ-6 value is an **uncalibrated raw ADC reading**, not a certified gas concentration or a reliable identification of a specific gas. Dashboard alert thresholds must not be treated as mine-entry safety limits.
- The 2D/3D map and return-to-base display are estimates based on wheel encoder odometry and ultrasonic samples. This firmware does not contain a LiDAR, GPS or true mine-survey mapping system.
- Browser recording saves a recording on the connected phone/computer; the supplied sketch does not implement onboard microSD recording.
- Voltage percentage/runtime displays depend on dashboard configuration and calibration; validate them against a suitable meter before using them even in a lab demonstration.
- A sensor status indicator does not prove that the sensor is accurate or calibrated.

## Hardware named in the firmware

- ESP32-S3 N16R8 camera development board with a compatible DVP camera socket/sensor.
- L298N motor driver and rover DC motors.
- DHT11 temperature and humidity sensor.
- MQ-6 gas sensor module.
- MPU6500 IMU module.
- HC-SR04 ultrasonic distance sensor.
- Two wheel encoder outputs.
- Two analog voltage-sensor modules.
- Three servo motors: camera pan, camera tilt and ultrasonic scan.
- Suitable regulated power supplies for the board, motors and servos.

The exact camera sensor and ESP32-S3 board pinout must match the definitions in the sketch. Do not assume every ESP32-S3 CAM board has the same camera connector or GPIO routing.

## Firmware and repository files

- `rover_single_board_v8_23.ino` — supplied ESP32-S3 rover firmware.
- `README.md` — project overview, setup and limitations.
- `components.txt` — concise component inventory.

## Before a classroom demonstration

- Verify the exact ESP32-S3 board and camera pinout against its schematic.
- Test the board, camera, sensors, motor driver and servos individually with motors lifted clear of the floor.
- Use appropriate regulated supplies and a common ground where required; do not power motors or servos from an ESP32 GPIO.
- Confirm voltage-divider ratios and ADC limits; calibrate the voltage inputs against a meter.
- Treat MQ-6 readings as demonstration-only raw values; do not use them to decide whether an environment is safe.
- Keep a physical power disconnect available and supervise all moving parts.

## Firmware status

This repository documents the supplied source. The sketch has not been represented as compile-tested, electrically validated or field-tested. Confirm compilation and verify each connection on the exact board before a controlled demonstration.

## Project author

Karuppasamy Azhagar — Electronics and Communication Engineering.

## GPIO Pin Mapping Status

A firmware source file is not currently present in this repository's root contents. The README and `components.txt` identify the intended ESP32-S3, sensors, motor driver and servos, but they do not provide a verifiable source-code GPIO map. To avoid publishing guessed wiring, exact GPIO assignments are intentionally **not listed** here. Add the actual `.ino` firmware (or its complete pin-definition section) before documenting pin-to-pin connections. The ESP32-S3 camera board pinout is board-specific and must be matched to its schematic.

## Real-Time Working Images

![Underground mine safety rescue rover project photo](WhatsApp%20Image%202026-12-04%20at%2011.11.31%20PM.jpeg)
