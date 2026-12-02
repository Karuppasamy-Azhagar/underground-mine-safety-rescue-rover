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
- DHT11 temperature/humidity sensor.
- MQ-6 gas sensor module.
- MPU6500 IMU module.
- HC-SR04 ultrasonic distance sensor.
- Two wheel encoder outputs.
- Two analog voltage-sensor modules (the code comments describe 25 V type modules).
- Three servo motors: camera pan, camera tilt and ultrasonic scan.
- Separate, suitable power supplies for the board, motors and servos as required by the hardware.

The exact camera sensor and ESP32-S3 board pinout must match the definitions in the sketch. Do not assume every ESP32-S3 CAM board has the same camera connector or GPIO routing.

## Pin reference

| Function | ESP32-S3 GPIO | Notes from the sketch |
|---|---:|---|
| L298N IN1 | 38 | Motor direction |
| L298N IN2 | 39 | Motor direction |
| L298N IN3 | 40 | Motor direction |
| L298N IN4 | 41 | Motor direction |
| L298N enable (ENA and ENB joined in code) | 42 | PWM speed output; verify driver wiring and motor arrangement |
| Left encoder | 14 | Input with pull-up |
| Right encoder | 21 | Input with pull-up |
| MQ-6 analog output | 1 | ADC input; sketch comments require a divider/pulldown arrangement |
| DHT11 data | 0 | Sketch specifies external 10 kΩ pull-up to 3.3 V |
| MPU6500 SDA | 46 | I²C, 3.3 V logic |
| MPU6500 SCL | 47 | I²C, 3.3 V logic |
| Voltage sensor 1 signal | 2 | Motor-battery measurement input |
| Voltage sensor 2 signal | 3 | Logic/servo-supply measurement input |
| HC-SR04 TRIG | 43 | Trigger output |
| HC-SR04 ECHO | 45 | Sketch specifies 1 kΩ series and 2 kΩ to GND divider for 5 V echo |
| Camera pan servo | 19 | Native USB pin; sketch releases USB peripheral use |
| Camera tilt servo | 20 | Native USB pin; sketch releases USB peripheral use |
| Scan servo | 48 | May also be onboard RGB LED pin on some boards |

### Camera pin map in this sketch

| Camera signal | GPIO |
|---|---:|
| XCLK | 15 |
| SIOD / SCCB SDA | 4 |
| SIOC / SCCB SCL | 5 |
| Y9, Y8, Y7, Y6 | 16, 17, 18, 12 |
| Y5, Y4, Y3, Y2 | 10, 8, 9, 11 |
| VSYNC | 6 |
| HREF | 7 |
| PCLK | 13 |
| PWDN / RESET | -1 / -1 |

**Pinout warning:** The source itself flags special pins: GPIO0, GPIO3 and GPIO45 are boot-strapping pins; GPIO19/20 are native USB; GPIO43 is UART0 TX; GPIO48 may be an RGB LED pin. These assignments are board-specific and can affect boot, USB, upload and peripheral behaviour. Confirm the exact board schematic and validate the design on a bench before connecting peripherals. Do not connect 5 V signals directly to ESP32-S3 GPIOs.

## Arduino IDE setup

1. Install the Espressif ESP32 board package and select the matching **ESP32S3 Dev Module** profile only if it matches your exact board.
2. Configure the board options to match the source header: **PSRAM = OPI PSRAM** and **Flash = 16 MB**, where those options exist for the selected board.
3. The source header says **USB CDC On Boot = Disabled** and recommends the USB-C port marked UART/COM for upload because GPIO19/20 are used by the sketch. Check your board's own documentation before selecting a port.
4. Install the **DHT sensor library by Adafruit** and **Adafruit Unified Sensor** library.
5. Open `Underground_Mine_Safety_Rescue_Rover.ino`, review the camera pin map and all GPIO assignments, then compile for the exact board.
6. Change the Wi-Fi access-point password in the sketch before use. The current source contains a simple example password.

The ESP32 camera, Wi-Fi, WebServer, Wire, Preferences and driver headers are supplied through the ESP32 Arduino core. Core/API compatibility still needs to be checked with the installed board-package version.

## Connecting to the dashboard

After a successful upload and boot, connect a phone or laptop to the rover's Wi-Fi access point. The source defaults to the network name `ROVER_MASTER`; the password is defined by `AP_PASS` in the sketch. Open the access-point address shown by the ESP32 soft-AP (the usual default is `192.168.4.1`) in a browser.

## Before a classroom demonstration

- Verify the exact ESP32-S3 board and camera pinout against its schematic.
- Test the board, camera, sensors, motor driver and servos individually with motors lifted clear of the floor.
- Use appropriate regulated supplies and a common ground where required; do not power motors or servos from an ESP32 GPIO.
- Confirm voltage-divider ratios and ADC limits; calibrate the voltage inputs against a meter.
- Treat MQ-6 readings as demonstration-only raw values; do not use them to decide whether an environment is safe.
- Keep a physical power disconnect available and supervise all moving parts.

## Repository contents

- `Underground_Mine_Safety_Rescue_Rover.ino` — supplied firmware, copied without functional edits.
- `README.md` — project overview, setup and limitations.
- `components.txt` — concise component inventory.
- `pin_reference.txt` — GPIO reference and board warnings.

## Firmware status

This repository documents the uploaded source. The sketch has not been represented as compile-tested, electrically validated or field-tested. Confirm compilation and verify each connection on the exact board before a controlled demonstration.
