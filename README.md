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

- Firmware source: the current `Underground_Mine_Safety_Rover.ino` sketch is being prepared for repository upload; use the wiring section above as the pinout reference for that source.
- `README.md` — project overview, setup and limitations.
- `components.txt` — concise component inventory.

## Wiring and GPIO connections (ESP32-S3 N16R8)

The table below is transcribed from the uploaded `Underground_Mine_Safety_Rover.ino` sketch. It describes the current default configuration (`SONAR_ON_FREE_PINS = 0)).

### Main rover connections

| Module / signal | ESP32-S3 connection | Notes |
|---|---:|---|
| L298N IN1 | GPIO38 | Left motor direction input A |
| L298N IN2 | GPIO39 | Left motor direction input B |
| L298N IN3 | GPIO42 | Right motor direction input A |
| L298N IN4 | GPIO41 | Right motor direction input B |
| L298N ENA and ENB | 3.3V | Both enable pins are tied HIGH; motor speed PWM is not used and motors run at full enable |
| Left wheel encoder output | GPIO14 | Encoder input |
| Right wheel encoder output | GPIO21 | Encoder input |
| DHT11 DATA | GPIO0 | Internal pull-up enabled; for a bare 4-pin sensor or long wire, add 10 kΩ from DATA to 3.3V |
| MQ-6 AO | GPIO1 | ADC1 input through the divider described below |
| MPU6500 SDA | GPIO46 | I²C, 3.3V |
| MPU6500 SCL | GPIO47 | I²C, 3.3V |
| HC-SR04 TRIG | GPIO44 through 1 kΩ | Short trigger pulse |
| HC-SR04 ECHO | GPIO45 through 1 kΩ | Also connect 2 kΩ from GPIO45 to GND to form the 5V-to-3.3V divider |
| Voltage sensor 1 S | GPIO2 | Motor battery measurement |
| Voltage sensor 2 S | GPIO3 | Logic / servo supply measurement |
| Camera pan servo signal | GPIO19 | Native USB D− pin; USB CDC On Boot must be Disabled |
| Camera tilt servo signal | GPIO20 | Native USB D+ pin; USB CDC On Boot must be Disabled |
| Ultrasonic scan servo signal | GPIO43 | UART0 TX pin; Serial is intentionally not started |
| On-board RGB LED / light | GPIO48 | Board-dependent WS2812 RGB LED |

### Camera connector pin mapping

| Camera signal | ESP32-S3 GPIO |
|---|---:|
| XCLK | GPIO15 |
| SIOD / SCCB SDA | GPIO4 |
| SIOC / SCCB SCL | GPIO5 |
| Y9 | GPIO16 |
| Y8 | GPIO17 |
| Y7 | GPIO18 |
| Y6 | GPIO12 |
| Y5 | GPIO10 |
| Y4 | GPIO8 |
| Y3 | GPIO9 |
| Y2 | GPIO11 |
| VSYNC | GPIO6 |
| HREF | GPIO7 |
| PCLK | GPIO13 |
| PWDN / RESET | Not connected (−1 in firmware) |

### Divider and power notes

- **HC-SR04 ECHO level shifting is mandatory:** wire ECHO → 1 kΩ → GPIO45, then GPIO45 → 2 kΩ → GND. The divider reduces the sensor's 5V echo to a level suitable for the ESP32-S3 input. Do not omit it.
- **MQ-6 analog input:** GPIO1 is connected through the sketch's analog divider; the divider's lower 1 kΩ resistor goes from the GPIO1-side node to GND. Do not connect a 5V analog output directly to an ESP32-S3 ADC pin.
- **Voltage sensor modules:** the firmware expects the standard 25V module divider (nominal 30 kΩ / 7.5 kΩ, ratio 5:1) and configures GPIO2/GPIO3 for ADC input. Confirm the actual module ratio and calibrate against a multimeter. The firmware's ADC range assumption is up to about 16.5V at the measured input.
- Use regulated supplies appropriate to the ESP32-S3, motors and servos. Join grounds where the signal interfaces require a common reference. Do not power motors or servos from ESP32 GPIO pins.
- The sketch's default `SONAR_ON_FREE_PINS = 0` uses GPIO44/GPIO45 for the ultrasonic sensor and GPIO43 for the scan servo, leaving encoder signals on GPIO14/GPIO21.
- If `SONAR_ON_FREE_PINS` is changed to `1`, the firmware moves TRIG to GPIO14 and the scan servo to GPIO21, and **disables both wheel encoders**. The wiring must be changed to match.
- GPIO0 is a boot-strapping pin, GPIO3/45/46 are boot-strapping-related pins, GPIO19/20 are native USB pins, and GPIO43/44 are shared with the USB-UART interface. Follow the upload/boot precautions in the sketch. Use the USB-C port marked UART/COM for upload; do not use the native USB port for this configuration.

> **Important:** This pinout is specific to the ESP32-S3 N16R8 camera-board wiring defined in the sketch. ESP32-S3 camera boards are not universally pin-compatible. Verify your exact board schematic before connecting hardware.

## Before a classroom demonstration

- Verify the exact ESP32-S3 board and camera pinout against its schematic.
- Test the board, camera, sensors, motor driver and servos individually with motors lifted clear of the floor.
- Use appropriate regulated supplies and a common ground where required; do not power motors or servos from an ESP32 GPIO.
- Confirm voltage-divider ratios and ADC limits; calibrate the voltage inputs against a meter.
- Treat MQ-6 readings as demonstration-only raw values; do not use them to decide whether an environment is safe.
- Keep a physical power disconnect available and supervise all moving parts.


## Project author

Karuppasamy Azhagar — Second-Year B.E. Electronics and Communication Engineering Student.



## Circuit Diagram

![Underground mine safety rescue rover system diagram](circuit-diagram%20(1).png)

[Open circuit diagram](circuit-diagram%20(1).png)

## Real-Time Working Images

![Underground mine safety rescue rover real-time working image](REAL%20TIME%20IMAGES.jpeg)
