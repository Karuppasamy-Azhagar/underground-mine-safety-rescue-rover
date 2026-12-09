/*
  ROVER MASTER - SINGLE BOARD (ESP32-S3 CAM, N16R8) - NO EXTRA MODULES
  Everything runs on ONE ESP32-S3 board. No Arduino Nano, no PCA9685,
  no board-to-board link. All 17 signals go straight to GPIO pins.

  - Wi-Fi access point + web dashboard (same dashboard as before)
  - live camera, snapshot, browser recording
  - DHT11, MQ-6, MPU6500, wheel encoders, HC-SR04 on a scanning servo
  - 2 x voltage sensor modules (25V type, 0-16.5 V range on the 3.3V ADC)
  - L298N motors, camera PAN / TILT servos and SCAN servo

  Libraries: "DHT sensor library" (Adafruit) + "Adafruit Unified Sensor".
  Board: ESP32S3 Dev Module, PSRAM = OPI PSRAM, Flash 16MB.
  Tools menu: USB CDC On Boot = Disabled (GPIO19/20 are used as servo pins).

  ------------------------------------------------------------------
  READ FIRST: this uses every free pin, including a few special ones
  (GPIO0 = BOOT, GPIO3/45/46 = boot-strapping, GPIO19/20 = native USB,
  GPIO48 = RGB LED on some boards). Because of that:
    * Upload and power through the USB-C port marked UART/COM (CH343/CH9102),
      NOT the native USB port.
    * Do not press BOOT while the board resets (DHT11 data line is on GPIO0).
    * Camera pins below match the Freenove / ESP32-S3-EYE style pinout.
      If your board differs, edit the CAMERA PINS and PINS blocks only.
    * GPIO48 may flicker the onboard RGB LED when the scan servo moves.
      That is harmless.
  ------------------------------------------------------------------

  PINS (ESP32-S3)
    L298N IN1  GPIO38     Pan servo    GPIO19
    L298N IN2  GPIO39     Tilt servo   GPIO20
    L298N IN3  GPIO42     Scan servo   GPIO43  (GPIO48 = onboard RGB light on the Freenove board)
    L298N IN4  GPIO41     (ENA + ENB wired to 3.3V = motors always full speed)
    HC-SR04 (5V sensor, 3.3V pins!):  TRIG -> 1k -> GPIO44
               ECHO -> 1k -> GPIO45, and 2k from GPIO45 -> GND (5V echo -> 3.3V). KEEP this divider: it is a level shifter, not a pull-down.
    Enc LEFT   GPIO14     DHT11 DATA   GPIO0  (needs 10k pull-up to 3.3V)
    Enc RIGHT  GPIO21     MPU6500      SDA GPIO46, SCL GPIO47 (3.3V)
    MQ-6 AO    GPIO1 (ADC1, through divider!)  -> divider bottom resistor (1k)
             to GND also makes a missing sensor read 0 V = "NO DATA"
    Voltage sensor 1 "S" -> GPIO2 (ADC1)   (motor battery)
    Voltage sensor 2 "S" -> GPIO3 (ADC1)   (logic / servo supply)
    No external 220k resistors needed: the code turns on the internal pull-down on GPIO1/2/3,
    so an unplugged sensor wire reads 0 V (= NO INPUT) instead of floating noise.

  v8: smooth IMU gauge animation, wheels spin only while encoder pulses arrive, compact aligned layout.
  v8.7: camera error shown on the dashboard + automatic fallback + Retry button, strict MPU detection, 'installed sensors' switches.
  v8.6: unconnected sensors now read NO DATA / NO INPUT / OFFLINE instead of random noise.
  v8.5: camera tuned for the OV3660 (3MP): start-up values, sizes up to QXGA 2048x1536, flip/mirror switches, sensor name.
  v8.4: Mine Safety Rescue Rover branding, LiDAR terrain background, depth + return-to-base readout.
  v8.3: scan servo is OFF by default, ON/OFF button in the Obstacle Scanner panel.
  v8.2: sharper camera (VGA default, JPEG quality 12, 2 frame buffers, sensor tuning, SVGA/XGA/HD options).
  v8.1: HC-SR04 TRIG on GPIO43, ECHO on GPIO45 (separate pins). Serial is not used.
  v2 changes: safe motor pins at boot, MPU retry every 10 s, motor speed and
  camera resolution/quality set from the dashboard, extra telemetry fields,
  Wi-Fi sleep off for lower latency, "no echo" state for the sonar.
*/

/*
  v8.49 (cam_fix4): sensors and scanner no longer depend on the camera or on the web server.
  * WEB SERVER now runs in its OWN task (core 0). Before, loop() (all sensors, MPU, scanner, motors) also served the web page on port 80, so a
    slow / half-open browser connection or a busy WiFi link froze every sensor -> "NO DATA", scanner stuck, MPU late. loop() now only reads sensors.
  * CAMERA uses EXACTLY the settings of cam_wifi_test3.ino (the sketch that ran perfectly): RGB565, QVGA 320x240, 1 frame buffer, 10 MHz clock,
    frame2jpg quality 12, capture task priority 1 on core 1, WiFi 11 dBm. It starts by itself and captures all the time (no sleep / wake-up cycle).
    A stalled camera only restarts the camera (after 7 s); the board restarts only if the camera driver hangs for 25 s.
  * MPU is read every 50 ms (was 100 ms), lighter smoothing, dashboard asks for data every 250 ms (was 400 ms).
  * I2C bus has a lock, so the diagnostic pages (/i2c, /diag) can never collide with the MPU reads.
*/

/*
  v8.46
  * GAS: measured floating again (v8.45 kept the pull-down on and the value fell to 4-5).
  * CAMERA: default CIF; if no new picture for 7 s while someone watches, only the camera restarts; a hung picture request no longer freezes the video.
  * BUTTONS: own web server on port 82 (own task), shorter blocking in loop(), motor hold timeout 450 ms, fewer pictures while a drive button is held.
  * MPU: raw accel / gyro shown on the dashboard. SONAR: ping / answer counters on /health.
*/

/*
  v8.45 (fix release)
  * CAMERA: starts by itself when the page opens (CAMERA_AUTOSTART 0 left it off for ever until Retry was pressed) and retries every 4 s;
    default size VGA = whole view (QVGA / CIF are cropped out of the sensor middle = "zoomed"); size is chosen on the dashboard and saved.
  * "ALL SENSORS OFFLINE FOR 10+ s": the capture task now runs at priority 0 (no longer competes with loop()), is limited to about 8 pictures
    per second, the dashboard waits 110 ms between pictures, tolerates 5 slow /data replies, and a web watchdog restarts the web servers
    (not the board) if nothing was served for 20 s while a phone is connected. The 10 s camera-stall reboot is now 25 s.
  * GAS: no more pull-down toggling, 32-sample average, offline only after 30 s without signal.
  * MPU: no 6-sample ignore + heavy smoothing (the needle follows in ~0.3 s), dead / frozen chip = OFFLINE + automatic re-init.
  * WHEEL RPM: 600 ms sliding window (was 150 ms windows that were mostly empty).
  * LEFT / RIGHT and PAN LEFT / PAN RIGHT directions corrected. SPEED CONTROL removed (ENA/ENB are tied HIGH).
  * RADAR: range 100 cm, big red shade behind every object, steady line when scan is OFF, beam stops when data stops.
  * 3D / 2D MAP: draws live items only while the sonar answers, object distance now measured from the nose of the car (BODY_MM 150, was 340).
*/

/*
  v8.44
  * 3D MAP: obstacles are small neat markers (true height, not multiplied by the elevation factor) and every object shows its
    distance from the rover (the object straight ahead / a hand in front of the sensor: 'OBJECT 12 cm', swept objects: '35 cm').
  * OBSTACLE SCANNER: every object hit by the sweep is marked with a BIG red dot (plus the red sector).
  * BATTERY: (1) loop() never gave the CPU back (busy loop, idle task starved): now delay(2) at the end of loop().
    (2) the camera sensor + clock + DMA kept running for ever after it was started, even with nobody looking at the picture:
    now it switches OFF after 45 s without a picture request (tab hidden, other page, or picture scrolled out of view)
    and wakes by itself on the next one (2-3 s).
*/

/*
  v8.41
  * CONTROL: F/B/L/R command mapping corrected (F<->R and B<->L bodies swapped) so FORWARD goes forward, LEFT turns left.
  * CAMERA PAN/TILT: directions reversed (PAN LEFT now moves the camera left, TILT UP moves it up).
  * DISTANCE: front distance ignores a single stray echo (2nd-nearest of the recent echoes), median-of-5 when the scan servo is parked,
    dashboard shows NO DATA (not a stale 30 cm) when the link or the sonar is lost.
  * VOLTAGE: two-point calibration (gain + offset) at /cal?pa1=<V> then /cal?pb1=<V>; more samples.
  * CAMERA: VGA 640x480 first (falls back to QVGA by itself), full-resolution software JPEG at higher quality.
  * DASHBOARD: floating F/L/R/B pad that stays on screen while scrolling, giant obstacle scanner, alert sound OFF by default,
    short explanations of AUTO BRAKE / GAS GATE / ROLLOVER GUARD.
*/

/*
  v8.40 (fix release)
  * POWER: CPU 160 MHz (was 240); the camera capture + software-JPEG task now SLEEPS when nobody is asking for pictures
    (before it encoded ~8 JPEGs per second all the time, even with the camera tab closed).
  * DISTANCE: ECHO edges are time-stamped by an interrupt (the camera task shares this core and stole time from the old busy-wait,
    which gave random wrong distances). New FRONT distance = nearest real echo in the 55-125 deg cone; the dashboard
    DISTANCE (FRONT) / OBJECT DISTANCE and AUTO BRAKE use it. Brake distance default 35 cm.
  * GAS GATE: limit follows the dashboard HIGH level (800), ignored during the 45 s MQ-6 warm-up, shows a message when it stops the rover.
  * ROLLOVER GUARD / AUTO BRAKE: the dashboard tells you when they are ON but their sensor is offline.
  * 3D map: obstacles are drawn further from the rover and raised.
  * PAN servo (GPIO19 = USB D-): extra USB pad pull release.
*/

/*
  v8.25
  * RETURN TO BASE (dashboard, map panel): drives back to the start point using the wheel-encoder odometry
    (turn toward base in short pulses, then forward). Any manual drive / STOP cancels it. Turn on AUTO BRAKE first.
  * BATTERY PROTECT: Settings -> two voltages for the motor battery (voltage sensor 1). Below "slow" the speed is
    limited (after 3 s), below "cutoff" the rover stops and forward/turn is blocked (after 4 s). 0 = off.
    OVERRIDE button lets you drive for 60 s anyway. Values are saved in flash.
*/

/*
  v8.24
  * SCAN SERVO is on GPIO43 (SCAN_SERVO_PIN holds the pin number); GPIO44 is only the short HC-SR04 TRIG pulse.
  * Pan/tilt: PWM + USB-pad release is re-asserted every 1.5 s (servoHeal), /servotest?s=pan|tilt|scan, CENTER CAMERA button.
  * Motors: /mtest?m=AF|AB|BF|BB runs ONE L298N channel at full power (finds the weak wheel), start-kick for stiff wheels.
  * Obstacle scanner: median filter, temperature-compensated speed of sound, safer sweep range 15-165, speed selector,
    CLEAREST-direction readout, firmware AUTO BRAKE (ultrasonic) and TILT GUARD (MPU6500).
  * Dashboard: fixed heights for KPI cards / camera / log so the page no longer jumps up and down.
*/

/*
  v8.8 (fix release)
  * HAS_xxx switches below: a sensor that is not wired is NEVER read. It shows NO DATA / NOT INSTALLED
    (before, floating ADC pins GPIO1/2/3 produced fake gas 740, battery 10 V / 0.49 V).
  * The old "pull pin to GND" trick was removed: it distorted real readings of connected sensors.
  * Camera: error 0x106 means the sensor ANSWERED on the camera bus but the driver rejected JPEG mode.
    The camera now falls back to RGB565 + software JPEG, and the dashboard shows the exact reason.
  * Dashboard always follows the firmware HAS_xxx switches (browser-saved ticks can no longer fake sensors).
  ALL HAS_xxx ARE NOW 1: a sensor that is not wired shows NO DATA / OFFLINE by itself.
  Detection per sensor: DHT11 = no valid reply, MPU6500 = no WHO_AM_I answer, HC-SR04 = no echoes,
  encoders = no pulses yet. MQ-6 and the 2 voltage sensors are analog, so they REQUIRE the pull-down
  resistors (MQ-6: 1k from GPIO1 to GND in the divider; voltage sensors: 220k from GPIO2 and GPIO3 to GND).
  Without them an unplugged pin floats and shows fake numbers. The scan servo has no feedback wire,
  so it can never be detected.
*/
#define HAS_DHT          1   // DHT11 on GPIO0 (+10k pull-up to 3.3V)
#define HAS_MQ6          1   // MQ-6 AO on GPIO1 through divider
#define HAS_MPU          1   // MPU6500 on GPIO46 / GPIO47
#define HAS_ULTRASONIC   1   // HC-SR04 TRIG GPIO44, ECHO GPIO45 (divider)
// 0 = HC-SR04 TRIG on GPIO44 and scan servo on GPIO43 (these are the UART0 pins shared with the USB-UART chip:
//     they can misbehave while the laptop cable is plugged in).
// 1 = TRIG on GPIO14 and scan servo on GPIO21 (free pins) and the wheel encoders are switched OFF. Re-wire those two signals.
#define SONAR_ON_FREE_PINS 0
#if SONAR_ON_FREE_PINS
#define HAS_ENCODERS     0
#else
#define HAS_ENCODERS     1   // wheel encoders GPIO14 / GPIO21
#endif
#define HAS_VOLT1        1   // voltage sensor 1 on GPIO2 (motor battery)
#define HAS_VOLT2        1   // voltage sensor 2 on GPIO3 (board battery)
#define HAS_SCAN_SERVO   1   // scan servo on GPIO43

#include "esp_heap_caps.h"
#include <esp_system.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <math.h>
#include <Preferences.h>
#if __has_include("soc/usb_serial_jtag_reg.h")
#include "soc/usb_serial_jtag_reg.h"
#endif
#include "driver/gpio.h"
#include <DHT.h>
#include "esp_camera.h"
#include "img_converters.h"

// ---------- CAMERA PINS: standard map for the ESP32-S3 N16R8 CAM board with 2 USB-C + DVP camera socket ----------
// (GPIO 4-13, 15-18 are used by the camera. GPIO35/36/37 are used by the 8MB OPI PSRAM, never use them.)
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     15
#define SIOD_GPIO_NUM      4
#define SIOC_GPIO_NUM      5

#define Y9_GPIO_NUM       16
#define Y8_GPIO_NUM       17
#define Y7_GPIO_NUM       18
#define Y6_GPIO_NUM       12
#define Y5_GPIO_NUM       10
#define Y4_GPIO_NUM        8
#define Y3_GPIO_NUM        9
#define Y2_GPIO_NUM       11
#define VSYNC_GPIO_NUM     6
#define HREF_GPIO_NUM      7
#define PCLK_GPIO_NUM     13

// ---------- PINS ----------
#define MOTOR_IN1_PIN     38
#define MOTOR_IN2_PIN     39
#define MOTOR_IN3_PIN     42   // GPIO42 was the EN pin; ENA/ENB are now tied HIGH, so it drives IN3
#define MOTOR_IN4_PIN     41
#define MOTOR_EN_PIN      -1   // NOT used: ENA and ENB are wired to 3.3V (always ON), no PWM, motors run at full speed
#define ENC_LEFT_PIN      14
#define ENC_RIGHT_PIN     21
#define MQ6_PIN            1
#define DHT_PIN            0
#define I2C_SDA_PIN       46
#define I2C_SCL_PIN       47
#define VOLT1_PIN          2   // voltage sensor 1 (motor battery), ADC1
#define VOLT2_PIN          3   // voltage sensor 2 (logic / servo supply), ADC1
#if SONAR_ON_FREE_PINS
#define US_TRIG_PIN       14
#else
#define US_TRIG_PIN       44
#endif   // HC-SR04 TRIG through a 1k resistor (GPIO44 = RX0: only a short 10 us pulse here, no PWM)
#define US_ECHO_PIN       45   // HC-SR04 ECHO through a 1k/2k divider (5V -> 3.3V)
#define LIGHT_PIN         48   // onboard WS2812 RGB LED = flash / light (the scan servo moved to GPIO43 = TX0)
#define PAN_SERVO_PIN     19
#define TILT_SERVO_PIN    20
#if SONAR_ON_FREE_PINS
#define SCAN_SERVO_PIN    21
#else
#define SCAN_SERVO_PIN    43
#endif   // GPIO43 = TX0 (output only, safe for servo PWM; the serial monitor will show junk, Serial is not used)

// LEDC channels (channel 0 / timer 0 belong to the camera clock; channel 1
// is skipped because it shares that timer).
#define PAN_LEDC_CH        2
#define TILT_LEDC_CH       3
#define SCAN_LEDC_CH       4
#define MOTOR_LEDC_CH      6

// ---------- WIFI ----------
// Change these before upload.
const char* AP_SSID = "ROVER_MASTER";
const char* AP_PASS = "12345678";
// ---- PHONE HOTSPOT MODE: type your phone hotspot name and password between the quotes (2.4 GHz only!). Leave "" to use only ROVER_MASTER. ----
// ---- TEST SWITCH: 0 = camera completely OFF (web server gets all the memory). Set to 1 once the dashboard opens reliably. ----
#define ENABLE_CAMERA 1
// 1 = try VGA 640x480 first (sharper picture, about 2-4 fps). 0 = QVGA 320x240 only (smoother, blurrier).
#define CAMERA_PREFER_VGA 0
// 1 = allow the 150 KB frame buffer in internal RAM as a last resort (this starved the web server before). 0 = PSRAM only: if PSRAM frames fail, the camera stays off and the dashboard keeps working.
#define CAMERA_ALLOW_DRAM 0
// 0 = camera does NOT start at boot: the dashboard opens first, then open http://192.168.4.1/camreinit (or press Retry camera) to start it. 1 = start 4 s after boot.
#define CAMERA_AUTOSTART 1
// 1 = start directly at CIF 400x296. With CAMERA_START_CIF 0 and CAMERA_PREFER_VGA 0 the camera starts at QVGA 320x240 (lowest lag).
#define CAMERA_START_CIF 0
// 0 = go straight to RGB565 + software JPEG (this camera has no hardware JPEG: PSRAM use of 150 KB per frame shows it already runs that way)
#define CAMERA_TRY_JPEG 0
// 0 = the camera sees the WHOLE view (VGA) and the picture sent to the dashboard is shrunk 2:1 to 320x240 (about 8 pictures/s, no lag, not zoomed).
// 1 = send the full 640x480 (sharper, but the software JPEG is 4x slower: about 3 pictures/s and more lag).
#define CAM_SEND_FULL_VGA 0
// 0 = the camera is started once and never switched off (most stable). 45000 = switch it off after 45 s without a viewer to save about 100 mA (it restarts when the dashboard asks again).
#define CAM_AUTO_SLEEP_MS 0
// 1 = if the camera stops sending frames for 10 s, restart the board by itself (instead of a frozen camera). 0 = never restart.
#define CAM_STALL_RESTART 1
// v8.50: JPEG quality raised 12 -> 30 (same QVGA size, only a little more data). Lower it again if the picture ever lags.
// v8.49: camera settings copied from cam_wifi_test3.ino. If the camera ever stalls again, change ONE of these at a time (6000000 = slower clock).
#define CAM_XCLK_HZ  10000000
#define CAM_JPEG_Q   40          // requested quality 40: smaller JPEG, lower Wi-Fi load
#define CAM_EXTRA_TUNING 0       // 1 = also apply the old sharpness / lens-correction / pixel-correction sensor tweaks (the test sketch used none)
const char* HOTSPOT_SSID = "";
const char* HOTSPOT_PASS = "";

WebServer server(80);
WebServer camServer(81);   // camera runs on its own port + task so video never blocks controls or sensor data
Preferences prefs;

#define DHT_TYPE DHT11
DHT dht(DHT_PIN, DHT_TYPE);

// ---------- SETTINGS ----------
int motorSpeed = 190;                        // changed live from the dashboard (/speed)
const unsigned long MOTOR_COMMAND_TIMEOUT_MS = 450;   // dashboard sends hold commands every 180 ms
int camFs = 2;                               // 0=QVGA 1=CIF 2=VGA 3=SVGA 4=XGA 5=HD (changed from dashboard)
int camWantFs = 1;                           // v8.45: size asked for on the dashboard (0 QVGA, 1 CIF, 2 VGA), saved in flash, tried first at camera start
volatile uint32_t camInitTryMs = 0;          // v8.45: when the last camera start attempt finished (used to retry by itself)
volatile uint32_t camGuardMs = 0;            // v8.45: when the memory guard last switched the camera off
volatile uint32_t lastWebReqMs = 0, lastWebRestartMs = 0;   // v8.45: web watchdog: last /data request served, last time the web servers were restarted
volatile bool camSrvRestart = false;         // v8.45: asks camTask to restart the port-81 web server
int camVflip = 0;                            // flip picture upside-down (OV3660 default needs this)
int camInitErr = -1;
bool scanServoAttached = false;
float pitchRaw = NAN, rollRaw = NAN, pitchOff = 0, rollOff = 0;   // level calibration: offsets are saved in flash
const int ENCODER_PPR = 20;                  // pulses per wheel turn (same as dashboard Settings)
float rpmL = 0, rpmR = 0;                    // signed RPM computed here, not in the browser
volatile bool encEnabled = false;            // pulses count only while driving / coasting to a stop
unsigned long lastStopMs = 0;
bool camSoftJpeg = false;                    // true = sensor delivers RGB565, converted to JPEG in software                         // 0 = camera started, otherwise the esp_camera error code
bool camReady = false;                       // true once the camera started
int camHmirror = 0;                          // mirror picture left-right
String camName = "camera";
uint16_t camPid = 0;                   // sensor model, filled after init
int camQ = 40;                               // requested JPEG quality, 10 best .. 40 smallest

int SCAN_MIN_ANGLE = 20;           // sweep 15 -> 165 (servo end-stops buzz/float, so stay off 0 and 180)
int SCAN_MAX_ANGLE = 160;
int SCAN_STEP_DEG = 4;
unsigned long SCAN_STEP_MS = 45;   // one echo every 45 ms (HC-SR04 needs ~25 ms)
const unsigned long US_TIMEOUT_US = 25000UL;
const unsigned long US_VALID_HOLD_MS = 2000;
const unsigned long US_ALIVE_HOLD_MS = 20000UL;   // after the first real echoes, OFFLINE only when nothing answered for 20 s

int panAngle = 90;
int tiltAngle = 90;
int panOut = 90, tiltOut = 90;   // v8.43: the servo is moved toward panAngle/tiltAngle in small steps (no jerk, no overshoot wobble)
// Direction fixes, changed live with /cfg (no re-upload) and kept in flash:
bool cfgLeftInv = false, cfgRightInv = false;   // reverse one wheel motor
bool cfgTurnSwap = false;                        // swap the LEFT and RIGHT buttons
bool cfgPanInv = false, cfgTiltInv = false;      // reverse pan / tilt direction
bool cfgPtSwap = false;                          // pan and tilt servos are plugged into each other's pins
uint32_t bootCount = 0;

// ---------- SENSOR DATA (real readings only) ----------
float temperatureC = NAN;
float humidityPct = NAN;
int gasRaw = -1;           // scaled to 0-1023 (ESP32 ADC is 12-bit, value >> 2)
float pitchDeg = NAN;
float rollDeg = NAN;
bool dhtOK = false;
bool mpuOK = false;

uint8_t mpuAddr = 0x68;
SemaphoreHandle_t i2cMux = NULL;   // v8.49: one task at a time on the I2C bus (MPU reads in loop(), /i2c and /diag pages in the web task)

// ---------- VOLTAGE SENSORS ----------
// Standard 25V voltage sensor module = 30k/7.5k divider (ratio 5). The 3.3V ADC
// therefore reads up to about 16.5 V. Change the ratio if your module differs.
// The ESP32 internal pull-down (about 45k) is ON permanently on GPIO1/2/3, so an unplugged pin reads 0 V.
// It loads the module's 30k/7.5k divider a little, so the effective ratio is about 5.67 instead of 5.0.
// CALIBRATE: compare the dashboard voltage with a multimeter and adjust VOLT1_CAL / VOLT2_CAL (1.00 = no change).
const float VOLT_DIVIDER_RATIO = 5.0f;   // 25 V voltage-sensor module = 30k / 7.5k = 5:1 (measured WITHOUT the internal pull-down)
float VOLT1_CAL = 1.00f;   // set from the /cal page, stored in flash
float VOLT2_CAL = 1.00f;
float VOLT1_OFF = 0.0f, VOLT2_OFF = 0.0f;   // v8.41: offset (V) added after the gain, from the two-point calibration
const uint32_t GAS_MIN_VALID_MV = 30;   // below this the MQ-6 pin is treated as not connected (v8.45: was 25, measured with the pull-down loading it)
const float VOLT_MIN_VALID = 1.0f;      // below this = no voltage input detected
float volt1 = NAN;
float volt2 = NAN;
unsigned long lastVoltRead = 0;

// ---------- ULTRASONIC / SCANNER ----------
uint16_t distanceMm = UINT16_MAX;
unsigned long lastValidEcho = 0;
unsigned long prevValidEcho = 0;
int sampleAngle = 90;   // angle at which the last distance sample was taken
bool usOK = false;
int scanAngle = 90;                 // parked straight ahead until the scan is switched ON
bool scanEnabled = false;           // scan servo sweep is OFF by default (toggle from the dashboard)
int scanDir = 1;
unsigned long lastScanStep = 0;

// Ring buffer of real scan samples so the dashboard can plot every step.
struct ScanSample { uint8_t angle; uint16_t distMm; unsigned long t; };
const int SCAN_LOG_SIZE = 64;
ScanSample scanLog[SCAN_LOG_SIZE];
int scanLogCount = 0;
int scanLogHead = 0;

// ---------- ENCODERS ----------
// Single-channel encoders cannot sense direction, so the sign comes from the
// direction the L298N is currently driving each side. The direction is kept
// after a stop so coasting pulses keep the right sign.
volatile int32_t leftCount = 0;
volatile int32_t rightCount = 0;
volatile bool leftSeen = false;    // true after the first real pulse from the sensor
volatile bool rightSeen = false;
volatile int8_t leftDir = 1;
volatile int8_t rightDir = 1;
volatile unsigned long lastLeftPulseUs = 0;
volatile unsigned long lastRightPulseUs = 0;
const unsigned long ENCODER_MIN_INTERVAL_US = 2000;   // debounce: rejects motor EMI spikes

// ---------- MOTOR STATE ----------
char currentMotorCommand = 'S';
unsigned long lastMotorCommand = 0;
char userCmd = 'S';                       // last command the user really asked for (F/B/L/R/S/T)
unsigned long motorTimeoutMs = 250;       // hold-command timeout (longer only during /mtest)
bool motorsRunning = false;
unsigned long kickUntil = 0;              // start-kick: full power for a moment so a stiff wheel starts turning
bool brakeOn = false;                     // AUTO BRAKE (ultrasonic) - toggled from the dashboard
int brakeCm = 35;
unsigned long brakeHitMs = 0;
bool tiltGuardOn = false;                 // TILT GUARD (MPU6500) - toggled from the dashboard
int tiltLimitDeg = 65;       // rollover guard: only a very steep rover blocks FORWARD
bool gasGateOn = false; int gasGateRaw = 800; unsigned long gasHitMs = 0;   // gas gate: blocks FORWARD only
bool gasBlocked() { return gasGateOn && millis() > 45000UL && gasRaw >= gasGateRaw; }   // the MQ-6 heater needs ~45 s to warm up: it reads high until then
unsigned long tiltHitMs = 0;
uint16_t rawH[4] = { UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX };   // last 3 raw sonar readings (median filter)
uint16_t rawP[5] = { UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX };   // v8.41: last 5 readings while the servo is parked
bool usSkipped = false;
// v8.40: FRONT distance = nearest REAL echo in the front cone (55-125 deg) inside a short hold window.
// The dashboard DISTANCE (FRONT) and AUTO BRAKE both use it, so a sweeping servo or one lost echo no longer hides an obstacle.
uint16_t frontHoldMm[24]; unsigned long frontHoldMs[24]; uint8_t frontHoldIdx = 0;
void frontPush(uint16_t mm) { frontHoldMm[frontHoldIdx] = mm; frontHoldMs[frontHoldIdx] = millis(); frontHoldIdx = (frontHoldIdx + 1) % 24; }
uint16_t frontNearMm(unsigned long windowMs) {
  unsigned long now = millis(); uint16_t best = UINT16_MAX;
  uint16_t second = UINT16_MAX; int cnt = 0;
  for (int i = 0; i < 24; ++i) {
    if (!frontHoldMs[i] || now - frontHoldMs[i] > windowMs) continue;
    ++cnt; uint16_t v = frontHoldMm[i];
    if (v < best) { second = best; best = v; } else if (v < second) second = v;
  }
  // v8.41: one stray short echo (crosstalk, noise) must not show up as an obstacle: with 3 or more recent echoes use the 2nd nearest.
  if (cnt >= 3 && second != UINT16_MAX) return second;
  return best;
}
unsigned long lastHealMs = 0;
float battLowV = 0, battCutV = 0;          // 0 = protection off
bool battLimit = false, battCut = false;
unsigned long battLowSince = 0, battCutSince = 0, battOverrideUntil = 0;
unsigned long lastSensorRead = 0;
unsigned long lastMpuRetry = 0;
bool usEverAlive = false;   // true once the sonar has returned real echoes


// ============================================================
// LEDC HELPERS (servos + motor speed, works on Arduino-ESP32 v2 and v3)
// ============================================================
void ledcAttachCh(int pin, int ch, int freq, int res) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, freq, res, ch);
#else
  ledcSetup(ch, freq, res);
  ledcAttachPin(pin, ch);
#endif
}

void ledcWriteCh(int pin, int ch, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}

// Servo: 50 Hz, 14-bit, pulse 500-2400 us
void servoAttach(int pin, int ch) { ledcAttachCh(pin, ch, 50, 14); }

void servoWrite(int pin, int ch, int angle) {
  angle = constrain(angle, 0, 180);
  uint32_t us = 500 + (uint32_t)angle * 1900 / 180;
  uint32_t duty = (us * 16384UL) / 20000UL;
  ledcWriteCh(pin, ch, duty);
}

#if defined(USB_SERIAL_JTAG_CONF0_REG)
#if defined(USB_SERIAL_JTAG_PAD_PULL_OVERRIDE) && defined(USB_SERIAL_JTAG_DP_PULLUP) && defined(USB_SERIAL_JTAG_DP_PULLDOWN) && defined(USB_SERIAL_JTAG_DM_PULLUP) && defined(USB_SERIAL_JTAG_DM_PULLDOWN)
// v8.40: also drop the USB pad pull-up / pull-down override (GPIO19 = USB D-, GPIO20 = USB D+)
#define RELEASE_USB_PAD() do { CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE); \
  CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PAD_PULL_OVERRIDE | USB_SERIAL_JTAG_DP_PULLUP | USB_SERIAL_JTAG_DP_PULLDOWN | USB_SERIAL_JTAG_DM_PULLUP | USB_SERIAL_JTAG_DM_PULLDOWN); } while (0)
#else
#define RELEASE_USB_PAD() CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE)
#endif
#else
#define RELEASE_USB_PAD() do {} while (0)
#endif

// Pan/tilt output with the direction fixes applied.
void writePanTilt() {
  int pa = cfgPanInv ? 180 - panOut : panOut;
  int ta = cfgTiltInv ? 180 - tiltOut : tiltOut;
  if (cfgPtSwap) { servoWrite(PAN_SERVO_PIN, PAN_LEDC_CH, ta); servoWrite(TILT_SERVO_PIN, TILT_LEDC_CH, pa); }
  else           { servoWrite(PAN_SERVO_PIN, PAN_LEDC_CH, pa); servoWrite(TILT_SERVO_PIN, TILT_LEDC_CH, ta); }
}

void servoSlew() {   // v8.43: 2 degrees every 15 ms toward the target
  static unsigned long last = 0;
  if (millis() - last < 15) return;
  last = millis();
  bool ch = false;
  if (panOut != panAngle)   { panOut  += constrain(panAngle - panOut, -2, 2);   ch = true; }
  if (tiltOut != tiltAngle) { tiltOut += constrain(tiltAngle - tiltOut, -2, 2); ch = true; }
  if (ch) writePanTilt();
}

void servoHeal() {   // re-assert the pan/tilt signal (GPIO19/20 are the native-USB pins and can be disturbed)
  RELEASE_USB_PAD();
  writePanTilt();
}

// ============================================================
// MPU6500 / MPU6050 (hardware I2C, 3.3V)
// ============================================================
// A glitch can leave a chip holding SDA low. Clock SCL 9 times + STOP to free the bus, then restart I2C.
void i2cBusRecover() {
  Wire.end();
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; ++i) { digitalWrite(I2C_SCL_PIN, LOW); delayMicroseconds(6); digitalWrite(I2C_SCL_PIN, HIGH); delayMicroseconds(6); }
  pinMode(I2C_SDA_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SDA_PIN, LOW); delayMicroseconds(6); digitalWrite(I2C_SCL_PIN, HIGH); delayMicroseconds(6); digitalWrite(I2C_SDA_PIN, HIGH); delayMicroseconds(6);
  pinMode(I2C_SDA_PIN, INPUT_PULLUP); pinMode(I2C_SCL_PIN, INPUT_PULLUP);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  Wire.setTimeOut(25);
}

bool mpuReadRegs(uint8_t reg, uint8_t *out, uint8_t len) {
  if (i2cMux) xSemaphoreTake(i2cMux, portMAX_DELAY);
  bool ok = true;
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) ok = false;
  else if (Wire.requestFrom((uint16_t)mpuAddr, (size_t)len, true) != len) ok = false;
  else for (uint8_t i = 0; i < len; ++i) out[i] = Wire.read();
  if (i2cMux) xSemaphoreGive(i2cMux);
  return ok;
}

bool mpuWriteReg(uint8_t reg, uint8_t value) {
  if (i2cMux) xSemaphoreTake(i2cMux, portMAX_DELAY);
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(value);
  bool ok = (Wire.endTransmission() == 0);
  if (i2cMux) xSemaphoreGive(i2cMux);
  return ok;
}

bool initMPU6500() {
  uint8_t who = 0xFF;
  bool found = false;
  const uint8_t candidates[] = {0x68, 0x69};
  for (uint8_t i = 0; i < 2; ++i) {
    mpuAddr = candidates[i];
    if (mpuReadRegs(0x75, &who, 1) && who != 0x00 && who != 0xFF) { found = true; break; }   // any chip that answers (clones return odd IDs)
  }
  if (!found) return false;
  mpuWriteReg(0x6B, 0x80);                     // reset the chip first (clears a half-started state)
  delay(100);
  if (!mpuWriteReg(0x6B, 0x01)) return false;  // wake device, use the stable gyro PLL clock
  delay(20);
  mpuWriteReg(0x1A, 0x03);  // low-pass filter
  mpuWriteReg(0x19, 0x09);  // 100 Hz sample divider
  mpuWriteReg(0x1B, 0x00);  // gyro +/-250 deg/s
  mpuWriteReg(0x1C, 0x00);  // accel +/-2g
  uint8_t test[14];
  return mpuReadRegs(0x3B, test, sizeof(test));
}

// median of the last 5 values: one bad sample (I2C glitch, bump) can never move the result
float median5(const float *v) {
  float t[5]; for (int i = 0; i < 5; ++i) t[i] = v[i];
  for (int i = 1; i < 5; ++i) { float k = t[i]; int j = i - 1; while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; --j; } t[j + 1] = k; }
  return t[2];
}

// v8.45: the old filter made the MPU look dead / fake:
//  * a jump of more than 12 deg was ignored for 6 samples, and after that the smoothing (median of 5 + 0.3 weight) moved the
//    needle only a little, so a real tilt of 30 deg took many seconds and the number seemed to "stand still";
//  * an all-zero / all-0xFF answer (chip asleep, loose wire) counted as a good read and the last angle was kept for ever.
// Now: a dead answer = failure (-> OFFLINE and automatic re-init), a frozen answer (identical bytes for 3 s) = failure,
// and every believable sample moves the angle at once (light smoothing only).
uint32_t mpuLastGoodMs = 0;
float mpuAx = NAN, mpuAy = NAN, mpuAz = NAN, mpuGx = NAN, mpuGy = NAN, mpuGz = NAN;   // v8.46: raw values shown on the dashboard
bool readMPU6500() {
  uint8_t b[14];
  if (!mpuReadRegs(0x3B, b, sizeof(b)) && !mpuReadRegs(0x3B, b, sizeof(b))) return false;   // bus problem -> counts as a failure
  // frozen-output check: a running sensor always has a little noise in the accel / gyro bytes
  static uint8_t prevB[14]; static uint8_t sameCnt = 0;
  if (memcmp(prevB, b, sizeof(b)) == 0) { if (sameCnt < 250) ++sameCnt; if (sameCnt >= 60) return false; }   // 60 identical reads (3 s at 50 ms) = chip stuck: keeps failing until the chip is re-initialised
  else sameCnt = 0;
  memcpy(prevB, b, sizeof(b));
  int16_t rawAx = (int16_t)((b[0] << 8) | b[1]);
  int16_t rawAy = (int16_t)((b[2] << 8) | b[3]);
  int16_t rawAz = (int16_t)((b[4] << 8) | b[5]);
  float ax = (rawAx / 16384.0f) * 9.80665f;
  float ay = (rawAy / 16384.0f) * 9.80665f;
  float az = (rawAz / 16384.0f) * 9.80665f;
  float mag = sqrt(ax * ax + ay * ay + az * az);
  mpuAx = rawAx / 16384.0f; mpuAy = rawAy / 16384.0f; mpuAz = rawAz / 16384.0f;
  mpuGx = (int16_t)((b[8] << 8) | b[9]) / 131.0f; mpuGy = (int16_t)((b[10] << 8) | b[11]) / 131.0f; mpuGz = (int16_t)((b[12] << 8) | b[13]) / 131.0f;
  if (mag < 2.0f) return false;                         // all zeros / all 0xFF: the chip is not really answering
  if (mag > 24.0f) return true;                         // hard knock (over 2.4 g): skip this sample, not a failure
  float pr = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI;
  float rr = atan2(ay, az) * 180.0f / PI;
  // Only a single huge jump (over 40 deg in 0.1 s) is treated as a glitch; it must repeat 3 times to be believed.
  static int jumpCnt = 0;
  if (!isnan(pitchRaw) && (fabsf(pr - pitchRaw) > 40.0f || fabsf(rr - rollRaw) > 40.0f)) {
    if (++jumpCnt < 3) return true;
  }
  jumpCnt = 0;
  if (isnan(pitchRaw) || isnan(rollRaw)) { pitchRaw = pr; rollRaw = rr; }
  else { pitchRaw = pitchRaw * 0.82f + pr * 0.18f; rollRaw = rollRaw * 0.82f + rr * 0.18f; }   // stronger low-pass: suppresses stationary MPU noise
  float np = pitchRaw - pitchOff, nr = rollRaw - rollOff;
  if (isnan(pitchDeg) || fabsf(np - pitchDeg) >= 0.8f) pitchDeg = np;   // 0.8 deg dead-band prevents stationary display jitter
  if (isnan(rollDeg)  || fabsf(nr - rollDeg)  >= 0.8f) rollDeg  = nr;
  mpuLastGoodMs = millis();
  return true;
}

// ============================================================
// MOTORS (L298N: direction on 4 GPIOs, speed via ESP32 PWM on EN)
// ============================================================
void motorPwmInit() {
  // no PWM: ENA and ENB are wired HIGH
}

void motorPwmWrite(int duty) {
  (void)duty;   // no PWM: speed is always full
}

void setMotorPins(bool leftForward, bool rightForward, int speedValue) {
  speedValue = battEff(speedValue);
  // Update encoder direction first so every pulse is counted with the right sign.
  leftDir = leftForward ? 1 : -1;
  rightDir = rightForward ? 1 : -1;

  const bool lf = cfgLeftInv ? !leftForward : leftForward;      // wheel wired the other way round -> /cfg?mli=1 or mri=1
  const bool rf = cfgRightInv ? !rightForward : rightForward;
  digitalWrite(MOTOR_IN1_PIN, lf ? HIGH : LOW);
  digitalWrite(MOTOR_IN2_PIN, lf ? LOW : HIGH);
  digitalWrite(MOTOR_IN3_PIN, rf ? HIGH : LOW);
  digitalWrite(MOTOR_IN4_PIN, rf ? LOW : HIGH);

  if (!motorsRunning && speedValue < 255) { motorPwmWrite(255); kickUntil = millis() + 140; }   // start-kick
  else motorPwmWrite(speedValue);
  motorsRunning = true;
}

void forwardMotors()  { currentMotorCommand = 'F'; setMotorPins(true, true, motorSpeed); }
void backwardMotors() { currentMotorCommand = 'B'; setMotorPins(false, false, motorSpeed); }
void turnLeft()       { currentMotorCommand = 'L'; if (cfgTurnSwap) setMotorPins(true, false, motorSpeed); else setMotorPins(false, true, motorSpeed); }
void turnRight()      { currentMotorCommand = 'R'; if (cfgTurnSwap) setMotorPins(false, true, motorSpeed); else setMotorPins(true, false, motorSpeed); }

void stopMotors() {
  lastStopMs = millis();
  currentMotorCommand = 'S';
  userCmd = 'S';
  motorsRunning = false;
  kickUntil = 0;
  motorPwmWrite(0);
  digitalWrite(MOTOR_IN1_PIN, LOW);
  digitalWrite(MOTOR_IN2_PIN, LOW);
  digitalWrite(MOTOR_IN3_PIN, LOW);
  digitalWrite(MOTOR_IN4_PIN, LOW);
  // leftDir/rightDir are kept so coasting pulses keep the right sign.
}

bool battBlocked() { return battCut && !(battOverrideUntil && (long)(millis() - battOverrideUntil) < 0); }
int battEff(int sp) { return (battLimit && sp > 150) ? 150 : sp; }   // slow mode when the battery is low

void battCheck() {   // called every 400 ms after the voltage read
  if (!HAS_VOLT1 || isnan(volt1) || volt1 < 1.0f) { battLimit = battCut = false; battLowSince = battCutSince = 0; return; }
  unsigned long now = millis();
  if (battLowV > 0 && volt1 < battLowV) { if (!battLowSince) battLowSince = now; if (now - battLowSince > 3000) battLimit = true; }
  else if (battLowV <= 0 || volt1 > battLowV + 0.3f) { battLowSince = 0; battLimit = false; }
  if (battCutV > 0 && volt1 < battCutV) { if (!battCutSince) battCutSince = now; if (now - battCutSince > 4000) battCut = true; }
  else if (battCutV <= 0 || volt1 > battCutV + 0.3f) { battCutSince = 0; battCut = false; }
  if (battBlocked() && currentMotorCommand != 'S') stopMotors();
}

// ============================================================
// BOARD RGB LED (WS2812 on LIGHT_PIN) = flash / light.  /light?mode=on|off|blink|sos&c=RRGGBB
// ============================================================
uint8_t lightR = 255, lightG = 255, lightB = 255, lightMode = 0, lightIdx = 0; int8_t lightLast = -1; unsigned long lightT = 0;
void lightRaw(uint8_t r, uint8_t g, uint8_t b) { neopixelWrite(LIGHT_PIN, (r * 80) / 255, (g * 80) / 255, (b * 80) / 255); }   // about 30% brightness: full white pulls ~60 mA and can brown out a weak supply
void lightShow(bool on) { if (lightLast == (on ? 1 : 0)) return; lightLast = on ? 1 : 0; if (on) lightRaw(lightR, lightG, lightB); else lightRaw(0, 0, 0); }
void lightService() {
  static const uint16_t SOS[18] = {200,200,200,200,200,600, 600,200,600,200,600,600, 200,200,200,200,200,1400};   // on,off,on,off... in ms
  if (lightMode == 2) { lightShow(((millis() / 400) % 2) == 0); }
  else if (lightMode == 3) {
    if (millis() - lightT >= SOS[lightIdx]) { lightT = millis(); lightIdx = (lightIdx + 1) % 18; }
    lightShow((lightIdx % 2) == 0);
  }
}
void handleLight() {
  if (server.hasArg("c")) {
    long v = strtol(server.arg("c").c_str(), nullptr, 16);
    lightR = (v >> 16) & 255; lightG = (v >> 8) & 255; lightB = v & 255;
    if (!lightR && !lightG && !lightB) { lightR = lightG = lightB = 255; }
  }
  String m = server.hasArg("mode") ? server.arg("mode") : String("off");
  lightLast = -1;
  if (m == "on") { lightMode = 1; lightShow(true); }
  else if (m == "blink") lightMode = 2;
  else if (m == "sos") { lightMode = 3; lightIdx = 0; lightT = millis(); }
  else { lightMode = 0; lightShow(false); }
  server.send(200, "text/plain", "OK");
}

bool frontBlocked() {   // true when a real echo in the front cone is closer than brakeCm (hold: 0.7 s while driving, 2 s while a sweep is running)
  if (!HAS_ULTRASONIC || !usOK) return false;
  unsigned long w = (scanEnabled && userCmd != 'F') ? 2000UL : 700UL;
  uint16_t m = frontNearMm(w);
  return m != UINT16_MAX && m < (uint16_t)(brakeCm * 10);
}

bool tiltTripped() {    // true only when pitch or roll stays above tiltLimitDeg for 0.4 s (a knock or shake does not count)
  static unsigned long since = 0;
  bool over = HAS_MPU && mpuOK && !isnan(pitchDeg) && !isnan(rollDeg) &&
              (fabsf(pitchDeg) > tiltLimitDeg || fabsf(rollDeg) > tiltLimitDeg);
  if (!over) { since = 0; return false; }
  if (since == 0) since = millis();
  return millis() - since >= 400;
}

void handleCommand(char c) {
  if (c != 'S' && battBlocked()) { stopMotors(); return; }
  if (c == 'F' && brakeOn && frontBlocked())    { stopMotors(); brakeHitMs = millis(); return; }
  if (c == 'F' && tiltGuardOn && tiltTripped()) { stopMotors(); tiltHitMs = millis(); return; }
  if (c == 'F' && gasBlocked()) { stopMotors(); gasHitMs = millis(); return; }
  if (c != 'S') { motorTimeoutMs = 450; userCmd = c; }   // v8.46: 450 ms (was 250): one late command no longer makes the motors stutter
  // Same command-to-motion mapping as the previous tested code.
  // Encoder sign follows the rover's real motion: forward = +, reverse = -.
  // v8.41: bodies swapped (F<->R, B<->L). Measured on the rover: the old F button turned right, R drove forward, B turned left, L drove backward.
  if (c == 'F')      { lastMotorCommand = millis(); backwardMotors(); leftDir = 1;  rightDir = 1;  }
  else if (c == 'B') { lastMotorCommand = millis(); forwardMotors();  leftDir = -1; rightDir = -1; }
  // v8.45: LEFT / RIGHT were reversed on the real rover (LEFT button turned right). The two bodies are swapped here.
  else if (c == 'L') { lastMotorCommand = millis(); turnLeft();       leftDir = -1; rightDir = 1;  }
  else if (c == 'R') { lastMotorCommand = millis(); turnRight();      leftDir = 1;  rightDir = -1; }
  else if (c == 'S') { stopMotors(); }
}

// ============================================================
// ENCODERS
// ============================================================
void IRAM_ATTR leftEncoderISR() {
  if (!encEnabled) return;
  unsigned long now = micros();
  if ((unsigned long)(now - lastLeftPulseUs) >= ENCODER_MIN_INTERVAL_US) {
    leftCount += leftDir;
    leftSeen = true;
    lastLeftPulseUs = now;
  }
}

void IRAM_ATTR rightEncoderISR() {
  if (!encEnabled) return;
  unsigned long now = micros();
  if ((unsigned long)(now - lastRightPulseUs) >= ENCODER_MIN_INTERVAL_US) {
    rightCount += rightDir;
    rightSeen = true;
    lastRightPulseUs = now;
  }
}

// ============================================================
// ULTRASONIC + SCANNING SERVO
// ============================================================
volatile uint32_t usPings = 0, usRises = 0, usEchoes = 0;   // v8.46: shown on /health
unsigned long lastRiseMs = 0, prevRiseMs = 0;   // moments when the ECHO line answered a trigger

// v8.40: ECHO edges are time-stamped by an interrupt, so a task switch (the camera JPEG task shares this core) cannot stretch
// the measured pulse any more. Before, every 1 ms taken from the busy-wait added about 17 cm: random wrong distances.
volatile uint32_t usRiseUs = 0, usFallUs = 0;
volatile bool usHaveRise = false, usHaveFall = false;
void IRAM_ATTR usEchoISR() {
  uint32_t t = (uint32_t)micros();
  if (gpio_get_level((gpio_num_t)US_ECHO_PIN)) { if (!usHaveRise) { usRiseUs = t; usHaveRise = true; } }
  else if (usHaveRise && !usHaveFall) { usFallUs = t; usHaveFall = true; }
}

bool measureDistance() {
  // A working HC-SR04 ALWAYS raises ECHO after a trigger (short = object, 38 ms = nothing in range).
  // No rising edge at all = no sensor. That is how 'no object' is told apart from 'sensor missing'.
  usSkipped = false;
  if (digitalRead(US_ECHO_PIN) == HIGH) { usSkipped = true; return false; }     // previous long pulse still running: skip this cycle
  usHaveRise = false; usHaveFall = false;
  digitalWrite(US_TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(US_TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG_PIN, LOW);
  usPings++;

  unsigned long t0 = micros();
  while (!usHaveRise) {
    if (micros() - t0 > 3000UL) { distanceMm = UINT16_MAX; return false; }      // sensor did not answer
    delayMicroseconds(20);
  }
  unsigned long rise = usRiseUs; usRises++;
  prevRiseMs = lastRiseMs; lastRiseMs = millis();
  while (!usHaveFall) {
    if (micros() - rise > US_TIMEOUT_US + 2000UL) { distanceMm = UINT16_MAX; return false; }   // nothing in range
    delay(1);   // give the CPU to other tasks while the echo travels: the timing comes from the interrupt, not from this loop
  }
  unsigned long dur = usFallUs - usRiseUs;
  if (dur > US_TIMEOUT_US) { distanceMm = UINT16_MAX; return false; }
  float soundMs = 331.3f + 0.606f * (isnan(temperatureC) ? 20.0f : constrain(temperatureC, -10.0f, 60.0f));   // speed of sound from the DHT11
  unsigned long mm = (unsigned long)((float)dur * soundMs / 2000.0f);
  if (mm < 20) { if (dur < 60) { distanceMm = UINT16_MAX; return false; } mm = 20; }   // a real echo this short = an obstacle touching the sensor
  if (mm > 4000) { distanceMm = UINT16_MAX; return false; }
  distanceMm = (uint16_t)mm; usEchoes++;
  prevValidEcho = lastValidEcho;
  lastValidEcho = millis();
  return true;
}

void updateScanner() {
  unsigned long stepMs = (usEverAlive || usOK || !HAS_ULTRASONIC) ? SCAN_STEP_MS : 500UL;   // no sonar yet: probe every 0.5 s only
  if (millis() - lastScanStep < stepMs) return;
  lastScanStep = millis();

#if HAS_ULTRASONIC
  measureDistance();
  // v8.50: an object was seen one step ago but this ping got no echo (sparse echoes while the servo sweeps): ping once more before giving up.
  if (!usSkipped && distanceMm == UINT16_MAX && rawH[0] != UINT16_MAX) measureDistance();
  if (!usSkipped && distanceMm != UINT16_MAX && scanAngle >= 55 && scanAngle <= 125) frontPush(distanceMm);   // raw echo, before the median filter
  if (!usSkipped) {   // median of the last 3 readings: single noise spikes are removed
    rawH[3] = rawH[2]; rawH[2] = rawH[1]; rawH[1] = rawH[0]; rawH[0] = distanceMm;
    uint16_t a = rawH[0];
    // v8.50: the old filter (median of 3) threw an object away when only 1 of 3 pings echoed, so the radar never showed RED even though
    // OBJECT DISTANCE (FRONT) saw it. Now an object counts when 2 of the last 4 pings echoed (a single stray echo is still ignored).
    uint16_t v[4]; int nv = 0;
    for (int i = 0; i < 4; ++i) if (rawH[i] != UINT16_MAX) v[nv++] = rawH[i];
    if (nv >= 2) {
      for (int i = 1; i < nv; ++i) { uint16_t k = v[i]; int j = i - 1; while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; --j; } v[j + 1] = k; }
      distanceMm = v[nv / 2];
    } else distanceMm = UINT16_MAX;
    if (!scanEnabled) {   // v8.41: servo parked = same direction every time, so a median of 5 is cleaner than 3
      for (int i = 4; i > 0; --i) rawP[i] = rawP[i - 1];
      rawP[0] = a;
      uint16_t t[5]; for (int i = 0; i < 5; ++i) t[i] = rawP[i];
      for (int i = 1; i < 5; ++i) { uint16_t k = t[i]; int j = i - 1; while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; --j; } t[j + 1] = k; }
      if (t[2] != UINT16_MAX) distanceMm = t[2];
    }
  }
#else
  distanceMm = UINT16_MAX;
#endif
  sampleAngle = scanAngle;
  // The sensor counts as alive only after at least two real echoes close together,
  // so a floating pin or a single noise pulse can never show up as data.
  if (usEverAlive) usOK = HAS_ULTRASONIC && (lastRiseMs != 0) && (millis() - lastRiseMs < US_ALIVE_HOLD_MS);
  else usOK = HAS_ULTRASONIC && (prevRiseMs != 0) &&
              (millis() - lastRiseMs < US_VALID_HOLD_MS) &&
              (lastRiseMs - prevRiseMs < US_VALID_HOLD_MS);

  if (usOK) usEverAlive = true;

  // Echoes and 'nothing there' results both go into the radar log (so a cleared spot turns green again).
  if (usOK) {
    scanLog[scanLogHead] = { (uint8_t)sampleAngle, distanceMm, millis() };
    scanLogHead = (scanLogHead + 1) % SCAN_LOG_SIZE;
    if (scanLogCount < SCAN_LOG_SIZE) scanLogCount++;
  }

  if (scanEnabled && HAS_SCAN_SERVO && brakeOn && userCmd == 'F') {
    // driving forward with AUTO BRAKE: look straight ahead instead of sweeping
    if (scanAngle != 90) { scanAngle = 90; servoWrite(SCAN_SERVO_PIN, SCAN_LEDC_CH, scanAngle); }
  } else if (scanEnabled && HAS_SCAN_SERVO) {
    scanAngle += scanDir * SCAN_STEP_DEG;
    if (scanAngle >= SCAN_MAX_ANGLE) { scanAngle = SCAN_MAX_ANGLE; scanDir = -1; }
    else if (scanAngle <= SCAN_MIN_ANGLE) { scanAngle = SCAN_MIN_ANGLE; scanDir = 1; }
    servoWrite(SCAN_SERVO_PIN, SCAN_LEDC_CH, scanAngle);
  }
  // When the scan is OFF the servo stays parked at 90 degrees and the sensor keeps
  // measuring the distance straight ahead.
}

// ============================================================
// FIXED SENSORS
// ============================================================
void readFixedSensors() {
#if HAS_DHT
  static unsigned long lastDht = 0;
  if (dhtOK || millis() - lastDht >= 5000) {
    lastDht = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    static int dhtFails = 0;
    if (!isnan(t) && !isnan(h)) {
      temperatureC = t; humidityPct = h; dhtOK = true; dhtFails = 0;
    } else if (++dhtFails >= 5) {          // one bad read (WiFi interrupt, timing) no longer shows OFFLINE
      temperatureC = NAN; humidityPct = NAN; dhtOK = false; dhtFails = 0;
    }
  }
#else
  temperatureC = NAN; humidityPct = NAN; dhtOK = false;
#endif

#if HAS_MQ6
  // MQ-6: average of 16 reads (12-bit ADC -> 0-1023 scale). Below GAS_MIN_VALID_MV = wire missing.
  // v8.46: v8.45 left the internal pull-down (about 45k) permanently ON while measuring. The MQ-6 output is high impedance, so the
  // pull-down crushed the reading (about 4-5 instead of about 300). The pin is now FLOATING (no pull) for the measurement, exactly
  // like the numbers that were right before; the 1k divider resistor to GND already makes a missing sensor read about 0 V.
  // Averaging is 32 samples, 'connected' needs 30 mV, and the sensor goes OFFLINE only after about 30 s without signal.
  uint32_t gasMv = 0, gasSum = 0; bool gasFresh = false;
  gpio_set_pull_mode((gpio_num_t)MQ6_PIN, GPIO_FLOATING);
  analogReadMilliVolts(MQ6_PIN);                                  // dummy read: lets the ADC input settle
  for (int i = 0; i < 32; ++i) { gasMv += analogReadMilliVolts(MQ6_PIN); gasSum += analogRead(MQ6_PIN); delayMicroseconds(200); }
  gasMv /= 32; gasSum /= 32;
  if (gasMv >= GAS_MIN_VALID_MV) gasFresh = true;
  static float gasEma = -1; static bool gasOn = false; static int gasLow = 0;
  if (gasFresh) { gasOn = true; gasLow = 0; }
  else if (gasOn && ++gasLow >= 30) { gasOn = false; gasLow = 0; }   // OFFLINE only after about 30 s with no signal
  if (!gasOn) { gasRaw = -1; gasEma = -1; }
  else if (gasFresh) {
    float g = (float)(gasSum >> 2);
    gasEma = (gasEma < 0) ? g : gasEma * 0.7f + g * 0.3f;   // smoothing: stops HIGH/MEDIUM/LOW flicker
    gasRaw = (int)gasEma;
  }
#else
  gasRaw = -1;
#endif

#if !HAS_MPU
  mpuOK = false;
#endif
  if (!mpuOK) { pitchDeg = rollDeg = NAN; pitchRaw = rollRaw = NAN; }
}

// ============================================================
// VOLTAGE SENSORS
// ============================================================
float readVoltage(int pin) {
  gpio_set_pull_mode((gpio_num_t)pin, GPIO_PULLDOWN_ONLY);       // 1) is anything connected? an unplugged pin falls to 0 V
  delay(2);
  uint32_t sum = 0;
  for (int i = 0; i < 8; ++i) { sum += analogReadMilliVolts(pin); delayMicroseconds(100); }
  if (sum / 8 < 60) return 0.0f;                                  //    nothing connected -> shown as NO INPUT
  gpio_set_pull_mode((gpio_num_t)pin, GPIO_FLOATING);            // 2) real measurement: only the module's own 5:1 divider, no extra load
  delay(2);
  analogReadMilliVolts(pin);                                      //    dummy read: lets the ADC input settle (the module output is ~6k, a high source impedance)
  float g[5];
  for (int k = 0; k < 5; ++k) {                                   //    5 averages of 16 slow samples; the MIDDLE one is used, so a noise burst cannot move it
    uint32_t s2 = 0;
    for (int i = 0; i < 10; ++i) { s2 += analogReadMilliVolts(pin); delayMicroseconds(200); }   // v8.46: 10 x 200 us (was 16 x 300): less blocking, still median of 5
    g[k] = s2 / 10.0f;
  }
  for (int i = 1; i < 5; ++i) { float v = g[i]; int j = i - 1; while (j >= 0 && g[j] > v) { g[j + 1] = g[j]; --j; } g[j + 1] = v; }
  return g[2] / 1000.0f * VOLT_DIVIDER_RATIO;
}

void readVoltages() {
#if HAS_VOLT1
  float a = readVoltage(VOLT1_PIN); if (a > 0.3f) a = a * VOLT1_CAL + VOLT1_OFF;
  volt1 = (a >= VOLT_MIN_VALID) ? a : NAN;   // NAN = no input / not connected
#else
  volt1 = NAN;
#endif
#if HAS_VOLT2
  float b = readVoltage(VOLT2_PIN); if (b > 0.3f) b = b * VOLT2_CAL + VOLT2_OFF;
  volt2 = (b >= VOLT_MIN_VALID) ? b : NAN;
#else
  volt2 = NAN;
#endif
}

// ============================================================
// CAMERA
// ============================================================
bool initCameraCore() {
  camera_config_t config;
  memset(&config, 0, sizeof(config));          // no random leftovers in the config
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.sccb_i2c_port = 1;   // camera SCCB on I2C port 1, Wire (MPU6500) keeps port 0
  config.pixel_format = PIXFORMAT_JPEG;
  config.jpeg_buffer_size = 0;
  config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;

  // Try the best setup first, then smaller / slower ones, so a marginal board still starts.
  struct CamTry { framesize_t fs; int q; int fbn; int xclk; int fsIdx; };
  const CamTry tries[3] = {
    { FRAMESIZE_QVGA, 14, psramFound() ? 2 : 1, 10000000, 0 },   // 10 MHz clock: less current + less radio noise than 20 MHz   // small + fast: no lag
    { FRAMESIZE_QVGA, 16, 1, 10000000, 0 },
    { FRAMESIZE_QVGA, 16, 1, 8000000, 0 }
  };
  esp_err_t err = ESP_FAIL;
  camSoftJpeg = false;
  if (!CAMERA_TRY_JPEG) err = ESP_ERR_NOT_SUPPORTED;
  for (int i = 0; CAMERA_TRY_JPEG && i < 3; ++i) {
    config.pixel_format = PIXFORMAT_JPEG;
    config.xclk_freq_hz = tries[i].xclk;
    config.frame_size = tries[i].fs;
    config.jpeg_quality = tries[i].q;
    config.fb_count = tries[i].fbn;
    config.grab_mode = (psramFound() && tries[i].fbn > 1) ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
    err = esp_camera_init(&config);
    if (err == ESP_OK) { camFs = tries[i].fsIdx; camQ = tries[i].q; break; }
    esp_camera_deinit();
    delay(150);
    if (err == ESP_ERR_NOT_SUPPORTED) break;   // sensor has no JPEG at all: smaller sizes will not help
  }
  // v8.49: this GC2145 has no hardware JPEG (0x106). From here on the camera is started EXACTLY like cam_wifi_test3.ino:
  // RGB565, QVGA 320x240, ONE frame buffer in PSRAM, 10 MHz clock (second try: 6 MHz), JPEG made in software by camMakeJpeg().
  // No bigger sizes, no frame-size fall-backs: the small picture is the one that never stalled.
  if (err != ESP_OK && psramFound()) {
    const int clocks[2] = { CAM_XCLK_HZ, 6000000 };
    for (int i = 0; i < 2; ++i) {
      config.pixel_format = PIXFORMAT_RGB565;
      config.xclk_freq_hz = clocks[i];
      config.frame_size = FRAMESIZE_QVGA;
      config.jpeg_quality = 12;
      config.fb_count = 1;
      config.fb_location = CAMERA_FB_IN_PSRAM;
      config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
      err = esp_camera_init(&config);
      if (err == ESP_OK) { camSoftJpeg = true; camFs = 0; break; }
      esp_camera_deinit();
      delay(150);
    }
  }
  camInitErr = (err == ESP_OK) ? 0 : (int)err;   // shown on the dashboard if the camera does not start
  if (err != ESP_OK) return false;

  sensor_t *s = esp_camera_sensor_get();
  if (s) {
    // Identify the sensor and apply its recommended start-up values.
    camPid = s->id.PID;
    if (s->id.PID == OV3660_PID) {
      camName = "OV3660 3MP";
      // OV3660 starts flipped and over-saturated (Espressif CameraWebServer values)
      camVflip = 1;
      s->set_vflip(s, 1);
      s->set_brightness(s, 1);
      s->set_saturation(s, -2);
      s->set_contrast(s, 0);
    } else {
      camName = (s->id.PID == OV5640_PID) ? "OV5640 5MP" : (s->id.PID == OV2640_PID) ? "OV2640 2MP" : (s->id.PID == 0x2145) ? "GC2145 2MP" : "camera";
      s->set_brightness(s, 0);
      s->set_contrast(s, 1);      // v8.41: a little more contrast = clearer edges
      s->set_saturation(s, 1);
    }
#if CAM_EXTRA_TUNING
    // Picture-quality tuning (each call is skipped if this camera model does not support it)
    if (s->set_whitebal)      s->set_whitebal(s, 1);
    if (s->set_awb_gain)      s->set_awb_gain(s, 1);
    if (s->set_exposure_ctrl) s->set_exposure_ctrl(s, 1);
    if (s->set_gain_ctrl)     s->set_gain_ctrl(s, 1);
    if (s->set_aec2)          s->set_aec2(s, 1);
    if (s->set_lenc)          s->set_lenc(s, 1);
    if (s->set_bpc)           s->set_bpc(s, 1);
    if (s->set_wpc)           s->set_wpc(s, 1);
    if (s->set_raw_gma)       s->set_raw_gma(s, 1);
    if (s->set_dcw)           s->set_dcw(s, 1);
    if (s->set_sharpness)     s->set_sharpness(s, 2);
#endif
  }
  return true;
}

bool initCamera() {
  delay(300);                 // let the supply settle before the sensor is powered up
  return initCameraCore();
}

SemaphoreHandle_t camMux = NULL;          // lock for esp_camera_* calls (capture task, /camset, re-init, memory guard)
SemaphoreHandle_t camJpgMux = NULL;       // lock for the newest-JPEG buffer
volatile bool camSleeping = false, camWaking = false;   // v8.44: camera switched off because nobody asked for a picture / being woken up
volatile bool camReinitReq = false;       // /camreinit only sets this; camTask does the slow re-init
volatile bool camGuardTripped = false;    // memory guard switched the camera off (declared here because sendCamera() reads it)
uint8_t *camLastJpg = NULL;               // newest finished JPEG: made by camCapTask, only COPIED by the web handlers
size_t camLastLen = 0;
volatile uint32_t camLastMs = 0, camFrames = 0, camFails = 0, camGetStartMs = 0;
volatile uint32_t camLastReqMs = 0;       // v8.40: when a picture was last requested; the capture task sleeps if this is older than 3 s
volatile bool camInGet = false;           // true while camCapTask waits inside esp_camera_fb_get()

// One camera frame -> JPEG (hardware JPEG is copied, RGB565 is converted in software). The caller frees *out.
static bool camMakeJpeg(camera_fb_t *fb, uint8_t **out, size_t *len) {
  *out = NULL; *len = 0;
  if (fb->format == PIXFORMAT_JPEG) {
    *out = (uint8_t *)malloc(fb->len);
    if (!*out) return false;
    memcpy(*out, fb->buf, fb->len); *len = fb->len;
    return true;
  }
  // v8.49: the same call as the test sketch: whole QVGA frame, JPEG quality 12 (small file = little WiFi load, fast to make).
  bool ok = frame2jpg(fb, CAM_JPEG_Q, out, len);
  return ok && *out;
}

// v8.48: the camera is started / restarted HERE (core 1), exactly like the test sketch that ran for minutes without a stall.
// Before, camTask (core 0, busy with WiFi) started it, so the camera interrupt lived on the WiFi core.
static void camDoReinit() {
  camReinitReq = false;
  camReady = false; esp_camera_deinit(); camReady = initCamera();
  if (!camReady) { vTaskDelay(pdMS_TO_TICKS(600)); esp_camera_deinit(); camReady = initCamera(); }   // first try after power-up often fails (0x1): retry once by itself
  camSleeping = false; camWaking = false; camLastReqMs = millis(); camInitTryMs = millis();
  if (camReady) camLastMs = 0;
}

// The camera is read ONLY here, about 8 times a second. Web requests never touch the camera (same design as the test sketch
// that ran 4+ minutes without a failed frame), so a slow or stuck camera can no longer freeze the web server.
void camCapTask(void *arg) {
  for (;;) {
    if (camReinitReq && camMux && xSemaphoreTake(camMux, pdMS_TO_TICKS(500)) == pdTRUE) { camDoReinit(); xSemaphoreGive(camMux); }
    if (!camReady || !camMux) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
    // v8.49: no more 'nobody is watching' sleep: the camera captures all the time at a steady pace, exactly like the test sketch
    if (xSemaphoreTake(camMux, pdMS_TO_TICKS(300)) != pdTRUE) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
    uint8_t *jpg = NULL; size_t len = 0; bool ok = false;
    if (camReady) {
      camGetStartMs = millis(); camInGet = true;
      camera_fb_t *fb = esp_camera_fb_get();   // can wait forever if the sensor stops sending frames: camTask restarts the board after 10 s
      camInGet = false;
      if (fb) { ok = camMakeJpeg(fb, &jpg, &len); esp_camera_fb_return(fb); }
    }
    xSemaphoreGive(camMux);
    if (ok) {
      xSemaphoreTake(camJpgMux, portMAX_DELAY);
      if (camLastJpg) free(camLastJpg);
      camLastJpg = jpg; camLastLen = len; camLastMs = millis(); camFrames++;
      xSemaphoreGive(camJpgMux);
    } else { camFails++; vTaskDelay(pdMS_TO_TICKS(100)); }
    // v8.45: at most about 8 pictures per second. Taking them back to back (15 ms pause) kept this core busy with JPEG work and
    // the WiFi link full of pictures, so the /data answers (sensors) arrived late or not at all -> the dashboard showed every
    // sensor OFFLINE for 10+ s whenever the camera was running hard.
    vTaskDelay(pdMS_TO_TICKS(120));   // same pace as the stable test sketch
  }
}

// Web side: copy the newest JPEG and send it. No camera call, no waiting for the camera.
void sendCamera(WebServer &srv, uint32_t waitMs = 0) {
  // v8.45: a camera that is not running is started by the FIRST picture request (page open) and, if the start failed or the
  // memory guard stopped it, tried again every 4 s while somebody is looking. Before, CAMERA_AUTOSTART 0 left the camera
  // switched off at power-up and nothing ever started it until the Retry button was pressed.
  if (!camReady) {
    camLastReqMs = millis();
    bool lowMem = camGuardTripped && ESP.getFreeHeap() < 70000;
    if (!camWaking && !lowMem && (camSleeping || camInitTryMs == 0 || millis() - camInitTryMs > 4000UL)) { camWaking = true; camReinitReq = true; }
    srv.send(503, "text/plain", camWaking ? "CAMERA WAKING" : "CAMERA NOT READY"); return;
  }
  // v8.40: the first request after an idle period wakes the capture task and waits briefly for a FRESH frame.
  unsigned long t0 = millis();
  bool wasIdle = (t0 - camLastReqMs) > 3000UL;
  camLastReqMs = t0;
  if (waitMs == 0) waitMs = 1200;
  uint8_t *copy = NULL; size_t len = 0;
  for (;;) {
    xSemaphoreTake(camJpgMux, portMAX_DELAY);
    bool fresh = camLastJpg && camLastLen && (wasIdle ? ((int32_t)(camLastMs - (uint32_t)t0) >= 0) : (millis() - camLastMs < 5000));
    if (fresh) {
      copy = (uint8_t *)malloc(camLastLen);
      if (copy) { memcpy(copy, camLastJpg, camLastLen); len = camLastLen; }
    }
    xSemaphoreGive(camJpgMux);
    if (copy || millis() - t0 >= waitMs) break;
    vTaskDelay(pdMS_TO_TICKS(25));
  }
  if (!copy) { srv.send(503, "text/plain", "NO FRAME YET"); return; }
  srv.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
  srv.sendHeader("Pragma", "no-cache");
  srv.setContentLength(len);
  srv.send(200, "image/jpeg", "");
  WiFiClient client = srv.client();
  client.write(copy, len);
  free(copy);
}

void handleCamera() { sendCamera(server, 150); }   // port 80: give up fast, never block the dashboard

// Camera on port 81, served by its own task (core 0), with CORS so the dashboard page can show it.
void handleCamera81() {
  camServer.sendHeader("Access-Control-Allow-Origin", "*");
  sendCamera(camServer);
}
void camTask(void *arg) {
  vTaskDelay(pdMS_TO_TICKS(4000));            // let WiFi + the dashboard settle first (camera start draws a current spike)
#if CAMERA_AUTOSTART
  camReinitReq = true;   // v8.49: camCapTask (core 1, like the test sketch) starts the camera by itself: no browser needed
#endif
  camLastReqMs = millis();
  camServer.on("/camera", HTTP_GET, handleCamera81);
  camServer.begin();
  for (;;) {
    camServer.handleClient();
    if (camSrvRestart) { camSrvRestart = false; camServer.close(); camServer.begin(); }   // v8.45 web watchdog
    static unsigned long lastGuard = 0;                    // memory guard: if free internal RAM falls under 30 KB, stop the camera to save the web server
    if (millis() - lastGuard > 2000) {
      lastGuard = millis();
      if (camReady && ESP.getFreeHeap() < 30000 && xSemaphoreTake(camMux, pdMS_TO_TICKS(2000)) == pdTRUE) {
        camReady = false; esp_camera_deinit(); camGuardTripped = true; camGuardMs = millis(); xSemaphoreGive(camMux);
      }
      if (camGuardTripped && !camReady && millis() - camGuardMs > 6000UL && ESP.getFreeHeap() > 70000) camGuardTripped = false;   // v8.45: memory is back: the next picture request starts the camera again
    }
#if CAM_STALL_RESTART
    // v8.45: 10 s -> 25 s. A whole-board restart takes every sensor and the WiFi link down, so it is only the last resort.
    if (camReady && camInGet && millis() - camGetStartMs > 25000) ESP.restart();   // camera stopped sending frames: reboot instead of freezing
#endif
    // v8.44 POWER: no picture requested for 45 s -> camera OFF (sensor, clock and DMA draw about 100 mA even when the picture is not used).
#if CAM_AUTO_SLEEP_MS
    if (camReady && !camInGet && !camReinitReq && millis() - camLastReqMs > (unsigned long)CAM_AUTO_SLEEP_MS && xSemaphoreTake(camMux, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (camReady && millis() - camLastReqMs > (unsigned long)CAM_AUTO_SLEEP_MS) { camReady = false; esp_camera_deinit(); camSleeping = true; }
      xSemaphoreGive(camMux);
    }
#endif
    // v8.46 self-heal: somebody is watching but no new picture for 7 s (or none since start-up) -> restart ONLY the camera, not the board.
    if (camReady && !camInGet && !camReinitReq) {
      uint32_t ref = camLastMs ? camLastMs : camInitTryMs;
      if (ref && millis() - ref > 7000UL) { camReinitReq = true; camLastMs = 0; camInitTryMs = millis(); }   // v8.49: restart only the camera, same size (no size change any more)
    }
    // (the camera restart itself now runs in camCapTask, see camDoReinit)
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// Non-blocking single-frame endpoint.
void handleStream() {
  handleCamera();
}

// ============================================================
// WEB HANDLERS
// ============================================================
void handleMotor() {
  String cmd = server.arg("cmd");
  cmd.toUpperCase();

  if (cmd == "F" || cmd == "B" || cmd == "L" || cmd == "R" || cmd == "S") {
    handleCommand(cmd[0]);
    server.send(200, "text/plain", "OK");
  } else {
    server.send(400, "text/plain", "INVALID MOTOR COMMAND");
  }
}

// v8.46: the buttons have their OWN web server (port 82, own task). WebServer serves ONE connection at a time, and a browser's idle
// 'spare' connection or a slow /data reply on port 80 made every button wait. Now FORWARD / LEFT / RIGHT / BACKWARD / STOP never queue
// behind the sensor page or the camera.
WebServer ctlServer(82);
void handleMotor82() {
  ctlServer.sendHeader("Access-Control-Allow-Origin", "*");
  String cmd = ctlServer.arg("cmd"); cmd.toUpperCase();
  if (cmd == "F" || cmd == "B" || cmd == "L" || cmd == "R" || cmd == "S") { handleCommand(cmd[0]); ctlServer.send(200, "text/plain", "OK"); }
  else ctlServer.send(400, "text/plain", "INVALID MOTOR COMMAND");
}
void ctlTask(void *arg) {
  ctlServer.on("/motor", HTTP_GET, handleMotor82);
  ctlServer.begin();
  for (;;) { ctlServer.handleClient(); vTaskDelay(pdMS_TO_TICKS(2)); }
}

void handleMotorTest() {
  // /mtest?m=AF|AB|BF|BB : ONE L298N channel (A = IN1/IN2, B = IN3/IN4) for 1.5 s at full power.
  // F = the pin polarity used by the dashboard FORWARD button, B = the one used by BACKWARD.
  String m = server.arg("m"); m.toUpperCase();
  int a = 0, b = 0;
  if (m == "AF") a = 1; else if (m == "AB") a = -1; else if (m == "BF") b = 1; else if (m == "BB") b = -1;
  else { server.send(400, "text/plain", "USE m=AF, AB, BF or BB"); return; }
  stopMotors();
  digitalWrite(MOTOR_IN1_PIN, a < 0 ? HIGH : LOW);
  digitalWrite(MOTOR_IN2_PIN, a > 0 ? HIGH : LOW);
  digitalWrite(MOTOR_IN3_PIN, b > 0 ? HIGH : LOW);
  digitalWrite(MOTOR_IN4_PIN, b < 0 ? HIGH : LOW);
  currentMotorCommand = 'T'; userCmd = 'T'; motorsRunning = true;
  lastMotorCommand = millis(); motorTimeoutMs = 1500;
  motorPwmWrite(255);
  int pin = m == "AF" ? MOTOR_IN2_PIN : m == "AB" ? MOTOR_IN1_PIN : m == "BF" ? MOTOR_IN3_PIN : MOTOR_IN4_PIN;
  server.send(200, "text/plain", "Test " + m + ": GPIO" + String(pin) + " HIGH, EN wired HIGH (no PWM), 1.5 s");
}

void handleServoTest() {
  // /servotest?s=pan|tilt|scan : moves the servo -30 / +30 degrees and back.
  String sv = server.arg("s"); sv.toLowerCase();
  int pin, ch, base, gp;
  if (sv == "pan")       { pin = PAN_SERVO_PIN;  ch = PAN_LEDC_CH;  base = panAngle;  gp = PAN_SERVO_PIN; }
  else if (sv == "tilt") { pin = TILT_SERVO_PIN; ch = TILT_LEDC_CH; base = tiltAngle; gp = TILT_SERVO_PIN; }
  else if (sv == "scan" && HAS_SCAN_SERVO) {
    if (!scanServoAttached) { servoAttach(SCAN_SERVO_PIN, SCAN_LEDC_CH); scanServoAttached = true; }
    pin = SCAN_SERVO_PIN; ch = SCAN_LEDC_CH; base = 90; gp = SCAN_SERVO_PIN;
  } else { server.send(400, "text/plain", "USE s=pan, tilt or scan"); return; }
  RELEASE_USB_PAD();
  int lo = constrain(base - 30, 0, 180), hi = constrain(base + 30, 0, 180);
  servoWrite(pin, ch, lo);   delay(450);
  servoWrite(pin, ch, hi);   delay(450);
  servoWrite(pin, ch, base); delay(250);
  server.send(200, "text/plain", "Servo " + sv + " (signal GPIO" + String(gp) + ") moved. If it did not move: check signal wire, servo 5V supply and common GND.");
}

void handleScanCfg() {
  // /scancfg?ms=60&min=15&max=165
  if (server.hasArg("ms"))  SCAN_STEP_MS = constrain(server.arg("ms").toInt(), 30, 200);
  if (server.hasArg("min")) SCAN_MIN_ANGLE = constrain(server.arg("min").toInt(), 0, 80);
  if (server.hasArg("max")) SCAN_MAX_ANGLE = constrain(server.arg("max").toInt(), 100, 180);
  if (scanAngle < SCAN_MIN_ANGLE) scanAngle = SCAN_MIN_ANGLE;
  if (scanAngle > SCAN_MAX_ANGLE) scanAngle = SCAN_MAX_ANGLE;
  server.send(200, "text/plain", "OK");
}

void handleBatt() {
  // /batt?low=7.2&cut=6.6   (volts, 0 = off)   /batt?override=1 : drive anyway for 60 s
  if (server.hasArg("low")) { battLowV = constrain(server.arg("low").toFloat(), 0.0f, 60.0f); prefs.putFloat("bl", battLowV); }
  if (server.hasArg("cut")) { battCutV = constrain(server.arg("cut").toFloat(), 0.0f, 60.0f); prefs.putFloat("bc", battCutV); }
  if (server.hasArg("override") && server.arg("override").toInt()) battOverrideUntil = millis() + 60000UL;
  server.send(200, "text/plain", "OK");
}

void handleSafety() {
  // /safety?brake=1&cm=25&tilt=1&lim=35
  if (server.hasArg("brake")) brakeOn = server.arg("brake").toInt() != 0;
  if (server.hasArg("cm"))    brakeCm = constrain(server.arg("cm").toInt(), 10, 150);
  if (server.hasArg("tilt"))  tiltGuardOn = server.arg("tilt").toInt() != 0;
  if (server.hasArg("lim"))   tiltLimitDeg = constrain(server.arg("lim").toInt(), 15, 80);
  if (server.hasArg("gas"))   gasGateOn = server.arg("gas").toInt() != 0;
  if (server.hasArg("glim"))  gasGateRaw = constrain(server.arg("glim").toInt(), 50, 1000);
  server.send(200, "text/plain", "OK");
}

void handleI2C() {
  // Open http://192.168.4.1/i2c : shows the SDA/SCL line levels and every device that answers.
  String h = "SDA (GPIO" + String(I2C_SDA_PIN) + ") level = " + String(gpio_get_level((gpio_num_t)I2C_SDA_PIN)) +
             "   SCL (GPIO" + String(I2C_SCL_PIN) + ") level = " + String(gpio_get_level((gpio_num_t)I2C_SCL_PIN)) +
             "   (both must be 1 when idle)\n";
  int n = 0;
  if (i2cMux) xSemaphoreTake(i2cMux, portMAX_DELAY);
  for (uint8_t a = 1; a < 127; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { h += "device answered at 0x" + String(a, HEX) + "\n"; ++n; }
  }
  if (i2cMux) xSemaphoreGive(i2cMux);
  if (!n) h += "NO device answered: check SDA/SCL wires, 3.3V and GND of the MPU\n";
  uint8_t keep = mpuAddr, who = 0;
  for (uint8_t a = 0x68; a <= 0x69; ++a) {
    mpuAddr = a;
    if (mpuReadRegs(0x75, &who, 1)) h += "WHO_AM_I at 0x" + String(a, HEX) + " = 0x" + String(who, HEX) + "\n";
  }
  mpuAddr = keep;
  h += String("mpuOK = ") + (mpuOK ? "true" : "false") + "\n";
  server.send(200, "text/plain", h);
}

void handleLevel() {
  // Put the rover on flat ground and open /level (the SET LEVEL button does this): the current tilt becomes 0 / 0.
  if (server.hasArg("reset")) { pitchOff = 0; rollOff = 0; }
  else if (!isnan(pitchRaw) && !isnan(rollRaw)) { pitchOff = pitchRaw; rollOff = rollRaw; }
  else { server.send(200, "text/plain", "MPU not ready, try again"); return; }
  prefs.putFloat("po", pitchOff); prefs.putFloat("ro", rollOff);
  pitchDeg = NAN; rollDeg = NAN;
  server.send(200, "text/plain", "Level saved. Pitch offset " + String(pitchOff, 1) + ", roll offset " + String(rollOff, 1));
}

// ---------- /cfg : direction fixes without re-uploading ----------
void handleCfg() {
  if (server.hasArg("reset")) {
    cfgLeftInv = cfgRightInv = cfgTurnSwap = cfgPanInv = cfgTiltInv = cfgPtSwap = false;
    prefs.putBool("mli", false); prefs.putBool("mri", false); prefs.putBool("tsw", false);
    prefs.putBool("pai", false); prefs.putBool("tii", false); prefs.putBool("pts", false);
  }
  auto setb = [&](const char *arg, bool &v, const char *key) { if (server.hasArg(arg)) { v = server.arg(arg).toInt() != 0; prefs.putBool(key, v); } };
  setb("mli", cfgLeftInv, "mli"); setb("mri", cfgRightInv, "mri"); setb("ts", cfgTurnSwap, "tsw");
  setb("pai", cfgPanInv, "pai"); setb("tii", cfgTiltInv, "tii"); setb("pts", cfgPtSwap, "pts");
  stopMotors(); writePanTilt();
  auto row = [&](const char *name, const char *arg, bool v) {
    return String("<p>") + name + ": <b>" + (v ? "ON" : "off") + "</b> &nbsp; <a style='color:#38e8ff' href='/cfg?" + arg + "=" + (v ? "0" : "1") + "'>switch " + (v ? "off" : "ON") + "</a></p>";
  };
  String h = "<html><head><meta name='viewport' content='width=device-width,initial-scale=1'></head><body style='font-family:sans-serif;background:#111;color:#eee;padding:12px'><h3>Direction settings (saved in flash)</h3>";
  h += "<p>Lift the wheels, press FORWARD on the dashboard: BOTH wheels must turn forward. If one wheel turns backward, reverse that wheel. Then LEFT / RIGHT are right automatically. If FORWARD is fine but LEFT and RIGHT are swapped, use the swap.</p>";
  h += row("Left wheel reversed", "mli", cfgLeftInv) + row("Right wheel reversed", "mri", cfgRightInv) + row("LEFT / RIGHT buttons swapped", "ts", cfgTurnSwap);
  h += "<hr>" + row("Pan direction reversed", "pai", cfgPanInv) + row("Tilt direction reversed", "tii", cfgTiltInv) + row("Pan and Tilt servos swapped (plugged into each other's pin)", "pts", cfgPtSwap);
  h += "<p><a style='color:#38e8ff' href='/cfg?reset=1'>Reset all</a> | <a style='color:#38e8ff' href='/diag'>Diagnostics</a> | <a style='color:#38e8ff' href='/'>Dashboard</a></p></body></html>";
  server.send(200, "text/html", h);
}

// ---------- /diag : raw readings of every input, to find wiring problems ----------
static float diagAvgMv(int pin, int n) { uint32_t s = 0; for (int i = 0; i < n; ++i) { s += analogReadMilliVolts(pin); delayMicroseconds(150); } return s / (float)n; }

void handleDiag() {
  esp_reset_reason_t rr = esp_reset_reason();
  String m = "ROVER DIAGNOSTICS\n";
  m += "Last restart: " + String(rr == ESP_RST_POWERON ? "POWER ON" : rr == ESP_RST_BROWNOUT ? "BROWNOUT" : rr == ESP_RST_PANIC ? "CRASH" :
        (rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_WDT) ? "WATCHDOG" : rr == ESP_RST_SW ? "SOFTWARE" : "OTHER") + "\n";
  m += "Boots: " + String(bootCount) + "   (if this number goes up, the board restarted)\n";
  m += "Uptime: " + String(millis() / 1000) + " s   Free heap: " + String(ESP.getFreeHeap()) + "   PSRAM: " + String(ESP.getFreePsram()) + "\n";
  m += "WiFi clients: " + String(WiFi.softAPgetStationNum()) + "   Camera: " + String(camReady ? "running" : "off") + " (frames " + String(camFrames) + ", fails " + String(camFails) + ")\n";
  m += "Pins: sonar on free pins = " + String(SONAR_ON_FREE_PINS) + "  TRIG GPIO" + String(US_TRIG_PIN) + "  scan servo GPIO" + String(SCAN_SERVO_PIN) + "\n";

  m += "\n-- I2C (SDA GPIO46, SCL GPIO47) --\n";
#if HAS_MPU
  { String found = ""; Wire.setTimeOut(25);
    if (i2cMux) xSemaphoreTake(i2cMux, portMAX_DELAY);
    for (uint8_t a = 0x08; a < 0x78; ++a) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) found += "0x" + String(a, HEX) + " "; }
    if (i2cMux) xSemaphoreGive(i2cMux);
    m += found.length() ? "Devices found: " + found + "(MPU6500/6050 is 0x68 or 0x69)\n" : "NO I2C DEVICE FOUND: check SDA/SCL, 3.3V, GND, and that the module has pull-up resistors\n";
    m += "MPU in the firmware: " + String(mpuOK ? "ONLINE" : "offline") + "\n"; }
#endif
#if HAS_DHT
  { float t = dht.readTemperature(false, true), h = dht.readHumidity(false);
    m += "\n-- DHT11 (GPIO0) --\n";
    m += (isnan(t) || isnan(h)) ? "NO ANSWER: DATA to GPIO0, VCC 3.3V, GND (3-pin module has its own pull-up; a bare sensor needs 10k to 3.3V)\n" : String(t, 1) + " C, " + String(h, 0) + " %\n"; }
#endif
#if HAS_MQ6
  { gpio_set_pull_mode((gpio_num_t)MQ6_PIN, GPIO_PULLDOWN_ONLY); delay(2); float a = diagAvgMv(MQ6_PIN, 8);
    gpio_set_pull_mode((gpio_num_t)MQ6_PIN, GPIO_FLOATING); delay(2); float b = diagAvgMv(MQ6_PIN, 8);
    gpio_set_pull_mode((gpio_num_t)MQ6_PIN, GPIO_FLOATING);   // v8.46: the gas reading is taken floating
    m += "\n-- MQ-6 gas (GPIO1) --\n" + String(a, 0) + " mV with pull-down, " + String(b, 0) + " mV floating. ONLINE needs more than " + String(GAS_MIN_VALID_MV) + " mV with pull-down.\n";
    m += "Sensor VCC must be 5 V (heater) and AO must reach GPIO1 through a divider; DO is not used. First reading needs ~2 min of warm-up.\n"; }
#endif
  m += "\n-- Voltage sensors (module ratio 5:1) --\n";
  { const int vp[2] = {VOLT1_PIN, VOLT2_PIN};
    for (int i = 0; i < 2; ++i) {
      gpio_set_pull_mode((gpio_num_t)vp[i], GPIO_PULLDOWN_ONLY); delay(2); float a = diagAvgMv(vp[i], 8);
      gpio_set_pull_mode((gpio_num_t)vp[i], GPIO_FLOATING); delay(2); float b = diagAvgMv(vp[i], 16);
      m += "Sensor " + String(i + 1) + " (GPIO" + String(vp[i]) + "): " + String(a, 0) + " mV with pull-down, " + String(b, 0) + " mV floating = " + String(b / 1000.0f * VOLT_DIVIDER_RATIO, 2) + " V before calibration\n"; }
    m += "Compare with a multimeter on the module's S pin: S pin volts x 5 = battery volts.\n"; }
#if HAS_ULTRASONIC
  m += "\n-- HC-SR04 (TRIG GPIO" + String(US_TRIG_PIN) + ", ECHO GPIO" + String(US_ECHO_PIN) + ") --\n";
  m += "ECHO idle level: " + String(digitalRead(US_ECHO_PIN)) + " (must be 0)\n";
  for (int i = 0; i < 5; ++i) {
    digitalWrite(US_TRIG_PIN, LOW); delayMicroseconds(3); digitalWrite(US_TRIG_PIN, HIGH); delayMicroseconds(10); digitalWrite(US_TRIG_PIN, LOW);
    unsigned long d = pulseIn(US_ECHO_PIN, HIGH, 30000);
    m += String(i + 1) + ": " + (d ? String(d / 58.0f, 1) + " cm" : String("no echo")) + "\n"; delay(60);
  }
  m += "Sensor VCC must be 5 V. ECHO must go through the 1k + 2k divider.\n";
#endif
#if HAS_ENCODERS
  { noInterrupts(); long cl = leftCount, cr = rightCount; interrupts(); m += "\n-- Encoders (GPIO14 / GPIO21) --\nLeft count " + String(cl) + "   right count " + String(cr) + "  (turn a wheel by hand: its count must change)\n"; }
#endif
  m += "\n-- Direction settings (/cfg) --\nleft wheel reversed " + String(cfgLeftInv) + ", right wheel reversed " + String(cfgRightInv) + ", L/R swapped " + String(cfgTurnSwap) +
       ", pan reversed " + String(cfgPanInv) + ", tilt reversed " + String(cfgTiltInv) + ", pan/tilt swapped " + String(cfgPtSwap) + "\n";
  server.send(200, "text/plain", m);
}

void handleCal() {
  // Open http://192.168.4.1/cal?v1=11.8&v2=11.7  (type the multimeter voltage of each battery)
  // /cal?reset=1 sets the calibration back to 1.00
  if (server.hasArg("reset")) { VOLT1_CAL = 1.0f; VOLT2_CAL = 1.0f; VOLT1_OFF = VOLT2_OFF = 0.0f; prefs.putFloat("c1", 1.0f); prefs.putFloat("c2", 1.0f); prefs.putFloat("o1", 0.0f); prefs.putFloat("o2", 0.0f); }
  float raw1 = readVoltage(VOLT1_PIN), raw2 = readVoltage(VOLT2_PIN);
  if (server.hasArg("v1")) { float m = server.arg("v1").toFloat(); if (m > 1.0f && raw1 > 0.3f) { VOLT1_CAL = m / raw1; VOLT1_OFF = 0; prefs.putFloat("c1", VOLT1_CAL); prefs.putFloat("o1", 0.0f); } }
  if (server.hasArg("v2")) { float m = server.arg("v2").toFloat(); if (m > 1.0f && raw2 > 0.3f) { VOLT2_CAL = m / raw2; VOLT2_OFF = 0; prefs.putFloat("c2", VOLT2_CAL); prefs.putFloat("o2", 0.0f); } }
  // TWO-POINT calibration (most exact): measure with a multimeter at a FULL battery -> /cal?pa1=12.4 ; later at a LOW battery -> /cal?pb1=10.8
  {
    static float paR[2] = {0, 0}, paM[2] = {0, 0};
    for (int i = 0; i < 2; ++i) {
      float raw = i == 0 ? raw1 : raw2; String ka = String("pa") + (i + 1), kb = String("pb") + (i + 1);
      if (server.hasArg(ka) && raw > 0.3f) { paR[i] = raw; paM[i] = server.arg(ka).toFloat(); }
      if (server.hasArg(kb) && raw > 0.3f && paR[i] > 0.3f && fabsf(raw - paR[i]) > 0.8f) {
        float mB = server.arg(kb).toFloat();
        float gain = (mB - paM[i]) / (raw - paR[i]), off = paM[i] - gain * paR[i];
        if (gain > 0.5f && gain < 2.0f) {
          if (i == 0) { VOLT1_CAL = gain; VOLT1_OFF = off; prefs.putFloat("c1", gain); prefs.putFloat("o1", off); }
          else        { VOLT2_CAL = gain; VOLT2_OFF = off; prefs.putFloat("c2", gain); prefs.putFloat("o2", off); }
        }
      }
    }
  }
  String h = "<html><body style='font-family:Arial;background:#020914;color:#dff8ff;padding:16px'><h2>Voltage calibration</h2>";
  h += "<p>Sensor 1 (motor battery, GPIO2): pin = " + String(raw1 / VOLT_DIVIDER_RATIO * 1000, 0) + " mV, uncalibrated = " + String(raw1, 2) + " V, shown = " + String(raw1 * VOLT1_CAL + VOLT1_OFF, 2) + " V, cal = " + String(VOLT1_CAL, 3) + ", offset = " + String(VOLT1_OFF, 2) + " V</p>";
  h += "<p>Sensor 2 (board battery, GPIO3): pin = " + String(raw2 / VOLT_DIVIDER_RATIO * 1000, 0) + " mV, uncalibrated = " + String(raw2, 2) + " V, shown = " + String(raw2 * VOLT2_CAL + VOLT2_OFF, 2) + " V, cal = " + String(VOLT2_CAL, 3) + ", offset = " + String(VOLT2_OFF, 2) + " V</p>";
  h += "<form>Multimeter V1 <input name=v1 size=6> &nbsp; Multimeter V2 <input name=v2 size=6> <button>Calibrate</button></form>";
  h += "<p>Measure each battery with a multimeter, type the value, press Calibrate. Saved in flash.</p><p><b>Two-point (best):</b> full battery: open /cal?pa1=MULTIMETER_V (motor) or pa2 (board). Later, when it is lower by at least 1 V: /cal?pb1=MULTIMETER_V. Tip: a 100 nF capacitor from the sensor S pin to GND at the ESP32 steadies the reading.</p><p><a style='color:#38e8ff' href='/cal?reset=1'>Reset</a> | <a style='color:#38e8ff' href='/'>Dashboard</a></p></body></html>";
  server.send(200, "text/html", h);
}

void handleCamReinit() {
  camReinitReq = true;   // camTask does it (a few seconds) so the page keeps working
  server.send(200, "text/plain", "RESTARTING");
}

void handleScan() {
  scanEnabled = server.arg("on").toInt() != 0;
  if (scanEnabled) { scanAngle = SCAN_MIN_ANGLE; scanDir = 1; }
  if (scanEnabled && HAS_SCAN_SERVO && !scanServoAttached) {   // the scan servo gets its PWM only after you press SCAN ON
    servoAttach(SCAN_SERVO_PIN, SCAN_LEDC_CH);
    scanServoAttached = true;
    servoWrite(SCAN_SERVO_PIN, SCAN_LEDC_CH, scanAngle);
  }
  if (!scanEnabled) {                      // park the servo straight ahead
    scanAngle = 90; scanDir = 1;
    if (scanServoAttached) servoWrite(SCAN_SERVO_PIN, SCAN_LEDC_CH, scanAngle);
  }
  server.send(200, "text/plain", scanEnabled ? "ON" : "OFF");
}

// v8.45: /speed removed. ENA / ENB are wired to 3.3 V, so the motors always run at full speed and a speed slider can do nothing.

void handleCamSet() {
  if (!camMux || xSemaphoreTake(camMux, pdMS_TO_TICKS(1000)) != pdTRUE) { server.send(503, "text/plain", "CAMERA BUSY"); return; }
  sensor_t *s = camReady ? esp_camera_sensor_get() : NULL;
  if (!s) { xSemaphoreGive(camMux); server.send(503, "text/plain", "NO CAMERA"); return; }
  if (server.hasArg("fs")) {
    int fs = server.arg("fs").toInt();
    // 0 QVGA 1 CIF 2 VGA 3 SVGA 4 XGA 5 HD 6 UXGA 7 FHD 8 QXGA (the two biggest need an OV3660 / OV5640)
    const framesize_t sizes[9] = { FRAMESIZE_QVGA, FRAMESIZE_CIF, FRAMESIZE_VGA, FRAMESIZE_SVGA, FRAMESIZE_XGA, FRAMESIZE_HD, FRAMESIZE_UXGA, FRAMESIZE_FHD, FRAMESIZE_QXGA };
    if (camSoftJpeg) {   // software-JPEG mode: the frame buffer is made for one size, so the camera is restarted at the new size (QVGA / CIF / VGA)
      /* v8.49: the camera always runs QVGA (the stable test-sketch setting): the size list on the dashboard is ignored */
      fs = -1;
    }
    if (fs >= 0 && fs <= 8 && s->set_framesize(s, sizes[fs]) == 0) camFs = fs;   // only remember sizes the sensor accepted
  }
  if (server.hasArg("q")) {
    int q = constrain(server.arg("q").toInt(), 10, 40);
    if (camSoftJpeg) camQ = q;                                   // software JPEG: used by camMakeJpeg()
    else if (s->set_quality && s->set_quality(s, q) == 0) camQ = q;
  }
  if (server.hasArg("vf")) { camVflip = server.arg("vf").toInt() ? 1 : 0; if (s->set_vflip) s->set_vflip(s, camVflip); }
  if (server.hasArg("hm")) { camHmirror = server.arg("hm").toInt() ? 1 : 0; if (s->set_hmirror) s->set_hmirror(s, camHmirror); }
  xSemaphoreGive(camMux);
  server.send(200, "text/plain", "OK");
}

void handleCameraControl() {
  String cmd = server.arg("cmd");
  cmd.toUpperCase();

  // v8.41: directions reversed (the camera used to move the opposite way to the button)
  // v8.45: PAN LEFT / PAN RIGHT were reversed on the real rover, signs swapped back (TILT is unchanged: it was not reported wrong)
  if (cmd == "PANL") panAngle = constrain(panAngle - 10, 0, 180);
  else if (cmd == "PANR") panAngle = constrain(panAngle + 10, 0, 180);
  else if (cmd == "TILTU") tiltAngle = constrain(tiltAngle - 10, 20, 160);
  else if (cmd == "TILTD") tiltAngle = constrain(tiltAngle + 10, 20, 160);
  else if (cmd == "PANC") panAngle = 90;
  else if (cmd == "TILTC") tiltAngle = 90;
  else {
    server.send(400, "text/plain", "INVALID CAMERA COMMAND");
    return;
  }

  writePanTilt();

  server.send(200, "text/plain", "OK");
}

String jsonEscape(const String& s) {
  String out = s;
  out.replace("\\", "\\\\");
  out.replace("\"", "\\\"");
  return out;
}

String numOrNA(float v, int decimals) {
  if (isnan(v)) return "NA";
  return String(v, decimals);
}

void handleData() {
  lastWebReqMs = millis();
  int32_t Lc, Rc;
  noInterrupts();
  Lc = leftCount;
  Rc = rightCount;
  interrupts();

  // "nano" key is kept so the dashboard needs no change: it now means
  // "the sensor core (this board) is running".
  String json;
  json.reserve(1100);
  json = "{";
  json += "\"nano\":true,";
  json += "\"CT\":" + String(temperatureRead(), 1) + ",";
  json += "\"CG\":" + String(camGuardTripped ? "true" : "false") + ",";                    // chip temperature for the overheat alert
  json += "\"GG\":" + String(gasGateOn ? "true" : "false") + ",\"GGL\":" + String(gasGateRaw) + ",\"LM\":" + String(lightMode) + ",";
  json += "\"T\":\"" + jsonEscape(dhtOK ? numOrNA(temperatureC, 1) : "NA") + "\",";
  json += "\"H\":\"" + jsonEscape(dhtOK ? numOrNA(humidityPct, 1) : "NA") + "\",";
  json += "\"G\":\"" + String(gasRaw >= 0 ? String(gasRaw) : String("NA")) + "\",";
  json += "\"DHTOK\":" + String(dhtOK ? "true" : "false") + ",";
  json += "\"MPUOK\":" + String(mpuOK ? "true" : "false") + ",";
  json += "\"USOK\":" + String(usOK ? "true" : "false") + ",";

  json += "\"AX\":\"" + (mpuOK ? numOrNA(mpuAx, 2) : String("NA")) + "\",\"AY\":\"" + (mpuOK ? numOrNA(mpuAy, 2) : String("NA")) + "\",\"AZ\":\"" + (mpuOK ? numOrNA(mpuAz, 2) : String("NA")) + "\",";
  json += "\"GX\":\"" + (mpuOK ? numOrNA(mpuGx, 1) : String("NA")) + "\",\"GY\":\"" + (mpuOK ? numOrNA(mpuGy, 1) : String("NA")) + "\",\"GZ\":\"" + (mpuOK ? numOrNA(mpuGz, 1) : String("NA")) + "\",";
  json += "\"PITCH\":\"" + (mpuOK ? numOrNA(pitchDeg, 1) : String("NA")) + "\",";
  json += "\"ROLL\":\"" + (mpuOK ? numOrNA(rollDeg, 1) : String("NA")) + "\",";

  // Encoder counts are shown only after the sensor produced a real pulse.
  json += "\"RL\":" + String(rpmL, 0) + ",\"RR\":" + String(rpmR, 0) + ",";
  json += "\"L\":\"" + ((HAS_ENCODERS && leftSeen) ? String((long)Lc) : String("NA")) + "\",";
  json += "\"R\":\"" + ((HAS_ENCODERS && rightSeen) ? String((long)Rc) : String("NA")) + "\",";

  // Distance and scan angle are shown only while the ultrasonic sensor is returning real echoes.
  json += "\"D\":\"" + ((usOK && distanceMm != UINT16_MAX) ? String(distanceMm / 10.0f, 1) : String("NA")) + "\",";
  {   // v8.40: nearest real echo in the front cone (what the KPI card, the object-distance box and AUTO BRAKE use) + gas-gate hit flag
    uint16_t fm = frontNearMm(scanEnabled ? 2000UL : 700UL);
    json += "\"FD\":\"" + ((usOK && fm != UINT16_MAX) ? String(fm / 10.0f, 1) : String("NA")) + "\",";
    json += "\"GGH\":" + String((gasHitMs && millis() - gasHitMs < 4000) ? "true" : "false") + ",";
  }
  json += "\"SA\":\"" + (usOK ? String(sampleAngle) : String("NA")) + "\",";

  json += "\"V1\":\"" + (isnan(volt1) ? String("NA") : String(volt1, 2)) + "\",";
  json += "\"V2\":\"" + (isnan(volt2) ? String("NA") : String(volt2, 2)) + "\",";

  // scan samples: [angle, distance_cm or -1 when no echo, age_ms]
  json += "\"scan\":[";
  for (int i = 0; i < (usOK ? scanLogCount : 0); ++i) {
    int idx = (scanLogHead - scanLogCount + i + SCAN_LOG_SIZE) % SCAN_LOG_SIZE;
    if (i) json += ",";
    json += "[" + String(scanLog[idx].angle) + ",";
    json += (scanLog[idx].distMm == UINT16_MAX) ? String("-1") : String(scanLog[idx].distMm / 10.0f, 1);
    json += "," + String(millis() - scanLog[idx].t) + "]";
  }
  json += "],";

  json += "\"USE\":" + String(usEverAlive ? "true" : "false") + ",";
  json += "\"SC\":" + String(scanEnabled ? "true" : "false") + ",";
  json += "\"BR\":" + String(brakeOn ? "true" : "false") + ",\"BRC\":" + String(brakeCm) + ",\"BRH\":" + String((brakeHitMs && millis() - brakeHitMs < 4000) ? "true" : "false") + ",";
  json += "\"TG\":" + String(tiltGuardOn ? "true" : "false") + ",\"TGL\":" + String(tiltLimitDeg) + ",\"TGH\":" + String((tiltHitMs && millis() - tiltHitMs < 4000) ? "true" : "false") + ",";
  json += "\"BL\":" + String(battLowV, 2) + ",\"BC\":" + String(battCutV, 2) + ",\"BLM\":" + String(battLimit ? "true" : "false") + ",\"BCT\":" + String(battBlocked() ? "true" : "false") + ",";
  json += "\"SMS\":" + String((unsigned long)SCAN_STEP_MS) + ",\"SMN\":" + String(SCAN_MIN_ANGLE) + ",\"SMX\":" + String(SCAN_MAX_ANGLE) + ",";
  json += "\"NOW\":" + String(millis()) + ",";
  json += "\"UP\":" + String(millis() / 1000UL) + ",";
  json += "\"HEAP\":" + String(ESP.getFreeHeap()) + ",";
  json += "\"PS\":" + String(ESP.getFreePsram()) + ",";
  json += "\"CL\":" + String(WiFi.softAPgetStationNum()) + ",";
  json += "\"SIP\":\"" + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("")) + "\",";
  json += "\"MS\":" + String(motorSpeed) + ",";
  json += "\"FS\":" + String(camFs) + ",";
  json += "\"Q\":" + String(camQ) + ",";
  json += "\"CAM\":\"" + camName + "\",";
  json += "\"CR\":" + String((camReady || camSleeping || camWaking || camInitTryMs == 0) ? "true" : "false") + ",";   // sleeping / starting / not tried yet is not an error
  json += "\"CE\":" + String(camInitErr) + ",";
  json += "\"CP\":" + String(camPid) + ",";
  json += "\"SJ\":" + String(camSoftJpeg ? "true" : "false") + ",";
  json += String("\"INST\":{\"dht\":") + (HAS_DHT?"true":"false") + ",\"gas\":" + (HAS_MQ6?"true":"false") + ",\"mpu\":" + (HAS_MPU?"true":"false") + ",\"us\":" + (HAS_ULTRASONIC?"true":"false") + ",\"enc\":" + (HAS_ENCODERS?"true":"false") + ",\"v1\":" + (HAS_VOLT1?"true":"false") + ",\"v2\":" + (HAS_VOLT2?"true":"false") + ",\"scan\":" + (HAS_SCAN_SERVO?"true":"false") + "},";
  json += "\"PF\":" + String(psramFound() ? "true" : "false") + ",";
  json += "\"VF\":" + String(camVflip) + ",";
  json += "\"HM\":" + String(camHmirror) + ",";
  json += "\"pan\":" + String(panAngle) + ",";
  json += "\"tilt\":" + String(tiltAngle);
  json += "}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void handleHealth() {
  String msg = "ROVER (single board): ONLINE\n";
  msg += "MPU6500: ";
  msg += mpuOK ? "OK\n" : "NOT FOUND\n";
  msg += "AP IP: " + WiFi.softAPIP().toString() + "\n";
  // Diagnostics: why did the board last restart, and is memory leaking?
  esp_reset_reason_t rr = esp_reset_reason();
  const char* why = rr == ESP_RST_POWERON ? "POWER ON (normal)" : rr == ESP_RST_BROWNOUT ? "BROWNOUT (power dip!)" :
                    rr == ESP_RST_PANIC ? "CRASH (code error)" : rr == ESP_RST_TASK_WDT || rr == ESP_RST_INT_WDT || rr == ESP_RST_WDT ? "WATCHDOG (stuck)" :
                    rr == ESP_RST_SW ? "SOFTWARE RESTART" : "OTHER";
  msg += "Last restart: " + String(why) + "\n";
  msg += "Uptime: " + String(millis() / 1000) + " s   Boots: " + String(bootCount) + "\n";
  msg += "Free heap: " + String(ESP.getFreeHeap()) + " B (lowest " + String(ESP.getMinFreeHeap()) + ")\n";
  msg += "Free PSRAM: " + String(ESP.getFreePsram()) + " B\n";
  msg += "WiFi clients: " + String(WiFi.softAPgetStationNum()) + "\n";
  msg += "Sonar: pings " + String(usPings) + "  answered " + String(usRises) + "  real echoes " + String(usEchoes) + "  (answered must be close to pings, else the ECHO / TRIG wiring or supply is the problem)\n";
  msg += "Camera: " + String(camReady ? "running" : "off") + "  frames " + String(camFrames) + "  fails " + String(camFails) + "\n";
  server.send(200, "text/plain", msg);
}

void handleDashboard();

// ============================================================
// SETUP / LOOP
// ============================================================
// v8.49: the web page + /data are served HERE (core 0), never from loop(). loop() reads sensors only, so a slow browser,
// a half-open connection or a busy camera link can no longer freeze the sensors, the scanner or the MPU.
void webTask(void *arg) {
  for (;;) {
    server.handleClient();
    // v8.45 web watchdog (moved here from loop()): phone connected, dashboard worked before, nothing served for 20 s -> restart the listening sockets
    if (lastWebReqMs && WiFi.softAPgetStationNum() > 0 && millis() - lastWebReqMs > 20000UL && millis() - lastWebRestartMs > 20000UL) {
      lastWebRestartMs = millis();
      server.close(); server.begin();
      camSrvRestart = true;
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void setup() {
  i2cMux = xSemaphoreCreateMutex();
  setCpuFrequencyMhz(240);                      // v8.40: 240 -> 160 MHz saves roughly 30-40 mA, the camera still keeps up at this frame rate
  esp_log_level_set("cam_hal", ESP_LOG_NONE);   // a short-frame message per frame at 115200 baud would itself slow the board down
  // Serial is intentionally NOT started: GPIO43 (UART0 TX) is used as the HC-SR04 TRIG pin.

  // Safe boot: hold the L298N inputs LOW before the (slow) camera start so the
  // motors can never twitch while the board is still booting.
  pinMode(MOTOR_IN1_PIN, OUTPUT); digitalWrite(MOTOR_IN1_PIN, LOW);
  pinMode(MOTOR_IN2_PIN, OUTPUT); digitalWrite(MOTOR_IN2_PIN, LOW);
  pinMode(MOTOR_IN3_PIN, OUTPUT); digitalWrite(MOTOR_IN3_PIN, LOW);
  pinMode(MOTOR_IN4_PIN, OUTPUT); digitalWrite(MOTOR_IN4_PIN, LOW);
  // ENA/ENB are wired to 3.3V on the L298N board: no enable pin to set up

  // Wi-Fi + web server first: the access point is visible within ~1 s, even if the camera start-up is slow.
  WiFi.mode(HOTSPOT_SSID[0] != '\0' ? WIFI_AP_STA : WIFI_AP);   // AP only unless a phone hotspot name is typed in
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4);   // channel 6, visible, max 4 clients
  WiFi.setSleep(false);                      // lower latency for the dashboard
  WiFi.setHostname("rover");
  if (HOTSPOT_SSID[0] != '\0') { WiFi.setAutoReconnect(true); WiFi.begin(HOTSPOT_SSID, HOTSPOT_PASS); }
  WiFi.setTxPower(WIFI_POWER_11dBm);   // v8.49: 11 dBm like the test sketch (less radio noise near the camera cable); raise to 15 only if the range is too short        // rover is close to the phone/laptop; 19.5 dBm spikes can brown-out a weak supply

  server.on("/", HTTP_GET, handleDashboard);
  server.on("/camera", HTTP_GET, handleCamera);
  server.on("/stream", HTTP_GET, handleStream);
  server.on("/data", HTTP_GET, handleData);
  server.on("/motor", HTTP_GET, handleMotor);
  server.on("/cameraControl", HTTP_GET, handleCameraControl);
  server.on("/scan", HTTP_GET, handleScan);
  server.on("/scancfg", HTTP_GET, handleScanCfg);
  server.on("/safety", HTTP_GET, handleSafety);
  server.on("/light", HTTP_GET, handleLight);
  server.on("/batt", HTTP_GET, handleBatt);
  server.on("/mtest", HTTP_GET, handleMotorTest);
  server.on("/servotest", HTTP_GET, handleServoTest);
  server.on("/camreinit", HTTP_GET, handleCamReinit);
  server.on("/camset", HTTP_GET, handleCamSet);
  server.on("/health", HTTP_GET, handleHealth);
  server.on("/cal", HTTP_GET, handleCal);
  server.on("/cfg", HTTP_GET, handleCfg);
  server.on("/diag", HTTP_GET, handleDiag);
  server.on("/level", HTTP_GET, handleLevel);
  server.on("/i2c", HTTP_GET, handleI2C);

  server.begin();
  xTaskCreatePinnedToCore(ctlTask, "ctl", 6144, NULL, 2, NULL, 0);   // v8.46: button lane (port 82)

  // Camera first, so its LEDC timer/channel are claimed before motor PWM.
  // The camera is started inside camTask (below) so the dashboard opens at once, even when the camera needs a long time to start.

#if HAS_MPU
  pinMode(I2C_SDA_PIN, INPUT_PULLUP); pinMode(I2C_SCL_PIN, INPUT_PULLUP);   // internal pull-ups as backup (most MPU boards have their own)
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 100000);   // 100 kHz: much more reliable on jumper wires
  Wire.setTimeOut(25);
#endif

  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(MOTOR_IN2_PIN, OUTPUT);
  pinMode(MOTOR_IN3_PIN, OUTPUT);
  pinMode(MOTOR_IN4_PIN, OUTPUT);
  motorPwmInit();
  stopMotors();

#if defined(USB_SERIAL_JTAG_CONF0_REG)
  // GPIO19/20 are the native-USB pins. Release them from the USB peripheral so PAN (GPIO19) gets a clean PWM signal.
  CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
#endif
  gpio_reset_pin(GPIO_NUM_19);
  gpio_reset_pin(GPIO_NUM_20);
  prefs.begin("rover", false);
  VOLT1_CAL = prefs.getFloat("c1", 1.0f);
  VOLT2_CAL = prefs.getFloat("c2", 1.0f);
  VOLT1_OFF = prefs.getFloat("o1", 0.0f);
  VOLT2_OFF = prefs.getFloat("o2", 0.0f);
  if (prefs.getInt("vr", 0) != 2) {                 // the voltage method changed (ratio 5.0, no pull-down): old calibration is void
    VOLT1_CAL = 1.0f; VOLT2_CAL = 1.0f; prefs.putFloat("c1", 1.0f); prefs.putFloat("c2", 1.0f); prefs.putInt("vr", 2);
  }
  cfgLeftInv = prefs.getBool("mli", false); cfgRightInv = prefs.getBool("mri", false); cfgTurnSwap = prefs.getBool("tsw", false);
  cfgPanInv = prefs.getBool("pai", true); cfgTiltInv = prefs.getBool("tii", false); cfgPtSwap = prefs.getBool("pts", false);
  bootCount = prefs.getUInt("boots", 0) + 1; prefs.putUInt("boots", bootCount);
  camWantFs = 0;   // v8.49: QVGA only   // v8.47: VGA = the WHOLE view is the default (QVGA / CIF are cut out of the middle of the sensor = zoomed). New key: an old saved CIF choice is ignored
  battLowV = prefs.getFloat("bl", 0.0f);
  battCutV = prefs.getFloat("bc", 0.0f);
  pitchOff = prefs.getFloat("po", 0.0f);
  rollOff = prefs.getFloat("ro", 0.0f);
  servoAttach(PAN_SERVO_PIN, PAN_LEDC_CH);
  servoAttach(TILT_SERVO_PIN, TILT_LEDC_CH);
#if HAS_SCAN_SERVO
  servoAttach(SCAN_SERVO_PIN, SCAN_LEDC_CH);        // actively hold 90 deg so noise on the pin cannot move it
  scanServoAttached = true;
  servoWrite(SCAN_SERVO_PIN, SCAN_LEDC_CH, 90);
#endif
  writePanTilt();

#if HAS_ENCODERS
  pinMode(ENC_LEFT_PIN, INPUT_PULLUP);
  pinMode(ENC_RIGHT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_PIN), leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_PIN), rightEncoderISR, RISING);
#endif

#if HAS_ULTRASONIC
  pinMode(US_TRIG_PIN, OUTPUT);
  digitalWrite(US_TRIG_PIN, LOW);
  esp_log_level_set("cam_hal", ESP_LOG_NONE);   // no camera log spam
  lightRaw(0, 0, 0);                       // clear the RGB LED (it used to flicker from the servo signal)
  pinMode(US_ECHO_PIN, INPUT_PULLDOWN);   // nothing connected = no echoes = sonar OFFLINE
  attachInterrupt(digitalPinToInterrupt(US_ECHO_PIN), usEchoISR, CHANGE);   // v8.40: edge time-stamps (see measureDistance)
#endif


  pinMode(MQ6_PIN, INPUT);   // v8.46: no pull-down on the gas pin (it crushed the reading)
  pinMode(VOLT1_PIN, INPUT_PULLDOWN);
  pinMode(VOLT2_PIN, INPUT_PULLDOWN);
  analogReadResolution(12);
  analogSetPinAttenuation(MQ6_PIN, ADC_11db);
  analogSetPinAttenuation(VOLT1_PIN, ADC_11db);
  analogSetPinAttenuation(VOLT2_PIN, ADC_11db);

#if HAS_DHT
  pinMode(DHT_PIN, INPUT_PULLUP);   // internal pull-up (add an external 10k only if the DHT11 is a bare 4-pin sensor on a long wire)
  dht.begin();
#endif
#if HAS_MPU
  mpuOK = initMPU6500();
#endif

#if ENABLE_CAMERA
  camMux = xSemaphoreCreateMutex();
  camJpgMux = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(camTask, "cam", 8192, NULL, 1, NULL, 0);          // port 81 web server + guard
  // v8.45: priority 0 (was 1, the same as loop()): the software JPEG work can no longer take the CPU away from loop(),
  // which serves /data and the buttons. loop() sleeps 2 ms per round, so the camera still gets nearly all the spare time.
  xTaskCreatePinnedToCore(camCapTask, "camcap", 12288, NULL, 1, NULL, 1);   // the only code that reads the camera
#endif
  xTaskCreatePinnedToCore(webTask, "web", 10240, NULL, 1, NULL, 0);   // v8.49: dashboard + /data live in their own task
  lightRaw(0, 255, 0); delay(500); lightRaw(0, 0, 0);   // one green flash = setup finished and the web server is running
}

void loop() {
  // v8.49: no server.handleClient() here any more (see webTask): loop() = sensors, MPU, scanner, motor safety only.

  static bool camRetried = false;   // one automatic retry if the camera did not start at boot
  // (the automatic camera retry now lives in camTask)

  // Safety timeout: if the dashboard stops sending hold commands, stop motors.
  if (currentMotorCommand != 'S' && millis() - lastMotorCommand > motorTimeoutMs) {
    stopMotors();
  }

  if (kickUntil && (long)(millis() - kickUntil) >= 0) {   // end of the start-kick
    kickUntil = 0;
    if (currentMotorCommand != 'S' && currentMotorCommand != 'T') motorPwmWrite(battEff(motorSpeed));
  }

  // Firmware safety (works even if the browser is slow): AUTO BRAKE and TILT GUARD only stop FORWARD driving.
  if (userCmd == 'F') {
    if (brakeOn && frontBlocked())            { stopMotors(); brakeHitMs = millis(); }
    else if (tiltGuardOn && tiltTripped())    { stopMotors(); tiltHitMs = millis(); }
    else if (gasBlocked()) { stopMotors(); gasHitMs = millis(); }
  }

  lightService();
  { static bool mdnsOn = false;                 // http://rover.local when joined to the phone hotspot
    if (!mdnsOn && WiFi.status() == WL_CONNECTED) { if (MDNS.begin("rover")) { MDNS.addService("http", "tcp", 80); mdnsOn = true; } }
    else if (mdnsOn && WiFi.status() != WL_CONNECTED) { MDNS.end(); mdnsOn = false; } }
  servoSlew();
  if (millis() - lastHealMs >= 1500) { lastHealMs = millis(); servoHeal(); }

  // A missing MPU blocks I2C for a moment, so only retry every 10 s.
  if (HAS_MPU && !mpuOK && millis() - lastMpuRetry >= 3000) {
    lastMpuRetry = millis();
    i2cBusRecover();                                       // free a stuck I2C bus, then look for the MPU again
    mpuOK = initMPU6500();
  }

  if (millis() - lastSensorRead >= 1000) {
    lastSensorRead = millis();
    readFixedSensors();
  }

  if (millis() - lastVoltRead >= 400) {
    lastVoltRead = millis();
    readVoltages();
    battCheck();
  }

  // Encoders count only while the motors are driven (or coasting for 0.7 s): no phantom pulses from motor noise.
  encEnabled = (currentMotorCommand != 'S') || (millis() - lastStopMs < 700);

#if HAS_MPU
  // MPU read every 100 ms. One bad read (loose wire / motor noise) no longer drops the sensor:
  // it goes OFFLINE only after 10 failed reads in a row (about 1 second).
  static unsigned long tMpu = 0; static int mpuFails = 0;
  if (mpuOK && millis() - tMpu >= 50) {   // v8.49: 50 ms (was 100)
    tMpu = millis();
    if (readMPU6500()) mpuFails = 0;
    else { if (mpuFails == 16) i2cBusRecover(); if (++mpuFails >= 50) { mpuOK = false; mpuFails = 0; } }   // free the bus after 8 failures; OFFLINE after ~2.5 s of failures
  }
#endif

  // RPM in the firmware every 150 ms: instant response, exactly 0 when the wheel stops, + forward / - reverse.
  // v8.45: RPM is measured over a sliding 600 ms window (4 samples taken every 150 ms). Before, each 150 ms window was judged alone:
  // with 20 pulses per turn a wheel that turns at 60 RPM gives 1 pulse per second, so most windows held 0 pulses and the
  // dashboard (which reads the value every 400 ms) almost always showed RPM 0.
  static unsigned long tRpm = 0; static long hL[5] = {0,0,0,0,0}, hR[5] = {0,0,0,0,0}; static unsigned long hT[5] = {0,0,0,0,0}; static int hIdx = 0, hCnt = 0;
  if (millis() - tRpm >= 150) {
    tRpm = millis();
    noInterrupts(); long cl = leftCount, cr = rightCount; interrupts();
    hL[hIdx] = cl; hR[hIdx] = cr; hT[hIdx] = tRpm;
    int oldest = (hCnt >= 5) ? (hIdx + 1) % 5 : 0;      // oldest sample still in the window
    if (hCnt < 5) ++hCnt;
    hIdx = (hIdx + 1) % 5;
    unsigned long span = tRpm - hT[oldest];
    if (span >= 150) {
      long dl = cl - hL[oldest], dr = cr - hR[oldest];
      float rl = dl * 60000.0f / ((float)ENCODER_PPR * span);
      float rr = dr * 60000.0f / ((float)ENCODER_PPR * span);
      rpmL = (dl == 0) ? 0 : rl;
      rpmR = (dr == 0) ? 0 : rr;
    }
  }

  updateScanner();
  delay(2);   // v8.44 POWER: give the CPU back every round. Without this loop() spins non-stop, the idle task never runs and the CPU never rests.
}

// ---------- DASHBOARD ----------
const char DASHBOARD_HTML[] PROGMEM = R"HTML(

<!doctype html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Mine Safety Rescue Rover</title>
<style>
:root{
  --bg:#020914; --panel:#061426; --panel2:#081b31;
  --cyan:#00c8ff; --cyan2:#38e8ff; --green:#00e676;
  --yellow:#ffd740; --red:#ff3355; --text:#dff8ff; --muted:#7ea9ba;
}
*{box-sizing:border-box}
svg.ic{width:18px;height:18px;vertical-align:-4px;margin-right:7px;fill:none;stroke:var(--cyan);stroke-width:2;stroke-linecap:round;stroke-linejoin:round;flex:none}
nav button svg.ic{stroke:currentColor;margin-right:10px;vertical-align:-4px}
.topcard b svg.ic{width:16px;height:16px;vertical-align:-3px;margin-right:6px}
.sensor .lbl svg.ic{width:15px;height:15px;vertical-align:-3px;margin-right:6px}
body{
  margin:0;background:radial-gradient(circle at 70% 20%,#09234a 0,#020914 42%,#01050c 100%);
  color:var(--text);font-family:Arial,Helvetica,sans-serif;
}
header{
  min-height:82px;display:flex;align-items:center;gap:18px;
  padding:12px 20px;border-bottom:1px solid #0d6e9e;
  background:linear-gradient(90deg,#020914,#061b35,#020914);
  position:sticky;top:0;z-index:10;
}
.logo{font-weight:900;font-size:27px;letter-spacing:2px}
.logo small{display:block;font-size:11px;color:var(--cyan);letter-spacing:1px}
.topcards{display:flex;gap:10px;flex:1;overflow:auto}
.topcard,.panel{
  border:1px solid #0874a8;border-radius:12px;
  background:linear-gradient(145deg,rgba(5,26,48,.88),rgba(3,12,25,.86));
  box-shadow:0 0 16px rgba(0,180,255,.08),inset 0 0 18px rgba(0,150,255,.04);
}
.topcard{padding:10px 14px;min-width:170px;font-size:12px}
.topcard b{display:block;color:white;font-size:13px;margin-bottom:4px}
.dot{display:inline-block;width:8px;height:8px;border-radius:50%;background:var(--green);margin-right:6px}
.bad{color:var(--red)} .ok{color:var(--green)}
.layout{display:grid;grid-template-columns:185px 1fr;min-height:calc(100vh - 82px)}
nav{border-right:1px solid #0a4969;padding:18px 10px;background:rgba(2,11,23,.7)}
nav button{
  width:100%;text-align:left;border:1px solid transparent;background:transparent;
  color:#a9d9ea;padding:13px 12px;border-radius:9px;margin:4px 0;font-size:14px;cursor:pointer
}
nav button:hover,nav button.active{background:#063d68;border-color:#00a9e8;color:white;box-shadow:0 0 14px #006da6}
main{padding:14px;min-width:0}
.grid{display:grid;grid-template-columns:1.25fr 1fr .9fr;gap:10px}
.panel{padding:12px;overflow:hidden}
.title{font-size:14px;font-weight:800;letter-spacing:.8px;color:#fff;margin-bottom:10px}
.title span{color:var(--cyan)}
.camera{grid-column:span 1}
.camwrap{background:#000;border:1px solid #086b99;border-radius:8px;overflow:hidden;position:relative}
#stream{display:block;width:100%;height:360px;object-fit:contain;background:#000}
.cambar{display:flex;gap:7px;flex-wrap:wrap;margin-top:8px}
button.ctrl{
  border:1px solid #078ed1;background:#062544;color:#dffaff;border-radius:8px;
  padding:10px 12px;font-weight:700;cursor:pointer;min-height:44px;
  transition:transform .06s ease,background .06s ease,box-shadow .06s ease;
}
button.ctrl:hover{background:#07538a}
button.ctrl:active,button.ctrl.pressed{
  transform:translateY(2px);background:#0a5e96;
  box-shadow:inset 0 0 14px rgba(0,200,255,.55),0 0 10px rgba(0,200,255,.22);
}
button.hold-btn.pressed{border-color:#38e8ff;color:#ffffff}
button.stop-btn{border-color:#ff3355;background:#3b1019;color:#ffffff}
button.stop-btn:active{background:#7b1627;box-shadow:inset 0 0 14px rgba(255,51,85,.45)}
[data-hold],[data-camhold]{touch-action:none;user-select:none;-webkit-user-select:none}
button.record{border-color:#ff3657;color:#fff;background:#5a1221}
button.stop{border-color:#7b9aaa}
.controls{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:7px;max-width:260px;margin:auto}
.dpad button{height:52px;font-size:18px}
.sensor-list{display:grid;gap:7px}
.sensor{
  display:flex;justify-content:space-between;gap:8px;padding:9px;
  border:1px solid #0b4664;border-radius:7px;background:#041120;font-size:12px
}
.sensor .value{font-weight:800;color:white;text-align:right}
.status{font-size:11px;color:var(--green)}
.status.warn{color:var(--yellow)}
.status.err{color:var(--red)}
.bottom{margin-top:10px;display:grid;grid-template-columns:1fr;gap:10px}

.metric-large{min-height:118px;padding:16px;background:linear-gradient(145deg,#061b2b,#04101c);box-shadow:inset 0 0 18px rgba(0,200,255,.045)}
.metric-large strong{display:block;font-size:30px;line-height:1.2;margin:9px 0 12px;color:#f2fcff;letter-spacing:.2px}
.metric-large strong small{font-size:14px;color:#82a9ba}
.meter{height:8px;background:#09263a;border-radius:99px;overflow:hidden;margin-top:8px}
.meter i{display:block;width:0;height:100%;background:linear-gradient(90deg,#00c8ff,#00e676);border-radius:99px;transition:width .25s ease}
.temp-card{border-color:#5c3c22}.humidity-card{border-color:#14516d}.gas-card{min-height:120px}
.orientation-grid{display:grid;grid-template-columns:1fr 1fr;gap:9px}
.orientation-card{padding:15px 12px;border:1px solid #14516d;border-radius:10px;background:radial-gradient(circle at 80% 0%,rgba(0,200,255,.13),transparent 58%),#041120;min-width:0}
.orient-label{font-size:11px;font-weight:800;letter-spacing:1.2px;color:#00c8ff}
.orientation-card strong{display:block;font-size:30px;margin:10px 0;color:#fff}
.orientation-card strong small{font-size:14px;color:#7ea9ba;margin-left:3px}
.tilt-track{height:8px;background:#0b2a3c;border-radius:99px;overflow:hidden;position:relative}
.tilt-track:after{content:"";position:absolute;left:50%;top:0;bottom:0;width:1px;background:#6e9bad}
.tilt-track i{display:block;height:100%;width:0;background:#00c8ff;transition:width .25s ease}
.axis-note{display:block;color:#7ea9ba;font-size:10px;margin-top:8px}
.imu-status-line{display:flex;align-items:center;gap:8px;margin-top:12px;color:#8db3c4;font-size:11px}
.imu-dot{width:8px;height:8px;border-radius:50%;background:#00e676;box-shadow:0 0 9px #00e676}
.encoder-panel{max-width:none}.encoder-panel .metric-large strong{font-size:27px}

.metricgrid{display:grid;grid-template-columns:1fr 1fr;gap:9px}
.metric{padding:12px;border:1px solid #0b4664;border-radius:8px;background:#041120}
.metric b{display:block;color:var(--cyan);font-size:11px}.metric strong{font-size:18px}
.logs{max-height:260px;overflow:auto;font-size:11px}
.log{padding:7px;border-bottom:1px solid #0b2a3c}
.footer{margin-top:10px;text-align:center;color:#2ce6a0;font-size:11px;letter-spacing:1px}
canvas{display:none}
canvas.radar{display:block;width:100%;height:auto;margin-top:10px;background:#020b17;border:1px solid #086b99;border-radius:8px}
@media(max-width:1100px){
  .layout{grid-template-columns:1fr}nav{display:flex;overflow:auto;position:sticky;top:82px;z-index:8}nav button{min-width:130px}
  .grid{grid-template-columns:1fr 1fr}.bottom{grid-template-columns:1fr 1fr}
}
@media(max-width:700px){
  header{position:relative}.topcards{display:none}
  .grid,.bottom{grid-template-columns:1fr}
  .metric-large{min-height:100px}.metric-large strong,.orientation-card strong{font-size:26px}
  #stream{height:250px}.layout{min-height:0}main{padding:8px}
}
/* ===== v2 additions ===== */
body{background:#01040a}
#bgfx{display:block!important;position:fixed;left:0;top:0;width:100vw;height:100vh;z-index:-1;pointer-events:none}
body::after{content:"";position:fixed;inset:0;z-index:-1;pointer-events:none;background:radial-gradient(ellipse at 50% 45%,transparent 50%,rgba(0,3,10,.6) 100%)}
header{backdrop-filter:blur(6px)}
body.alarm header{border-bottom-color:#ff3355;box-shadow:0 2px 22px rgba(255,51,85,.35)}
#alerts{display:flex;flex-direction:column;gap:6px;margin-bottom:10px}
#alerts:empty{display:none}
.alert{padding:10px 14px;border-radius:10px;font-weight:800;font-size:13px;letter-spacing:.6px;border:1px solid;animation:apulse 1.3s infinite}
.alert.crit{border-color:#ff3355;background:rgba(80,8,22,.86);color:#ffd5dc}
.alert.warn{border-color:#ffd740;background:rgba(70,55,0,.82);color:#fff1b0}
@keyframes apulse{50%{box-shadow:0 0 18px rgba(255,120,120,.45)}}
.hud{position:absolute;left:8px;right:8px;top:8px;display:flex;justify-content:space-between;gap:6px;pointer-events:none;font:700 11px Arial;color:#9ff}
.hud b{background:rgba(0,10,20,.62);border:1px solid #0a7aa8;border-radius:6px;padding:3px 7px}
.hudbar{position:absolute;left:10%;right:10%;bottom:10px;height:6px;background:rgba(0,0,0,.55);border-radius:9px;overflow:hidden;pointer-events:none}
.hudbar i{display:block;height:100%;width:0;background:#00e676;transition:width .3s,background .3s}
.camwrap:fullscreen{display:flex;align-items:center;justify-content:center;background:#000}
.camwrap:fullscreen #stream{height:100vh;object-fit:contain}
.kv{display:flex;justify-content:space-between;gap:10px;padding:8px 2px;border-bottom:1px solid #0b2a3c;font-size:12px;color:#9fc3d3}
.kv b{color:#fff;text-align:right}
.note{color:#7ea9ba;display:block;margin-top:8px;font-size:11px}
canvas.hz{display:block;margin:4px auto 8px;max-width:100%}
canvas.mapc{display:block;width:100%;height:auto;margin-top:8px;background:#020b17;border:1px solid #086b99;border-radius:8px}
canvas.spark{display:block;width:100%;height:70px;background:#030e1b;border:1px solid #0b3a52;border-radius:6px}
.sparkgrid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:10px}
.sp b{display:flex;justify-content:space-between;font-size:11px;color:var(--cyan);margin-bottom:4px}
.sp b span{color:#fff}
.mbar{display:flex;gap:7px;flex-wrap:wrap;margin-top:8px}
.setgrid{display:grid;grid-template-columns:1fr 1fr;gap:0 26px}
.set-row{display:flex;justify-content:space-between;align-items:center;gap:10px;padding:9px 2px;border-bottom:1px solid #0b2a3c;font-size:13px}
.set-row small{display:block;color:#7ea9ba;font-size:10px}
.set-row input[type=number],.set-row select{background:#041120;color:#fff;border:1px solid #0a6e9e;border-radius:6px;padding:7px;width:110px}
.set-row input[type=range]{width:140px}
.set-row input[type=checkbox]{width:20px;height:20px}
@media(max-width:700px){.setgrid{grid-template-columns:1fr}.hud b{font-size:10px;padding:2px 5px}}
@media(prefers-reduced-motion:reduce){.alert{animation:none}}
@media(min-width:701px){.topcard,.panel{background:linear-gradient(145deg,rgba(5,26,48,.74),rgba(3,12,25,.70));backdrop-filter:blur(3px)}nav{background:rgba(2,11,23,.55)}}
/* ===== pro layout ===== */
header{gap:12px;padding:10px 18px;min-height:78px;background:linear-gradient(90deg,rgba(3,16,31,.92),rgba(6,33,63,.92) 55%,rgba(3,16,31,.92));border-bottom:1px solid #0b7db3;flex-wrap:wrap}
.brand{display:flex;align-items:center;gap:12px;margin-right:auto}.brand svg{width:46px;height:46px;stroke:#38e8ff;fill:none;stroke-width:2;stroke-linecap:round;stroke-linejoin:round}.brand h1{margin:0;font-size:30px;letter-spacing:2px}.brand small{color:#38e8ff;letter-spacing:2px;font-size:11px}
.hc{display:flex;gap:10px;align-items:center;padding:8px 14px;border:1px solid #0d6e9e;border-radius:12px;background:rgba(3,20,40,.7);font-size:12px;line-height:1.35;color:#a9d9ea}.hc b{display:block;color:#fff;font-size:13px}.hc i{font-style:normal;font-size:11px}.hc svg.ic{width:28px;height:28px;margin:0}
.autobtn,.gear{border:1px solid #0d6e9e;background:#071a30;color:#fff;border-radius:12px;padding:10px 14px;font-weight:800;cursor:pointer;letter-spacing:1px}.autobtn.on{border-color:#38e8ff;box-shadow:0 0 16px rgba(56,232,255,.35)}.gear svg.ic{margin:0;width:24px;height:24px}
.panel{border-color:#0b7db3;position:relative;box-shadow:0 0 18px rgba(0,170,255,.14),inset 0 0 22px rgba(0,120,200,.06)}
.panel::after{content:"";position:absolute;right:-1px;bottom:-1px;width:16px;height:16px;border-right:2px solid #ff9f1c;border-bottom:2px solid #ff9f1c;border-radius:0 0 12px 0;pointer-events:none}
.title{text-transform:uppercase;display:flex;align-items:center}.title span{color:#fff}
.kpis{display:grid;grid-template-columns:repeat(6,1fr);gap:10px;margin-bottom:10px}
.kpi{display:flex;gap:12px;align-items:center;padding:12px}.kpi>svg.ic{width:34px;height:34px;padding:9px;border:1px solid #0ea5d6;border-radius:50%;box-sizing:content-box;margin:0;flex:none}.kpi>div{min-width:0;flex:1}
.kpi small{color:#9cc9dc;font-size:11px;letter-spacing:1px;display:block}.kpi strong{font-size:24px;display:block;line-height:1.2}.kpi em{font-style:normal;font-size:12px;color:#35e08a}
.l0,.l0.rk{color:#35e08a}.l1{color:#ffc542}.l2{color:#ff4d5e}.l-1{color:#7ea9ba}.rk{font-size:12px}
.dash{display:grid;grid-template-columns:repeat(12,1fr);gap:10px;margin-bottom:10px;align-items:start}
.c3{grid-column:span 3}.c4{grid-column:span 4}.c5{grid-column:span 5}.c12{grid-column:span 12;margin-bottom:10px}
.dp{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:300px;margin:6px auto}.dp button{min-height:56px}
button.round{border-radius:50%;aspect-ratio:1;padding:0;font-size:12px}button.stopb{border-color:#ff3355;background:#3b1019;color:#fff}
button.fw{border-color:#35e08a;background:#0b3a22}button.bw{border-color:#ff4d5e;background:#3b1019}
.tiles{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:8px}.tile{padding:10px;border:1px solid #0b4664;border-radius:9px;background:#041120}.tile small{color:#8db3c4;font-size:10px;letter-spacing:1px}.tile strong{display:block;font-size:20px;margin:4px 0}
.mini{display:flex;justify-content:space-between;gap:6px;flex-wrap:wrap;font-size:11px;color:#8db3c4;margin-top:8px}.mini b{color:#fff}
.footer{padding:10px;letter-spacing:2px;color:#38e8ff}
@media(max-width:1250px){.kpis{grid-template-columns:repeat(3,1fr)}.c3,.c4,.c5{grid-column:span 6}}
@media(max-width:700px){.kpis{grid-template-columns:repeat(2,1fr)}.c3,.c4,.c5{grid-column:span 12}.hc{display:none}.brand h1{font-size:22px}.kpi strong{font-size:19px}}

body{background:#020a18}
.panel{background:linear-gradient(180deg,rgba(8,30,58,.9),rgba(3,14,30,.94));border:1px solid rgba(38,140,220,.55);border-radius:10px;box-shadow:0 0 0 1px rgba(0,0,0,.5),0 0 24px rgba(0,110,200,.16);backdrop-filter:none!important;display:flex;flex-direction:column;min-width:0}
.panel::before{content:"";position:absolute;left:-1px;top:-1px;width:16px;height:16px;border-left:2px solid #38e8ff;border-top:2px solid #38e8ff;border-radius:10px 0 0 0;pointer-events:none}
.title{font-size:14px;letter-spacing:1.4px;padding-bottom:8px;margin-bottom:10px;border-bottom:1px solid rgba(38,140,220,.25)}.title .tr{margin-left:auto;font-size:12px;letter-spacing:0;color:#bfe4f5}
.row2{display:grid;grid-template-columns:minmax(0,5fr) minmax(0,3fr) minmax(0,4fr);gap:10px;margin-bottom:10px}
.row3{display:grid;grid-template-columns:minmax(0,3.6fr) minmax(0,2.8fr) minmax(0,2.1fr) minmax(0,1.9fr);gap:10px;margin-bottom:10px}
.stack{display:flex;flex-direction:column;gap:10px;min-width:0}.stack>.panel{flex:1 0 auto}.kpi{flex-direction:row}[hidden]{display:none!important}
nav button.active{background:linear-gradient(90deg,#1c86f2,#0c4fa6);box-shadow:0 0 18px rgba(28,134,242,.45)}
.camwrap{position:relative;flex:1;min-height:320px;border-radius:8px;overflow:hidden;border:1px solid #14507a;background:#000}
.camwrap #stream{width:100%;height:100%;min-height:320px;object-fit:contain;display:block}
.chip{position:absolute;bottom:12px;background:rgba(2,12,26,.8);border:1px solid #1b6fb0;border-radius:8px;padding:6px 10px;font-size:12px}.chip.bl{left:12px}.chip.br{right:12px}.hudbar{bottom:54px}
.two{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.ring{display:grid;grid-template-columns:repeat(3,1fr);width:168px;aspect-ratio:1;border-radius:50%;border:2px solid #1ea0ff;box-shadow:0 0 18px rgba(30,160,255,.35),inset 0 0 18px rgba(30,160,255,.18);background:rgba(4,22,44,.6);overflow:hidden;flex:none}
.ring button{border:none!important;background:transparent!important;color:#fff;font-size:16px;min-height:0!important;padding:0;cursor:pointer;border-radius:0!important}
.ring .mid{border:2px solid #1ea0ff!important;border-radius:50%!important;font-size:10px;font-weight:800;color:#bfe4f5}
.cc{display:flex;gap:14px;align-items:center;justify-content:space-around;margin:14px 0;flex:1}
.sl{display:flex;gap:16px}.sl>div{text-align:center;font-size:11px;color:#9cc9dc}.vbar{width:8px;height:110px;background:#0b2a44;border-radius:9px;position:relative;margin:6px auto;overflow:hidden}.vbar i{position:absolute;bottom:0;left:0;right:0;background:#2ea8ff}
.rc{display:flex;gap:14px;align-items:center;justify-content:space-around;flex-wrap:wrap;flex:1}.rbt{display:flex;flex-direction:column;gap:8px;min-width:130px}
.stopbar{margin-top:12px;min-height:54px;border-radius:10px;border:1px solid #ff3355;background:linear-gradient(180deg,#5a1221,#2c0912);color:#ff5570;font-weight:900;font-size:18px;letter-spacing:2px;cursor:pointer}
.kpi{min-height:92px}.kpi em.l1{color:#ffc542}.kpi em.l2{color:#ff4d5e}.kpi em.l-1{color:#7ea9ba}
.tiles{grid-template-columns:repeat(3,1fr)}.tile strong{font-size:16px}
.sensor{padding:5px 8px;font-size:12px}.logs{max-height:150px}
.foot{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap;padding:10px 16px;border:1px solid rgba(38,140,220,.4);border-radius:10px;background:rgba(3,14,30,.85);font-size:12px;color:#bfe4f5;letter-spacing:0}
.foot .tag{color:#38e8ff;letter-spacing:3px}.foot .fb svg.ic{width:20px;height:20px;vertical-align:middle}.foot small{display:block}
.sig{display:inline-flex;gap:3px;align-items:flex-end;margin:0 16px 0 8px;vertical-align:bottom}.sig i{width:5px;background:#17415f;display:block}.sig i:nth-child(1){height:6px}.sig i:nth-child(2){height:10px}.sig i:nth-child(3){height:14px}.sig i:nth-child(4){height:18px}.sig i.on{background:#35e08a}
@media(max-width:1300px){.row2{grid-template-columns:1fr 1fr}.row2>:first-child{grid-column:span 2}.row3{grid-template-columns:1fr 1fr}.kpis{grid-template-columns:repeat(3,1fr)}}
@media(max-width:800px){.row2,.row3{grid-template-columns:1fr}.row2>:first-child{grid-column:auto}.kpis{grid-template-columns:repeat(2,1fr)}.foot .tag{display:none}}

#alerts{display:none!important}
body{background:#031330}
.panel{background:linear-gradient(180deg,rgba(11,44,90,.78),rgba(4,20,46,.86));border-color:rgba(60,160,240,.6)}
.brand svg.rv{width:64px;height:48px}.foot .fb{display:flex;align-items:center;gap:10px}.foot svg.rv{width:44px;height:32px}
.row2{grid-template-columns:minmax(0,4.6fr) minmax(0,4fr) minmax(0,3fr)}
.row3{grid-template-columns:minmax(0,3.5fr) minmax(0,2.2fr) minmax(0,2.5fr) minmax(0,1.8fr)}.kpi em.rt{color:#9cc9dc;font-size:11px;display:block}
.pad{display:grid;grid-template-columns:1fr 1.1fr 1fr;grid-template-rows:1fr 1fr 1fr;gap:10px;flex:1;min-height:320px}
.pad2{display:grid;grid-template-columns:1fr 1fr;grid-template-rows:1fr 1fr;gap:10px;flex:1;min-height:240px;margin-bottom:10px}
.pb{border:1px solid #2f8ff0;border-radius:10px;background:linear-gradient(180deg,#10508f,#082f5e);color:#eaf6ff;font-weight:800;letter-spacing:1.5px;font-size:14px;cursor:pointer;box-shadow:inset 0 1px 0 rgba(255,255,255,.14),0 0 14px rgba(47,143,240,.25);touch-action:none;user-select:none;min-height:56px}
.pad .pb{font-size:19px}.pb.pressed,.pb:active{background:linear-gradient(180deg,#2aa6ff,#0e63c9);box-shadow:0 0 24px rgba(56,232,255,.65)}
.pb.stp{border-color:#ff7b8d;background:linear-gradient(180deg,#43172c,#25091a);color:#ffb3c0}.pb.stp:active{background:#6b1d36}
.dials{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:6px}.dw{position:relative;text-align:center}.dw canvas{width:100%;height:auto;display:block}
.dt{position:absolute;left:0;right:0;top:48%;transform:translateY(-50%)}.dt small{display:block;font-size:10px;letter-spacing:1.5px;color:#9cc9dc}.dt b{font-size:24px}
.whl{display:grid;grid-template-columns:1fr 1fr;gap:10px;text-align:center}.whl canvas{width:100%;max-width:130px;height:auto;margin:auto;display:block}.whl strong{display:block;font-size:22px}.whl small{color:#9cc9dc;font-size:10px;letter-spacing:1.5px;display:block}.whl small b{color:#fff}
.scd{display:flex;justify-content:space-between;align-items:center;padding:10px 14px;margin-top:10px;border:1px solid #2f8ff0;border-radius:10px;background:rgba(6,34,70,.7)}.scd small{letter-spacing:1.5px;color:#9cc9dc}.scd b{font-size:26px;color:#38e8ff}
.scanp{flex:2 0 auto!important}.scanp canvas.radar{width:100%;height:auto}
@media(max-width:700px){.row2,.row3{grid-template-columns:1fr}}
.row2{grid-template-columns:minmax(0,1fr) minmax(0,1fr)}
.row3{grid-template-columns:minmax(0,4.2fr) minmax(0,2.1fr) minmax(0,2.3fr) minmax(0,1.7fr)}
.ctl{display:flex;flex-direction:column;gap:10px;flex:1}.ctl .pad{min-height:230px}
.sub{font-size:12px;letter-spacing:1.5px;color:#38e8ff;font-weight:700}
.pt4{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}.pt4 .pb{min-height:56px;font-size:12px}
.spd{display:flex;align-items:center;gap:12px}.spd input{flex:1}.spd b{min-width:34px}
canvas.mapc{touch-action:pan-y;cursor:grab}select.ctrl{width:auto}
.tabs{display:flex;gap:6px;flex-wrap:wrap;margin-bottom:8px}.tabs button{border:1px solid #1b6fb0;background:#071a30;color:#bfe4f5;border-radius:8px;padding:7px 10px;font-size:11px;font-weight:700;cursor:pointer}.tabs button.on{background:linear-gradient(180deg,#2aa6ff,#0e63c9);color:#fff;box-shadow:0 0 14px rgba(56,232,255,.45)}
canvas.envc{display:block;width:100%;height:200px;background:#030e1b;border:1px solid #0b3a52;border-radius:8px}.envs{display:flex;justify-content:space-between;gap:6px;flex-wrap:wrap;font-size:11px;color:#8db3c4;margin-top:8px}.envs b{color:#fff}
.row4{margin-bottom:10px;display:flex}.row4>.panel{flex:1}.row4 canvas.radar{max-height:380px}
.stack>.panel{flex:1 1 auto}
canvas.mapc{flex:1 1 0;height:0;min-height:300px}canvas.envc{flex:1 1 0;height:0;min-height:170px}
.panel>.dials,.panel>.whl{flex:1;align-items:center;align-content:center}
.panel>.sensor-list{flex:1;display:flex;flex-direction:column;justify-content:space-between;gap:4px}
.panel>.logs{flex:1;min-height:90px;max-height:200px}
.panel>.kv:last-of-type{border-bottom:0}
.hzg{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-bottom:6px}.hzt{padding:8px 10px;border:1px solid #0b4664;border-radius:8px;background:#041120}.hzt small{display:block;font-size:10px;letter-spacing:1.5px;color:#8db3c4;margin-bottom:3px}.hzt b{font-size:13px}
canvas.envc{min-height:130px!important}.sensor{padding:3px 8px!important;font-size:11px!important}.panel>.sensor-list{gap:3px}
.dials{gap:6px}.title{margin-bottom:8px}
.row3{grid-template-columns:minmax(0,3.7fr) minmax(0,2.5fr) minmax(0,2.4fr) minmax(0,1.8fr)}.whl canvas{max-width:160px}
.scbar{display:flex;justify-content:space-between;align-items:center;gap:10px;margin-bottom:8px;font-size:12px;color:#9cc9dc;flex-wrap:wrap}.scbar button.on{background:linear-gradient(180deg,#2aa6ff,#0e63c9);color:#fff;box-shadow:0 0 14px rgba(56,232,255,.45)}
header{position:relative}header::after{content:"";position:absolute;left:0;right:0;bottom:0;height:4px;background:repeating-linear-gradient(45deg,#ffc542 0 10px,#0b1a2b 10px 20px);opacity:.85}
.brand h1{font-size:24px;white-space:normal;line-height:1.1}
.camMsg{position:absolute;inset:0;z-index:5;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:10px;padding:20px;text-align:center;background:rgba(2,10,22,.9);font-size:13px;color:#d5ecfb}.camMsg b{color:#ff8f8f;font-size:16px}.status.ni{color:#7ea9ba}
.status:not(.err):not(.ni):not(.warn):not(:empty)::before{content:'';display:inline-block;width:7px;height:7px;border-radius:50%;background:#2cff7a;margin-right:6px;box-shadow:0 0 7px #2cff7a;animation:blp 1.2s infinite}@keyframes blp{0%,100%{opacity:1}50%{opacity:.2}}.mini{background:#0b3a5c;color:#bfe4f5;border:1px solid #14516d;border-radius:8px;padding:4px 8px;font-size:11px;cursor:pointer}
/* v8.24: fixed heights so the page never jumps up and down when numbers or text change */
html{scrollbar-gutter:stable}
.kpi{min-height:96px}
.kpi em,.kpi small{white-space:nowrap;overflow:hidden;text-overflow:ellipsis;max-width:100%}
.kpi strong{white-space:nowrap}
.camwrap{height:360px;min-height:360px;flex:none}
.camwrap #stream{height:360px;min-height:360px}
.logs,.panel>.logs{height:160px;min-height:160px;max-height:160px;overflow-y:auto}
.hold-btn{touch-action:none;-webkit-user-select:none;user-select:none}
#safeNote{min-height:18px;font-size:12px;color:#ffd740;padding:2px 4px}
@media(max-width:700px){.camwrap,.camwrap #stream{height:250px;min-height:250px}}
</style>
<style id="v841">
#miniPad{position:fixed;left:10px;bottom:12px;z-index:60;width:170px;padding:8px 8px 10px;border:1px solid rgba(56,232,255,.65);border-radius:14px;background:rgba(3,16,34,.88);box-shadow:0 0 18px rgba(0,150,230,.35);backdrop-filter:blur(3px);user-select:none;-webkit-user-select:none;touch-action:none}
#miniPad small{display:block;text-align:center;letter-spacing:2px;font-size:10px;color:#7fd8ff;margin-bottom:6px}
#miniPad .mp{display:grid;grid-template-columns:repeat(3,1fr);gap:6px}
#miniPad button{height:44px;border-radius:10px;border:1px solid #1c86f2;background:linear-gradient(180deg,#0e3a6d,#082448);color:#fff;font-weight:900;font-size:18px;cursor:pointer;touch-action:none}
#miniPad button.pressed,#miniPad button:active{background:#1c86f2;box-shadow:0 0 14px #38e8ff}
#miniPad button.mstop{background:#5a1020;border-color:#ff3355;font-size:11px}
@media(max-width:700px){#miniPad{width:132px;left:6px;bottom:6px;padding:6px}#miniPad button{height:38px;font-size:16px}#miniPad small{display:none}}
.row4 canvas.radar{max-height:none!important;width:100%!important;max-width:1100px;height:auto!important;aspect-ratio:1200/620;margin:10px auto 0!important;border-width:2px}
.scd b{font-size:34px!important;text-shadow:0 0 16px rgba(56,232,255,.6)}
.scd small{font-size:14px!important}
.ghelp{margin:10px 0 0;padding:10px 14px;border:1px solid rgba(56,140,220,.5);border-radius:10px;background:rgba(4,20,44,.7);font-size:12.5px;line-height:1.55;color:#bcd9ea}
.ghelp b{color:#38e8ff}
</style>
</head>
<body>
<canvas id="bgfx"></canvas>
<svg width="0" height="0" style="position:absolute" aria-hidden="true"><defs><symbol id="i-grid" viewBox="0 0 24 24"><rect x="3" y="3" width="7" height="7"/><rect x="14" y="3" width="7" height="7"/><rect x="14" y="14" width="7" height="7"/><rect x="3" y="14" width="7" height="7"/></symbol><symbol id="i-camera" viewBox="0 0 24 24"><path d="M23 19a2 2 0 0 1-2 2H3a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2h4l2-3h6l2 3h4a2 2 0 0 1 2 2z"/><circle cx="12" cy="13" r="4"/></symbol><symbol id="i-nav" viewBox="0 0 24 24"><polygon points="3 11 22 2 13 21 11 13 3 11"/></symbol><symbol id="i-pulse" viewBox="0 0 24 24"><polyline points="22 12 18 12 15 21 9 3 6 12 2 12"/></symbol><symbol id="i-map" viewBox="0 0 24 24"><polygon points="1 6 1 22 8 18 16 22 23 18 23 2 16 6 8 2 1 6"/><line x1="8" y1="2" x2="8" y2="18"/><line x1="16" y1="6" x2="16" y2="22"/></symbol><symbol id="i-file" viewBox="0 0 24 24"><path d="M14 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V8z"/><polyline points="14 2 14 8 20 8"/><line x1="16" y1="13" x2="8" y2="13"/><line x1="16" y1="17" x2="8" y2="17"/></symbol><symbol id="i-sliders" viewBox="0 0 24 24"><line x1="4" y1="21" x2="4" y2="14"/><line x1="4" y1="10" x2="4" y2="3"/><line x1="12" y1="21" x2="12" y2="12"/><line x1="12" y1="8" x2="12" y2="3"/><line x1="20" y1="21" x2="20" y2="16"/><line x1="20" y1="12" x2="20" y2="3"/><line x1="1" y1="14" x2="7" y2="14"/><line x1="9" y1="8" x2="15" y2="8"/><line x1="17" y1="16" x2="23" y2="16"/></symbol><symbol id="i-wifi" viewBox="0 0 24 24"><path d="M5 12.55a11 11 0 0 1 14.08 0"/><path d="M1.42 9a16 16 0 0 1 21.16 0"/><path d="M8.53 16.11a6 6 0 0 1 6.95 0"/><line x1="12" y1="20" x2="12.01" y2="20"/></symbol><symbol id="i-cpu" viewBox="0 0 24 24"><rect x="4" y="4" width="16" height="16" rx="2"/><rect x="9" y="9" width="6" height="6"/><line x1="9" y1="1" x2="9" y2="4"/><line x1="15" y1="1" x2="15" y2="4"/><line x1="9" y1="20" x2="9" y2="23"/><line x1="15" y1="20" x2="15" y2="23"/><line x1="20" y1="9" x2="23" y2="9"/><line x1="20" y1="14" x2="23" y2="14"/><line x1="1" y1="9" x2="4" y2="9"/><line x1="1" y1="14" x2="4" y2="14"/></symbol><symbol id="i-clock" viewBox="0 0 24 24"><circle cx="12" cy="12" r="10"/><polyline points="12 6 12 12 16 14"/></symbol><symbol id="i-move" viewBox="0 0 24 24"><polyline points="5 9 2 12 5 15"/><polyline points="9 5 12 2 15 5"/><polyline points="15 19 12 22 9 19"/><polyline points="19 9 22 12 19 15"/><line x1="2" y1="12" x2="22" y2="12"/><line x1="12" y1="2" x2="12" y2="22"/></symbol><symbol id="i-target" viewBox="0 0 24 24"><circle cx="12" cy="12" r="10"/><circle cx="12" cy="12" r="6"/><circle cx="12" cy="12" r="2"/></symbol><symbol id="i-check" viewBox="0 0 24 24"><path d="M22 11.08V12a10 10 0 1 1-5.93-9.14"/><polyline points="22 4 12 14.01 9 11.01"/></symbol><symbol id="i-thermo" viewBox="0 0 24 24"><path d="M14 14.76V3.5a2.5 2.5 0 0 0-5 0v11.26a4.5 4.5 0 1 0 5 0z"/></symbol><symbol id="i-drop" viewBox="0 0 24 24"><path d="M12 2.69l5.66 5.66a8 8 0 1 1-11.31 0z"/></symbol><symbol id="i-cloud" viewBox="0 0 24 24"><path d="M18 10h-1.26A8 8 0 1 0 9 20h9a5 5 0 0 0 0-10z"/></symbol><symbol id="i-compass" viewBox="0 0 24 24"><circle cx="12" cy="12" r="10"/><polygon points="16.24 7.76 14.12 14.12 7.76 16.24 9.88 9.88 16.24 7.76"/></symbol><symbol id="i-radar" viewBox="0 0 24 24"><circle cx="12" cy="12" r="10"/><circle cx="12" cy="12" r="6"/><line x1="12" y1="12" x2="19" y2="5"/></symbol><symbol id="i-zap" viewBox="0 0 24 24"><polygon points="13 2 3 14 12 14 11 22 21 10 12 10 13 2"/></symbol><symbol id="i-disc" viewBox="0 0 24 24"><circle cx="12" cy="12" r="10"/><circle cx="12" cy="12" r="3"/></symbol></defs></svg>
<header><div class="brand"><svg viewBox="0 0 64 48" class="rv"><defs><linearGradient id="rg" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#38e8ff"/><stop offset="1" stop-color="#1c86f2"/></linearGradient></defs><g fill="none" stroke="url(#rg)" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M12 28h40l-3-9H17z" fill="rgba(56,232,255,.12)"/><path d="M32 19V10M24 10a8 7 0 0 1 16 0zM22 10h20"/><path d="M47 19l6-11M53 8v-3"/><path d="M8 33h48M16 33l-3 4M48 33l3 4"/><circle cx="14" cy="39" r="5.5"/><circle cx="32" cy="39" r="5.5"/><circle cx="50" cy="39" r="5.5"/><circle cx="32" cy="5" r="1.8" fill="#ffc542" stroke="none"/></g></svg><div><h1>MINE SAFETY RESCUE ROVER</h1><small>UNDERGROUND HAZARD MONITORING &amp; RESCUE</small></div></div>
<div class="hc"><svg class="ic"><use href="#i-wifi"/></svg><div>WiFi<b>ROVER_MASTER</b><i class="ok">Connected</i></div></div>
<div class="hc"><svg class="ic"><use href="#i-cpu"/></svg><div>DEVKIT<b id="ip">...</b><i id="nanoTop" class="bad">WAITING</i></div></div>
<div class="hc"><svg class="ic"><use href="#i-clock"/></svg><div><b id="clock">--</b>Mission Time: <span id="mission">00:00:00</span></div></div>
<button class="gear" onclick="setView('set')" aria-label="Settings"><svg class="ic"><use href="#i-sliders"/></svg></button></header>
<div id="miniPad" aria-label="Small control panel"><small>CONTROL</small><div class="mp">
<span></span><button class="hold-btn" data-hold="F" title="Forward">F</button><span></span>
<button class="hold-btn" data-hold="L" title="Left">L</button><button class="mstop" onclick="motor('S')" title="Stop">STOP</button><button class="hold-btn" data-hold="R" title="Right">R</button>
<span></span><button class="hold-btn" data-hold="B" title="Backward">B</button><span></span></div></div>
<div class="layout">
<nav>
<button class="active"><svg class="ic"><use href="#i-grid"/></svg>Dashboard</button>
<button><svg class="ic"><use href="#i-camera"/></svg>Live Camera</button>
<button><svg class="ic"><use href="#i-nav"/></svg>Navigation</button>
<button><svg class="ic"><use href="#i-pulse"/></svg>Sensors</button>
<button><svg class="ic"><use href="#i-map"/></svg>Map</button>
<button><svg class="ic"><use href="#i-file"/></svg>Logs</button>
<button><svg class="ic"><use href="#i-sliders"/></svg>Settings</button>
</nav>
<main><div id="alerts"></div><div class="kpis" data-v="dash cam nav sens map"><div class="panel kpi"><svg class="ic"><use href="#i-zap"/></svg><div><small>MOTOR BATTERY</small><strong><span id="batPct">--</span>%</strong><div class="meter"><i id="batbar"></i></div><em><span id="v1">--</span> V</em><em class="rt">Runtime: <span id="batEta">--</span></em></div></div><div class="panel kpi"><svg class="ic"><use href="#i-cpu"/></svg><div><small>BOARD BATTERY</small><strong><span id="batPct2">--</span>%</strong><div class="meter"><i id="bat2bar"></i></div><em><span id="v2">--</span> V</em></div></div><div class="panel kpi"><svg class="ic"><use href="#i-thermo"/></svg><div><small>TEMPERATURE</small><strong><span id="temp">--</span> °C</strong><em id="tSt">--</em><div class="meter"><i id="tempbar"></i></div></div></div><div class="panel kpi"><svg class="ic"><use href="#i-drop"/></svg><div><small>HUMIDITY</small><strong><span id="hum">--</span> %</strong><em id="hSt">--</em><div class="meter"><i id="hbar"></i></div></div></div><div class="panel kpi"><svg class="ic"><use href="#i-cloud"/></svg><div><small>GAS LEVEL (RAW)</small><strong id="gas">--</strong><em id="gasLevel" class="status">--</em><div class="meter"><i id="gasbar"></i></div></div></div><div class="panel kpi"><svg class="ic"><use href="#i-radar"/></svg><div><small>DISTANCE (FRONT)</small><strong><span id="dist">--</span> cm</strong><em id="dSt">--</em></div></div></div><div class="row2"><section class="panel " data-v="dash cam"><div class="title"><svg class="ic"><use href="#i-camera"/></svg><span>LIVE CAMERA</span><span class="tr">FPS: <b id="fps">--</b> <b id="recDot" style="display:none;color:#ff3355">&#9679; REC</b></span></div><div class="camwrap"><img id="stream" src="data:image/gif;base64,R0lGODlhAQABAAAAACw=" alt="Camera"><div class="hud"><b id="hudFront">FRONT --</b><b id="hudBat">BAT --</b><b id="hudTilt">TILT --</b></div><div class="hudbar"><i id="hudBar"></i></div><div id="camMsg" class="camMsg" hidden><b>Camera not working</b><span id="camMsgTxt"></span><button class="ctrl" onclick="camRetry()">Retry camera</button></div><div class="chip bl">Pan: <b id="panV">--</b>° &nbsp;|&nbsp; Tilt: <b id="tiltV">--</b>°</div><div class="chip br">Quality: <b id="camQL">--</b></div></div><div class="cambar"><button id="recBtn" class="ctrl record" onclick="startRecording()">Start Recording</button><button id="stopBtn" class="ctrl stop" onclick="stopRecording()" disabled>Stop</button><button class="ctrl" onclick="snapshot()">Capture Photo</button><span id="recTime" style="padding:10px;color:#ff5570">00:00</span></div></section><section class="panel " data-v="dash cam nav"><div class="title"><svg class="ic"><use href="#i-move"/></svg><span>CONTROL PANEL</span></div><div class="ctl"><div class="sub">ROVER MOVEMENT</div><div class="pad"><button class="pb hold-btn" data-hold="F" style="grid-area:1/2">FORWARD</button><button class="pb hold-btn" data-hold="L" style="grid-area:2/1">LEFT</button><button class="pb stp" style="grid-area:2/2" onclick="motor('S')">STOP</button><button class="pb hold-btn" data-hold="R" style="grid-area:2/3">RIGHT</button><button class="pb hold-btn" data-hold="B" style="grid-area:3/2">BACKWARD</button></div><div class="sub">CAMERA PAN / TILT</div><div class="pt4"><button class="pb hold-btn" data-camhold="PANL" style="">&#9664; PAN LEFT</button><button class="pb hold-btn" data-camhold="PANR" style="">PAN RIGHT &#9654;</button><button class="pb hold-btn" data-camhold="TILTU" style="">&#9650; TILT UP</button><button class="pb hold-btn" data-camhold="TILTD" style="">&#9660; TILT DOWN</button><button class="pb" style="grid-column:1/-1" onclick="cam('PANC');setTimeout(()=>cam('TILTC'),200)">CENTER CAMERA</button></div><button class="pb" onclick="markPoint()">MARK POINT ON MAP</button></div><small class="note">Press and hold to move. Release to stop.</small></section></div><div class="row3"><section class="panel " data-v="dash nav map"><div class="title"><svg class="ic"><use href="#i-map"/></svg><span>3D ENVIRONMENT MAP</span></div><canvas id="mapCanvas" class="mapc" width="760" height="640"></canvas><div class="mbar"><select id="mapMode" class="ctrl" onchange="MAP.mode=this.value;drawMap()"><option value="3d">3D view</option><option value="2d">2D view</option></select><button class="ctrl" onclick="mapRot(-.3)">&#8634;</button><button class="ctrl" onclick="mapRot(.3)">&#8635;</button><button class="ctrl" onclick="mapZoom(-1)">Zoom -</button><button class="ctrl" onclick="mapZoom(1)">Zoom +</button><button class="ctrl" onclick="odoReset()">Clear</button><button id="rtbBtn" class="ctrl" onclick="rtbToggle()">RETURN TO BASE</button></div><div class="mini"><span>DIST <b id="odoDist">0.00</b> m</span><span>SPEED <b id="odoSpd">0</b> cm/s</span><span>HDG <b id="odoHdg">0</b>°</span><span>DEPTH <b id="odoZ">0.00</b> m</span><span>TO BASE <b id="baseD">--</b> m <b id="baseA">&#8593;</b></span><span>L/R <b id="odoBal">--</b></span></div></section><div class="stack"><section class="panel " data-v="dash sens nav"><div class="title"><svg class="ic"><use href="#i-disc"/></svg><span>WHEEL ENCODER</span></div><div class="whl"><div><canvas id="wheelL" width="130" height="130"></canvas><small>LEFT WHEEL</small><strong id="left">--</strong><small>RPM <b id="rpmL">0</b></small></div><div><canvas id="wheelR" width="130" height="130"></canvas><small>RIGHT WHEEL</small><strong id="right">--</strong><small>RPM <b id="rpmR">0</b></small></div></div></section><section class="panel " data-v="dash sens"><div class="title"><svg class="ic"><use href="#i-pulse"/></svg><span>MPU6500 ORIENTATION</span></div><div class="dials"><div class="dw"><canvas id="pitchGauge" width="190" height="170"></canvas><div class="dt"><small>PITCH</small><b><span id="pitch">--</span>°</b></div></div><div class="dw"><canvas id="rollGauge" width="190" height="170"></canvas><div class="dt"><small>ROLL</small><b><span id="roll">--</span>°</b></div></div></div><div class="kv"><span>Stability</span><b id="hzState">--</b></div><div class="kv"><span>Pitch / Roll</span><b id="hzTxt">--</b></div><div class="kv"><span>Raw accel (g) X / Y / Z</span><b id="mpuRaw">--</b></div><div class="kv"><span>Raw gyro (&deg;/s) X / Y / Z</span><b id="mpuGyr">--</b></div><div class="kv"><span>Level zero</span><button class="mini" id="lvlBtn" onclick="setLevel()">SET LEVEL (rover on flat ground)</button></div></section></div><div class="stack"><section class="panel " data-v="dash sens"><div class="title"><svg class="ic"><use href="#i-pulse"/></svg><span>ENVIRONMENT GRAPHS</span></div><div class="tabs" id="envTabs"><button class="on" data-k="T" onclick="envTab('T')">Temperature</button><button class="" data-k="H" onclick="envTab('H')">Humidity</button><button class="" data-k="G" onclick="envTab('G')">Gas</button><button class="" data-k="V" onclick="envTab('V')">Battery V</button><button class="" data-k="D" onclick="envTab('D')">Distance</button></div><canvas id="envChart" class="envc" width="420" height="200"></canvas><div class="envs"><span>NOW <b id="envNow">--</b></span><span>MIN <b id="envMin">--</b></span><span>MAX <b id="envMax">--</b></span><span>AVG <b id="envAvg">--</b></span></div><small class="note">Last ~3 minutes, updated live from the rover sensors.</small></section><section class="panel c4" data-v="dash sens"><div class="title"><svg class="ic"><use href="#i-target"/></svg><span>HAZARD &amp; RISK</span></div><div class="hzg"><div class="hzt"><small>GAS</small><b id="rkGas" class="rk">--</b></div><div class="hzt"><small>HEAT</small><b id="rkHeat" class="rk">--</b></div><div class="hzt"><small>SLOPE / TILT</small><b id="rkSlope" class="rk">--</b></div><div class="hzt"><small>OBSTACLE</small><b id="rkObs" class="rk">--</b></div><div class="hzt" style="grid-column:1/-1"><small>BOARD CHIP TEMP</small><b id="rkChip" class="rk">--</b> <span id="ctVal" style="margin-left:8px;font-size:12px;color:#9fc3d3">NO DATA</span></div></div><div class="kv"><span>Gas alert</span><b id="gasAlert" class="status">--</b></div><div class="imu-status-line"><span class="imu-dot"></span><span id="imuSummary">Waiting for MPU6500</span></div><div id="envExtra" class="status" style="margin-top:8px">DEW POINT: NO DATA</div></section></div><div class="stack"><section class="panel c4" data-v="dash sens"><div class="title"><svg class="ic"><use href="#i-check"/></svg><span>SYSTEM HEALTH</span></div><div class="sensor-list"><div class="sensor"><span>DHT11 temp / humidity</span><span id="dhtStatus" class="status">WAITING</span></div><div class="sensor"><span>MQ-6 gas</span><span id="gasStatus" class="status">WAITING</span></div><div class="sensor"><span>MPU6500 IMU</span><span id="mpuStatus" class="status">WAITING</span></div><div class="sensor"><span>Wheel encoders</span><span id="encStatus" class="status">WAITING</span></div><div class="sensor"><span>HC-SR04 ultrasonic</span><span id="usStatus" class="status">WAITING</span></div><div class="sensor"><span>Scan servo</span><span id="servoStatus" class="status">WAITING</span></div><div class="sensor"><span>Voltage sensor 1</span><span id="vStatus1" class="status">WAITING</span></div><div class="sensor"><span>Voltage sensor 2</span><span id="vStatus2" class="status">WAITING</span></div><div class="sensor"><span>Sensor core</span><span id="uartStatus" class="status">WAITING</span></div></div></section><section class="panel c4" data-v="dash logs"><div class="title"><svg class="ic"><use href="#i-file"/></svg><span>EVENT LOG</span></div><div id="logs" class="logs"></div></section></div></div><div class="row4"><section class="panel scanp" data-v="dash nav sens"><div class="title"><svg class="ic"><use href="#i-radar"/></svg><span>OBSTACLE SCANNER</span></div><div class="scbar"><span id="scanNote">Servo parked straight ahead (90°). Distance is still measured.</span><button id="scanBtn" class="ctrl" onclick="scanToggle()">SCAN: OFF (tap to start)</button><button id="brakeBtn" class="ctrl" onclick="brakeToggle()">AUTO BRAKE: OFF</button><button id="tiltBtn" class="ctrl" onclick="tiltToggle()">ROLLOVER GUARD: OFF</button><select id="scanSpd" class="ctrl" onchange="scanSpeed(this.value)"><option value="35">Sweep: fast</option><option value="60" selected>Sweep: normal</option><option value="110">Sweep: precise</option></select></div><div id="safeNote"></div><canvas id="radarCanvas" class="radar" width="1200" height="620"></canvas><div class="scd"><small>OBJECT DISTANCE (FRONT)</small><b id="scDist">--</b><small id="scInfo" style="display:block;min-height:16px"></small></div></section></div><section class="panel" data-v="sens"><div class="title"><span>LIVE TRENDS (LAST ~3 MIN)</span></div>
<div class="sparkgrid">
<div class="sp"><b>TEMPERATURE °C <span id="spTv">--</span></b><canvas class="spark" id="spT"></canvas></div>
<div class="sp"><b>HUMIDITY % <span id="spHv">--</span></b><canvas class="spark" id="spH"></canvas></div>
<div class="sp"><b>GAS (ADC) <span id="spGv">--</span></b><canvas class="spark" id="spG"></canvas></div>
<div class="sp"><b>BATTERY V <span id="spVv">--</span></b><canvas class="spark" id="spV"></canvas></div>
<div class="sp"><b>FRONT DISTANCE cm <span id="spDv">--</span></b><canvas class="spark" id="spD"></canvas></div>
</div></section><section class="panel" data-v="sens logs"><div class="title"><span>LINK & SYSTEM</span></div>
<div class="kv"><span>Link latency</span><b id="sysLat">--</b></div>
<div class="kv"><span>Clients on rover Wi-Fi</span><b id="sysCl">--</b></div>
<div class="kv"><span>Rover uptime</span><b id="sysUp">--</b></div>
<div class="kv"><span>Free memory</span><b id="sysMem">--</b></div>
<div class="kv"><span>Telemetry rows kept</span><b id="sysRows">0</b></div>
<div class="mbar"><button class="ctrl" onclick="csvDownload()">Download CSV</button></div></section><section class="panel" data-v="set"><div class="title"><span>SETTINGS</span></div>
<div class="setgrid">
<div class="set-row" style="grid-column:1/-1"><span><b>Installed sensors</b><small>Untick every sensor that is not connected yet. It then shows NOT INSTALLED and raises no alerts.</small></span></div><div class="set-row"><span>DHT11 temperature / humidity</span><input type="checkbox" data-inst="dht"></div><div class="set-row"><span>MQ-6 gas sensor</span><input type="checkbox" data-inst="gas"></div><div class="set-row"><span>MPU6500 / 6050 IMU</span><input type="checkbox" data-inst="mpu"></div><div class="set-row"><span>HC-SR04 ultrasonic</span><input type="checkbox" data-inst="us"></div><div class="set-row"><span>Wheel encoders</span><input type="checkbox" data-inst="enc"></div><div class="set-row"><span>Voltage sensor 1 (motor battery)</span><input type="checkbox" data-inst="v1"></div><div class="set-row"><span>Voltage sensor 2 (board battery)</span><input type="checkbox" data-inst="v2"></div><div class="set-row"><span>Obstacle alert distance (cm)</span><input type="number" min="10" max="200" data-cfg="alertCm"></div>

<div class="set-row"><span>Alert sound</span><input type="checkbox" data-cfg="sound"></div>
<div class="set-row"><span>Gas MEDIUM level (ADC)</span><input type="number" min="0" max="1023" data-cfg="gasMed"></div>
<div class="set-row"><span>Gas HIGH level (ADC)</span><input type="number" min="0" max="1023" data-cfg="gasHigh"></div>
<div class="set-row"><span>Motor battery cells (V1, LiPo S)</span><select data-cfg="cells"><option>2</option><option>3</option><option>4</option><option>6</option></select></div>
<div class="set-row"><span>Board battery cells (V2)</span><select data-cfg="cells2"><option>1</option><option>2</option><option>3</option><option>4</option></select></div><div class="set-row"><span>Battery FULL voltage (100%)</span><input type="number" min="1" max="60" step="0.1" data-cfg="vFull"></div><div class="set-row"><span>Battery EMPTY voltage (0%)<small>0 = percent of the full voltage</small></span><input type="number" min="0" max="59" step="0.1" data-cfg="vEmpty"></div><div class="set-row"><span>Encoder pulses per wheel turn</span><input type="number" min="1" max="1000" data-cfg="ppr"></div>
<div class="set-row"><span>Wheel diameter (mm)</span><input type="number" min="10" max="400" data-cfg="wheelMm"></div>
<div class="set-row"><span>Wheel base / track (mm)</span><input type="number" min="30" max="600" data-cfg="baseMm"></div>
<div class="set-row"><span>Invert slope direction<small>if uphill shows as downhill</small></span><input type="checkbox" data-cfg="slopeInv"></div><div class="set-row"><span>Map elevation exaggeration</span><select data-cfg="elevX"><option>1</option><option>3</option><option>5</option><option>10</option><option>20</option></select></div><div class="set-row"><span>Background effects</span><select data-cfg="fx"><option value="high">High (animated LiDAR scan)</option><option value="low">Low (static, saves battery)</option><option value="off">Off (plain)</option></select></div>

<div class="set-row"><span>Camera resolution<small>CIF is the default. The camera restarts when you change it.</small></span><select id="camFs"><option value="0">QVGA 320x240</option><option value="1">CIF 400x296 (default)</option><option value="2">VGA 640x480 (slower)</option></select></div>
<div class="set-row"><span>Camera quality <b id="camQv">12</b><small>10 best, 40 smallest</small></span><input type="range" min="10" max="40" id="camQ"></div><div class="set-row"><span>Camera sensor</span><b id="camName">--</b></div><div class="set-row"><span>Flip picture upside-down<small>tick if the video is upside down</small></span><input type="checkbox" id="camVf"></div><div class="set-row"><span>Mirror picture left-right</span><input type="checkbox" id="camHm"></div>
</div>
<div class="set-row" style="grid-column:1/-1"><span><b>Battery protect (motor battery, volts)</b><small>Below SLOW the speed is limited, below CUTOFF the rover stops. 0 = off. <b id="battNote"></b></small></span></div><div class="set-row"><span>Slow below (V)</span><input type="number" min="0" max="60" step="0.1" id="battLow"></div><div class="set-row"><span>Cutoff below (V)</span><input type="number" min="0" max="60" step="0.1" id="battCut"></div><div class="set-row" style="grid-column:1/-1"><button class="ctrl" onclick="battSave()">Save battery limits</button><button class="ctrl" onclick="hwTest('/batt?override=1')">Override cutoff 60 s</button></div>
<div class="set-row" style="grid-column:1/-1"><span><b>Motor test</b><small>Runs ONE L298N channel at full power for 1.5 s (A = IN1/IN2, B = IN3/IN4). Lift the wheels first.</small></span></div><div class="set-row" style="grid-column:1/-1"><button class="ctrl" onclick="hwTest('/mtest?m=AF')">A fwd</button><button class="ctrl" onclick="hwTest('/mtest?m=AB')">A back</button><button class="ctrl" onclick="hwTest('/mtest?m=BF')">B fwd</button><button class="ctrl" onclick="hwTest('/mtest?m=BB')">B back</button></div><div class="set-row" style="grid-column:1/-1"><span><b>Servo test</b><small>Moves the servo 30 degrees each way and back.</small></span></div><div class="set-row" style="grid-column:1/-1"><button class="ctrl" onclick="hwTest('/servotest?s=pan')">Pan</button><button class="ctrl" onclick="hwTest('/servotest?s=tilt')">Tilt</button><button class="ctrl" onclick="hwTest('/servotest?s=scan')">Scan</button></div><small class="note">Keyboard: W A S D or arrow keys drive, Space stops.</small></section><div class="foot"><div class="fb"><svg viewBox="0 0 64 48" class="rv"><defs><linearGradient id="rg" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#38e8ff"/><stop offset="1" stop-color="#1c86f2"/></linearGradient></defs><g fill="none" stroke="url(#rg)" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M12 28h40l-3-9H17z" fill="rgba(56,232,255,.12)"/><path d="M32 19V10M24 10a8 7 0 0 1 16 0zM22 10h20"/><path d="M47 19l6-11M53 8v-3"/><path d="M8 33h48M16 33l-3 4M48 33l3 4"/><circle cx="14" cy="39" r="5.5"/><circle cx="32" cy="39" r="5.5"/><circle cx="50" cy="39" r="5.5"/><circle cx="32" cy="5" r="1.8" fill="#ffc542" stroke="none"/></g></svg><span><b>MINE SAFETY RESCUE ROVER</b><small>ESP32-S3 CAM</small></span></div><div class="tag">SENSE &rsaquo; MAP &rsaquo; ANALYSE &rsaquo; LOCATE &rsaquo; ASSIST</div><div>Signal Strength <span class="sig" id="sig"><i></i><i></i><i></i><i></i></span> Connected Clients <b id="clCnt">--</b></div></div><div hidden><span id="panS"></span><span id="tiltS"></span><span id="riskLvl"></span><span id="riskWhy"></span><span id="v1x"></span><i id="v1bar"></i><i id="v2bar"></i><span id="batPack"></span><span id="batV2"></span><i id="pitchbar"></i><i id="rollbar"></i><span id="scanAng"></span><canvas id="horizonCanvas"></canvas></div></main>
</div>
<canvas id="recordCanvas" width="640" height="480"></canvas>

<script>
let startTime=Date.now();
let recording=false, recorder=null, chunks=[], recStart=0, timer=null;
const CTLB='http://'+location.hostname+':82';   // v8.46: motor buttons have their own port
function mfetch(u){return fetch(CTLB+u).catch(()=>fetch(u));}   // falls back to port 80 if port 82 is not reachable
const CAMB='http://'+location.hostname+':81';   // camera has its own port, so it never blocks controls
const camFrame=new Image();
camFrame.crossOrigin="anonymous";
let cameraBusy=false,camBusyAt=0;
function camGap(){try{return driveCmd?300:110;}catch(e){return 110;}}   // v8.46: while a drive button is held, pictures are asked for less often so the commands get the WiFi
function refreshCamera(){
  const st=document.getElementById('stream');
  if(cameraBusy&&Date.now()-camBusyAt>4000)cameraBusy=false;   // v8.46: a picture request that never answers no longer freezes the video for ever
  if(cameraBusy||document.hidden||!st.offsetParent) return;
  if(!recording){const r=st.getBoundingClientRect();if(r.bottom<0||r.top>innerHeight) return;}   // v8.44: picture scrolled out of view = no request (the rover then switches the camera off after 45 s); recording keeps it running
  try{if(failCnt>=2)return;}catch(e){}   // v8.45: the sensor link is struggling: do not add camera traffic on top of it
  cameraBusy=true;camBusyAt=Date.now();
  const next=new Image();
  next.onload=()=>{document.getElementById('stream').src=next.src;cameraBusy=false;setTimeout(refreshCamera,camGap());};   // v8.45: 110 ms pause between pictures (was 0): the /data answers (sensors) always get through
  next.onerror=()=>{setTimeout(()=>{cameraBusy=false;},400);};   // v8.45: camera still starting ('CAMERA WAKING' 503): ask again after 0.4 s
  next.crossOrigin='anonymous';
  next.src=CAMB+'/camera?x='+Date.now();
}
setInterval(refreshCamera,260);
refreshCamera();

function log(msg, type="ok"){
  window.LOGH=window.LOGH||[];LOGH.push(new Date().toLocaleString()+' | '+String(type).toUpperCase()+' | '+String(msg).replace(/<[^>]*>/g,''));if(LOGH.length>500)LOGH.shift();
  const box=document.getElementById('logs');
  const row=document.createElement('div'); row.className='log';
  row.innerHTML=`<span style="color:${type==="err"?"#ff3355":type==="warn"?"#ffd740":"#00e676"}">-</span> ${new Date().toLocaleTimeString()} &nbsp; ${msg}`;
  box.prepend(row);
  while(box.children.length>12) box.lastChild.remove();
}

function setText(id,v){document.getElementById(id).textContent=v;}

function motor(cmd){if(cmd==='S')driveRelease();
 mfetch('/motor?cmd='+cmd).catch(()=>log('Motor command failed','err'));
}
function bindHold(el,cmd){
  let active=false;
  let timer=null;
  const send=()=>driveSend(cmd);
  const stop=()=>{
    if(!active) return;
    active=false;
    if(timer){clearInterval(timer);timer=null;}
    el.classList.remove('pressed');
    driveRelease();mfetch('/motor?cmd=S').catch(()=>{});
  };
  el.addEventListener('pointerdown',e=>{
    e.preventDefault();
    if(active) return;
    active=true;
    el.classList.add('pressed');
    try{el.setPointerCapture(e.pointerId);}catch(_){}
    send();
    timer=setInterval(()=>{if(active)send();},180);
  });
  el.addEventListener('pointerup',stop);
  el.addEventListener('pointercancel',stop);
  el.addEventListener('lostpointercapture',stop);
  window.addEventListener('blur',stop);
}

function setupHold(){
  document.querySelectorAll('[data-hold]').forEach(el=>bindHold(el,el.dataset.hold));
  document.querySelectorAll('[data-camhold]').forEach(el=>bindCamHold(el,el.dataset.camhold));
}
function bindCamHold(el,cmd){
  let active=false;
  let timer=null;
  const send=()=>cam(cmd);
  const stop=()=>{
    if(!active) return;
    active=false;
    if(timer){clearInterval(timer);timer=null;}
    el.classList.remove('pressed');
  };
  el.addEventListener('pointerdown',e=>{
    e.preventDefault();
    if(active) return;
    active=true;
    el.classList.add('pressed');
    try{el.setPointerCapture(e.pointerId);}catch(_){}
    send();
    timer=setInterval(()=>{if(active)send();},160);
  });
  el.addEventListener('pointerup',stop);
  el.addEventListener('pointercancel',stop);
  el.addEventListener('lostpointercapture',stop);
  window.addEventListener('blur',stop);
}

function cam(cmd){
 fetch('/cameraControl?cmd='+cmd).catch(()=>log('Camera control failed','err'));
}

function snapshot(){
 fetch(CAMB+'/camera').then(r=>r.blob()).then(blob=>{
   const a=document.createElement('a');
   a.href=URL.createObjectURL(blob);
   a.download='rover_snapshot_'+Date.now()+'.jpg';
   a.click();
   URL.revokeObjectURL(a.href);
   log('Snapshot saved');
 }).catch(()=>log('Snapshot failed','err'));
}

// Browser-side recording.
// ESP32-CAM remains a live camera source; recording is created on the client.
// Output is normally WebM because MediaRecorder codec support varies by browser.
async function startRecording(){
  if(recording) return;

  const canvas=document.getElementById('recordCanvas');
  const ctx=canvas.getContext('2d');

  if(!window.MediaRecorder || !canvas.captureStream){
    alert('This browser does not support browser recording.');
    return;
  }

  chunks=[];
  const stream=canvas.captureStream(15);

  let mime='';
  const candidates=[
    'video/webm;codecs=vp9',
    'video/webm;codecs=vp8',
    'video/webm'
  ];
  for(const c of candidates){
    if(MediaRecorder.isTypeSupported(c)){mime=c;break;}
  }

  try{
    recorder=new MediaRecorder(stream,mime?{mimeType:mime}:{});
  }catch(e){
    alert('Recording could not start in this browser.');
    return;
  }

  recorder.ondataavailable=e=>{if(e.data.size) chunks.push(e.data)};
  recorder.onstop=()=>{
    const blob=new Blob(chunks,{type:recorder.mimeType||'video/webm'});
    const a=document.createElement('a');
    a.href=URL.createObjectURL(blob);
    a.download='rover_recording_'+Date.now()+'.webm';
    a.click();
    setTimeout(()=>URL.revokeObjectURL(a.href),2000);
    log('Recording saved');
  };

  recording=true;
  recStart=Date.now();
  document.getElementById('recBtn').disabled=true;
  document.getElementById('stopBtn').disabled=false;
  document.getElementById('recBtn').textContent=' Recording...';
  timer=setInterval(()=>{
    const s=Math.floor((Date.now()-recStart)/1000);
    setText('recTime',String(Math.floor(s/60)).padStart(2,'0')+':'+String(s%60).padStart(2,'0'));
  },500);

  // Capture fresh JPEG frames from the ESP32-CAM and draw them to the canvas.
  async function frameLoop(){
    while(recording){
      try{
        const res=await fetch(CAMB+'/camera?x='+Date.now(),{cache:'no-store'});
        const blob=await res.blob();
        const bmp=await createImageBitmap(blob);
        ctx.drawImage(bmp,0,0,canvas.width,canvas.height);
        bmp.close();
      }catch(e){}
      await new Promise(r=>setTimeout(r,65));
    }
  }
  frameLoop();

  recorder.start(1000);
  log('Browser recording started');
}

function stopRecording(){
  if(!recording) return;
  recording=false;
  if(timer){clearInterval(timer);timer=null;}
  if(recorder && recorder.state!=='inactive') recorder.stop();
  document.getElementById('recBtn').disabled=false;
  document.getElementById('stopBtn').disabled=true;
  document.getElementById('recBtn').textContent='Start Recording';
  log('Recording stopped');
}

function status(id, ok, badText='OFFLINE'){
  const e=document.getElementById(id);
  e.textContent=ok?'ONLINE':badText;
  e.className='status '+(ok?'':'err');
}

// MQ-6 levels are based on the raw ADC value only (0-1023, uncalibrated).
// Adjust these two numbers after testing in clean air and near a gas source.
let GAS_MEDIUM_ADC=650, GAS_HIGH_ADC=800;
let gasAlertActive=false;
function updateGas(nano,gStr){
  const lv=document.getElementById('gasLevel'), al=document.getElementById('gasAlert');
  const g=(nano&&gStr!=='NA')?Number(gStr):NaN;
  if(!Number.isFinite(g)){
    lv.textContent='LEVEL: NO DATA';lv.className='status err';
    al.textContent='ALERT: SENSOR OFFLINE';al.className='status err';
    gasAlertActive=false;return;
  }
  if(g>=GAS_HIGH_ADC){lv.textContent='LEVEL: HIGH';lv.className='status err';}
  else if(g>=GAS_MEDIUM_ADC){lv.textContent='LEVEL: MEDIUM';lv.className='status warn';}
  else{lv.textContent='LEVEL: LOW';lv.className='status';}
  const alert=g>=GAS_HIGH_ADC;
  al.textContent=alert?'ALERT: GAS DETECTED':'ALERT: NORMAL';
  al.className='status'+(alert?' err':'');
  if(alert&&!gasAlertActive) log('GAS ALERT: raw '+g,'err');
  if(!alert&&gasAlertActive) log('Gas level back to normal','warn');
  gasAlertActive=alert;
}

// Voltage sensors: real readings only (NA = no input detected / not connected).
const V_BAR_MAX=16;
function updateVolt(nano,d){
  [1,2].forEach(i=>{
    const raw=nano?d['V'+i]:undefined;
    const n=(raw!==undefined&&raw!=='NA')?Number(raw):NaN;
    setText('v'+i,Number.isFinite(n)?n.toFixed(2):(nano?'NO DATA':'NO DATA'));
    document.getElementById('v'+i+'bar').style.width=Number.isFinite(n)?Math.min(100,Math.max(0,n/V_BAR_MAX*100))+'%':'0%';
    status('vStatus'+i,Number.isFinite(n),'NO DATA');
  });
}

// Radar: stores only real echoes received from the Nano, keyed by scan angle.
const radarPts={};
const RADAR_MAX_CM=100, RADAR_FADE_MS=3500, SCAN_DEG=4;   // v8.45: radar range 100 cm (was 300): objects are drawn 3x bigger and far ones no longer shrink to a dot   // SCAN_DEG = firmware sweep step
const RS={ang:NaN,dir:1,t:0,prev:NaN};
function radarNote(ang){   // remember where the sweep is, so the beam can move smoothly between data updates
  if(!Number.isFinite(ang))return;
  if(Number.isFinite(RS.prev)&&ang!==RS.prev)RS.dir=ang>RS.prev?1:-1;
  RS.prev=ang;RS.ang=ang;RS.t=Date.now();
}
function radarBeam(){
  if(!Number.isFinite(RS.ang))return NaN;
  if(!SCAN_ON||Date.now()-RS.t>1200)return RS.ang;   // v8.45: no fresh data = the beam stops (it used to keep sweeping by itself)
  let p=RS.ang+RS.dir*(Date.now()-RS.t)*(SCAN_DEG/SCAN_MS);   // SCAN_DEG deg every SCAN_MS
  p=((p%360)+360)%360;return p>180?360-p:p;
}
function drawRadar(){
  const c=document.getElementById('radarCanvas');if(!c||!c.offsetParent)return;
  const x=c.getContext('2d'),W=c.width,H=c.height,cx=W/2,cy=H-34,R=Math.min(H-66,W/2-40),D=Math.PI/180,now=Date.now();
  const L=window.V9LAST;if(L&&L.USOK)window.V9U=now;const live=!!(L&&now-(window.V9U||0)<6000&&now-(window.V9T||0)<8000);   // v8.43: a short gap no longer flashes NO DATA   // only a sonar that really answers is drawn
  if(!live){for(const k in radarPts)delete radarPts[k];}
  x.clearRect(0,0,W,H);
  const wedge=(a0,a1,r0,r1)=>{x.beginPath();x.arc(cx,cy,r1,-a1,-a0);x.arc(cx,cy,r0,-a0,-a1,true);x.closePath();x.fill();};
  const HALF=2.2*D;
  for(const k in radarPts){   // one ray per measured angle: green up to the object, red behind it
    const p=radarPts[k],age=now-p.t;
    if(age>RADAR_FADE_MS){delete radarPts[k];continue;}
    const al=Math.max(.08,1-age/RADAR_FADE_MS),a=Number(k)*D,hit=p.d!==null&&p.d<RADAR_MAX_CM,rr=hit?Math.max(2,p.d)/RADAR_MAX_CM*R:R;
    x.fillStyle='rgba(60,255,70,'+(.5*al)+')';wedge(a-HALF,a+HALF,0,Math.max(0,rr-1));
  }
  const KS=W/Math.max(320,c.clientWidth||W);x.lineWidth=1.3*KS+.6;x.strokeStyle='rgba(150,240,50,.85)';x.fillStyle='#b8f060';x.font='bold '+Math.round(13*KS)+'px Arial';x.textAlign='left';
  for(let i=1;i<=4;i++){x.beginPath();x.arc(cx,cy,R*i/4,Math.PI,2*Math.PI);x.stroke();x.fillText(Math.round(i*RADAR_MAX_CM/4)+'cm',cx+R*i/4-34*KS,cy-6*KS);}
  for(let a=0;a<=180;a+=30){const r=a*D;x.beginPath();x.moveTo(cx,cy);x.lineTo(cx+R*Math.cos(r),cy-R*Math.sin(r));x.stroke();
    x.fillText(a+'\u00b0',cx+(R+16*KS)*Math.cos(r)-10*KS,cy-(R+10*KS)*Math.sin(r)+4*KS);}
  const ang=radarBeam();
  if(live&&!SCAN_ON&&Number.isFinite(ang)){   // v8.45: scan OFF = one thin steady line (no moving sweep)
    const r0=ang*D;x.save();x.strokeStyle='rgba(182,255,138,.55)';x.lineWidth=1.5*KS;x.setLineDash([6*KS,6*KS]);x.beginPath();x.moveTo(cx,cy);x.lineTo(cx+R*Math.cos(r0),cy-R*Math.sin(r0));x.stroke();x.restore();
  }
  if(live&&SCAN_ON&&Number.isFinite(ang)){   // sweep arm with a fading green trail (only while the scan is ON and data is arriving)
    for(let i=0;i<22;i++){
      const a1=(ang-RS.dir*i*1.5)*D,a0=(ang-RS.dir*(i+1)*1.5)*D;
      x.fillStyle='rgba(120,255,120,'+(.34*(1-i/22))+')';
      x.beginPath();x.moveTo(cx,cy);x.arc(cx,cy,R,-Math.max(a0,a1),-Math.min(a0,a1));x.closePath();x.fill();
    }
    const r=ang*D;x.save();x.strokeStyle='#b6ff8a';x.lineWidth=2.5*KS;x.shadowColor='#7dff5a';x.shadowBlur=18;
    x.beginPath();x.moveTo(cx,cy);x.lineTo(cx+R*Math.cos(r),cy-R*Math.sin(r));x.stroke();x.restore();
  }
  for(const k in radarPts){   // v8.43: objects are painted RED on top of the green sweep, so the sweep keeps moving but the object stays marked
    const p=radarPts[k],age=now-p.t;if(p.d===null||p.d>=RADAR_MAX_CM)continue;
    const al=Math.max(.45,1-age/(RADAR_FADE_MS*1.3)),a=Number(k)*D,rr=Math.max(2,p.d)/RADAR_MAX_CM*R;
    x.fillStyle='rgba(255,25,25,'+(.38*al)+')';wedge(a-HALF*2.4,a+HALF*2.4,Math.max(0,rr),R);   // clearer Processing-style RED detection zone from the measured object distance outward
    x.fillStyle='rgba(255,30,30,'+al+')';wedge(a-HALF*2.4,a+HALF*2.4,Math.max(0,rr-6*KS),Math.min(R,rr+R*0.12));
    x.save();x.shadowColor='#ff2a2a';x.shadowBlur=22*KS;x.fillStyle='rgba(255,45,35,'+Math.max(.8,al)+')';x.beginPath();x.arc(cx+rr*Math.cos(a),cy-rr*Math.sin(a),13*KS,0,2*Math.PI);x.fill();x.shadowBlur=0;x.lineWidth=2*KS;x.strokeStyle='rgba(255,255,255,.9)';x.stroke();x.restore();   // v8.44: BIG red dot on every object
  }
  x.fillStyle='#b6ff8a';x.beginPath();x.arc(cx,cy,7*KS,0,2*Math.PI);x.fill();
  x.font='bold '+Math.round(20*KS)+'px Arial';x.textAlign='left';
  if(live){const sa=Number(L.SA),dd=Number(L.D);x.fillText('Angle: '+(Number.isFinite(sa)?sa+'\u00b0':'--')+'     Distance: '+(Number.isFinite(dd)?dd.toFixed(0)+' cm':'no object in range'),14,H-8);}
  else{x.fillStyle='#6f8fb8';x.font='bold '+Math.round(32*KS)+'px Arial';x.textAlign='center';x.fillText('NO DATA',cx,cy-R*0.45);x.textAlign='left';}
}
requestAnimationFrame(function radarLoop(){requestAnimationFrame(radarLoop);if(!document.hidden){drawRadar();const n=Date.now();if(SCAN_ON&&Date.now()-(window.V9U||0)<6000&&n-(radarLoop.m||0)>50){radarLoop.m=n;try{drawMap();}catch(e){}}}});   /* v8.45: the map is redrawn on its own only while the scan is ON and the sonar is really answering */

// ===================== v2 EXTENSIONS =====================
const $=id=>document.getElementById(id);
const FX={speed:0,alert:0};
const CFG_DEF={ctWarn:65,ctCrit:75,alertCm:35,autoStop:false,sound:false,gasMed:650,gasHigh:800,cells:3,cells2:3,vFull:12,vEmpty:0,slopeInv:false,elevX:10,inst:{dht:true,gas:true,mpu:true,us:true,enc:true,v1:true,v2:true},ppr:20,wheelMm:65,baseMm:150,fx:'high'};
const CFG=Object.assign({},CFG_DEF);
try{Object.assign(CFG,JSON.parse(localStorage.getItem('rover_cfg_v5')||'{}'));}catch(e){}
try{if(!localStorage.getItem('snd_off_v841')){CFG.sound=false;localStorage.setItem('snd_off_v841','1');localStorage.setItem('rover_cfg_v5',JSON.stringify(CFG));}}catch(e){}
CFG.autoStop=false;
CFG.inst=Object.assign({},CFG_DEF.inst,CFG.inst||{});
function saveCfg(){try{localStorage.setItem('rover_cfg_v5',JSON.stringify(CFG));}catch(e){}}
function applyCfg(){
  GAS_MEDIUM_ADC=CFG.gasMed; GAS_HIGH_ADC=CFG.gasHigh;
  if(window.setFx) window.setFx(CFG.fx);
}
function cfgInit(){
  document.querySelectorAll('[data-cfg]').forEach(el=>{
    const k=el.dataset.cfg;
    if(el.type==='checkbox') el.checked=!!CFG[k]; else el.value=CFG[k];
    el.addEventListener('change',()=>{
      if(el.type==='checkbox') CFG[k]=el.checked;
      else CFG[k]=(el.tagName==='SELECT'&&isNaN(el.value))?el.value:(Number(el.value)||CFG_DEF[k]);
      saveCfg(); applyCfg();
    });
  });
  document.querySelectorAll('[data-inst]').forEach(el=>{const k=el.dataset.inst;el.checked=!!CFG.inst[k];el.addEventListener('change',()=>{CFG.inst[k]=el.checked;saveCfg();});});
  const cq=$('camQ'),fs=$('camFs');
  let tmr=null;
  const later=fn=>{clearTimeout(tmr);tmr=setTimeout(fn,250);};
  cq.addEventListener('input',()=>{setText('camQv',cq.value);later(()=>fetch('/camset?q='+cq.value).catch(()=>{}));});
  fs.addEventListener('change',()=>fetch('/camset?fs='+fs.value).catch(()=>{}));
  $('camVf').addEventListener('change',e=>fetch('/camset?vf='+(e.target.checked?1:0)).catch(()=>{}));
  $('camHm').addEventListener('change',e=>fetch('/camset?hm='+(e.target.checked?1:0)).catch(()=>{}));
  applyCfg();
}

// ---------- views (sidebar) ----------
function setView(v){
  document.querySelectorAll('[data-v]').forEach(p=>{p.hidden=!p.dataset.v.split(' ').includes(v);});
  document.querySelectorAll('nav button').forEach(b=>b.classList.toggle('active',b.dataset.view===v));
  window.scrollTo(0,0);
  setTimeout(extRedraw,30);
}
(function(){
  const names=['dash','cam','nav','sens','map','logs','set'];
  document.querySelectorAll('nav button').forEach((b,i)=>{b.dataset.view=names[i];b.onclick=()=>setView(names[i]);});
})();

// ---------- helpers ----------
function num(v){const n=Number(v);return(v===undefined||v===null||v==='NA'||!Number.isFinite(n))?NaN:n;}
const f1=(v,d=1)=>Number.isFinite(v)?v.toFixed(d):'--';
let lat=0,latEma=0,lastOk=0,firstPoll=true,sNow={};
const HMAX=260;
const HS={T:[],H:[],G:[],V:[],D:[]};
function hpush(a,v){a.push(Number.isFinite(v)?v:null);if(a.length>HMAX)a.shift();}
const csvRows=[];

// ---------- driving: auto-stop, keyboard ----------
let driveCmd='',lastDrive='',driveEnd=0,blockedFlash=0;
function frontDist(){
  let m=NaN;const now=Date.now();
  for(const k in radarPts){
    const a=+k;if(a<60||a>120)continue;
    const p=radarPts[k];if(now-p.t>1500||p.d===null)continue;
    if(!(m<=p.d))m=p.d;
  }
  return m;
}
function driveSend(cmd){
  if(typeof RTB!=='undefined'&&!RTB.on)recNote(cmd);
  driveCmd=cmd;lastDrive=cmd;
  if(cmd==='F'&&CFG.autoStop){
    const f=frontDist();
    if(Number.isFinite(f)&&f<CFG.alertCm){
      mfetch('/motor?cmd=S').catch(()=>{});
      if(Date.now()-blockedFlash>3000){blockedFlash=Date.now();log('Forward blocked: obstacle at '+f.toFixed(0)+' cm','warn');}
      return;
    }
  }
  mfetch('/motor?cmd='+cmd).catch(()=>{});
}
function driveRelease(){if(typeof RTB!=='undefined'&&!RTB.on)recEnd();const was=driveCmd;driveCmd='';driveEnd=Date.now();if(was){mfetch('/motor?cmd=S').catch(()=>{});setTimeout(()=>mfetch('/motor?cmd=S').catch(()=>{}),120);}}
const KEYMAP={ArrowUp:'F',w:'F',ArrowDown:'B',s:'B',ArrowLeft:'L',a:'L',ArrowRight:'R',d:'R'};
let kCmd='',kTimer=null;
function keyOf(e){return KEYMAP[e.key.length===1?e.key.toLowerCase():e.key];}
addEventListener('keydown',e=>{
  if(/INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName))return;
  if(e.key===' '){e.preventDefault();driveRelease();mfetch('/motor?cmd=S').catch(()=>{});return;}
  const c=keyOf(e);if(!c)return;
  e.preventDefault();   // v8.24: also block the browser's arrow-key scrolling on auto-repeat (this made the page go up/down)
  if(e.repeat)return;
  kCmd=c;driveSend(c);
  clearInterval(kTimer);kTimer=setInterval(()=>driveSend(kCmd),180);
});
addEventListener('keyup',e=>{
  const c=keyOf(e);if(!c||c!==kCmd)return;
  clearInterval(kTimer);kCmd='';driveRelease();mfetch('/motor?cmd=S').catch(()=>{});
});
addEventListener('blur',()=>{if(kCmd){clearInterval(kTimer);kCmd='';driveRelease();mfetch('/motor?cmd=S').catch(()=>{});}});

// ---------- odometry + map ----------
const BODY_MM=150;   // v8.45: distance from the rover centre to the sonar (the nose of the drawn car is at 152 mm). Was 340, which pushed every object about 19 cm too far away on the map
const OBJ_H=260;     // v8.44: real height (mm) of an obstacle marker; divided by the elevation factor so the marker stays small
const odo={z:0,L0:null,R0:null,t0:0,dist:0,th:0,x:0,y:0,spd:0,bal:NaN};
const MAP={front:null,pts:[],trail:[],haz:[],marks:[],cells:{},cur:null,mode:'3d',yaw:.6,zoom:2,lastScan:0};
const ZOOMS=[0.04,0.08,0.16,0.32];
function odoReset(){if(typeof REC!=='undefined'){REC.segs.length=0;REC.cur=null;}odo.dist=0;odo.th=0;odo.x=0;odo.y=0;odo.spd=0;MAP.pts=[];MAP.trail=[];MAP.haz=[];MAP.marks=[];MAP.cells={};odo.z=0;extRedraw();}
function mapZoom(d){MAP.zoom=Math.max(0,Math.min(ZOOMS.length-1,MAP.zoom+d));drawMap();}
function odoStep(L,R,now){
  if(!Number.isFinite(L)||!Number.isFinite(R))return;
  ENCN.L=L;ENCN.R=R;ENCN.t=now;if(typeof recSettle==='function')recSettle(false);
  if(odo.L0===null){odo.L0=L;odo.R0=R;odo.t0=now;return;}
  const dL=Math.abs(L-odo.L0),dR=Math.abs(R-odo.R0);
  odo.L0=L;odo.R0=R;
  const dt=Math.max(0.05,(now-odo.t0)/1000);odo.t0=now;
  const mm=Math.PI*CFG.wheelMm/CFG.ppr;
  // direction comes from the dashboard command (single-channel encoders cannot sense it)
  const cmd=driveCmd||((now-driveEnd<800)?lastDrive:'');
  const sg={F:[1,1],B:[-1,-1],L:[-1,1],R:[1,-1]}[cmd];
  if(!sg){odo.spd*=0.5;return;}
  const l=dL*mm*sg[0],r=dR*mm*sg[1];
  const d=(l+r)/2;
  odo.th+=(r-l)/CFG.baseMm;
  odo.x+=d*-Math.sin(odo.th);odo.y+=d*Math.cos(odo.th);
  odo.dist+=Math.abs(d);
  odo.z+=d*Math.sin((CFG.slopeInv?-1:1)*(Number.isFinite(sNow.P)?sNow.P:0)*Math.PI/180);
  odo.spd=odo.spd*0.6+0.4*(Math.abs(d)/dt/10);
  if((cmd==='F'||cmd==='B')&&dL+dR>2){const b=(dR-dL)/(dR+dL)*100;odo.bal=Number.isFinite(odo.bal)?odo.bal*0.7+b*0.3:b;}
  const lt=MAP.trail[MAP.trail.length-1];
  if(!lt||Math.hypot(odo.x-lt[0],odo.y-lt[1])>15){MAP.trail.push([odo.x,odo.y,gasLv(),odo.z]);if(MAP.trail.length>800)MAP.trail.shift();}
}
function addMapPts(d){
  const sa=num(d.SA),dd=num(d.D);MAP.cur=(d.USOK&&Number.isFinite(sa))?{a:sa,dm:(Number.isFinite(dd)&&dd<RADAR_MAX_CM)?dd*10:-1}:null;   // v8.45: no sonar data = nothing is drawn
  if(!d.USOK)MAP.front=null;
  {   // v8.43: the nearest object straight ahead is put on the map at once (works with the scan OFF too)
    const fd=(d.USOK&&d.FD!==undefined&&d.FD!=='NA')?+d.FD:NaN,c0=Math.cos(odo.th),s0=Math.sin(odo.th);
    if(Number.isFinite(fd)&&fd<RADAR_MAX_CM){
      const dm=fd*10+BODY_MM,fx=odo.x-dm*s0,fy=odo.y+dm*c0;
      MAP.front={x:fx,y:fy,cm:fd,t:Date.now()};
      if(!MAP.pts.slice(-30).some(q=>Math.hypot(q[0]-fx,q[1]-fy)<120)){MAP.pts.push([fx,fy,Date.now(),odo.z]);while(MAP.pts.length>600)MAP.pts.shift();}
    }
  }
  if(!(d.USOK&&Array.isArray(d.scan)&&d.NOW))return;
  const c=Math.cos(odo.th),sn=Math.sin(odo.th);
  for(const s of d.scan){
    const ts=d.NOW-s[2];
    if(ts<=MAP.lastScan||s[1]<0||s[1]>=RADAR_MAX_CM)continue;   // v8.45: only objects inside the 100 cm range go on the map
    MAP.lastScan=ts;
    const a=s[0]*Math.PI/180,dm=s[1]*10+BODY_MM,dx=dm*Math.cos(a),dy=dm*Math.sin(a);
    MAP.pts.push([odo.x+dx*c-dy*sn,odo.y+dx*sn+dy*c,Date.now(),odo.z]);
  }
  while(MAP.pts.length>600)MAP.pts.shift();
}
function drawMap2D(){
  const c=$('mapCanvas');if(!c||!c.offsetParent)return;fit(c);
  const g=c.getContext('2d'),W=c.width,Hh=c.height,k=ZOOMS[MAP.zoom]*1.15,cx=W/2,cy=Hh*.6;
  const sx=wx=>cx+(wx-odo.x)*k,sy=wy=>cy-(wy-odo.y)*k;
  g.clearRect(0,0,W,Hh);
  const bg=g.createRadialGradient(cx,cy,20,cx,cy,W*.75);bg.addColorStop(0,'#0c315e');bg.addColorStop(1,'#04132b');g.fillStyle=bg;g.fillRect(0,0,W,Hh);
  g.lineWidth=1;g.strokeStyle='rgba(80,160,240,.14)';
  for(let wx=Math.floor((odo.x-cx/k)/500)*500;wx<=odo.x+cx/k;wx+=500){g.beginPath();g.moveTo(sx(wx),0);g.lineTo(sx(wx),Hh);g.stroke();}
  for(let wy=Math.floor((odo.y-(Hh-cy)/k)/500)*500;wy<=odo.y+cy/k;wy+=500){g.beginPath();g.moveTo(0,sy(wy));g.lineTo(W,sy(wy));g.stroke();}
  [1000,2000,3000].forEach((r,i)=>{g.setLineDash([4,6]);g.strokeStyle='rgba(110,190,255,'+(.3-i*.07)+')';g.beginPath();g.arc(cx,cy,r*k,0,6.2832);g.stroke();g.setLineDash([]);g.fillStyle='#8fc4f0';g.font='11px Arial';g.fillText(r/10+' cm',cx+4,cy-r*k-4);});
  const bx=sx(0),by=sy(0);
  g.setLineDash([7,6]);g.strokeStyle='rgba(56,232,255,.45)';g.beginPath();g.moveTo(cx,cy);g.lineTo(bx,by);g.stroke();g.setLineDash([]);
  g.fillStyle='#38e8ff';g.beginPath();g.arc(bx,by,6,0,6.2832);g.fill();g.fillStyle='#bfe4f5';g.font='bold 11px Arial';g.fillText('BASE',bx+9,by+4);
  const col=['#38e8ff','#ffc542','#ff4d5e'];g.lineWidth=3.5;g.lineCap='round';
  for(let i=1;i<MAP.trail.length;i++){const a=MAP.trail[i-1],b=MAP.trail[i],cl=col[b[2]||0];g.strokeStyle=cl;g.shadowColor=cl;g.shadowBlur=8;g.beginPath();g.moveTo(sx(a[0]),sy(a[1]));g.lineTo(sx(b[0]),sy(b[1]));g.stroke();}
  g.shadowBlur=0;
  const now=Date.now();
  MAP.pts.forEach(p=>{g.globalAlpha=Math.max(.3,1-(now-p[2])/90000);g.fillStyle='#ff9d5c';g.beginPath();g.arc(sx(p[0]),sy(p[1]),3,0,6.2832);g.fill();});g.globalAlpha=1;
  MAP.haz.forEach(z=>{const x=sx(z[0]),y=sy(z[1]);g.fillStyle=col[z[2]];g.beginPath();g.moveTo(x,y-10);g.lineTo(x+9,y+7);g.lineTo(x-9,y+7);g.closePath();g.fill();g.fillStyle='#04132b';g.font='bold 10px Arial';g.fillText('!',x-2,y+5);});
  if(MAP.cur){const phi=MAP.cur.a*Math.PI/180+odo.th,len=(MAP.cur.dm>0?MAP.cur.dm:RADAR_MAX_CM*10)*k,w=.12;
    const wg=g.createRadialGradient(cx,cy,0,cx,cy,len);wg.addColorStop(0,'rgba(56,232,255,.45)');wg.addColorStop(1,'rgba(56,232,255,.04)');
    g.fillStyle=wg;g.beginPath();g.moveTo(cx,cy);g.arc(cx,cy,len,-(phi+w),-(phi-w));g.closePath();g.fill();}
  g.save();g.translate(cx,cy);g.rotate(-odo.th);g.shadowColor='#38e8ff';g.shadowBlur=14;
  g.fillStyle='#0c3c70';g.strokeStyle='#38e8ff';g.lineWidth=1.6;g.beginPath();g.rect(-9,-14,18,28);g.fill();g.stroke();g.shadowBlur=0;
  g.fillStyle='#38e8ff';[[-14,-12],[10,-12],[-14,4],[10,4]].forEach(q=>g.fillRect(q[0],q[1],4,8));
  g.fillStyle='#ffc542';g.beginPath();g.moveTo(0,-21);g.lineTo(6,-13);g.lineTo(-6,-13);g.closePath();g.fill();g.restore();
  g.strokeStyle='#8fc4f0';g.lineWidth=1.5;g.beginPath();g.arc(W-34,34,18,0,6.2832);g.stroke();
  g.fillStyle='#ff6b7d';g.beginPath();g.moveTo(W-34,18);g.lineTo(W-29,36);g.lineTo(W-39,36);g.closePath();g.fill();
  g.fillStyle='#bfe4f5';g.font='bold 11px Arial';g.fillText('N',W-38,62);
  g.strokeStyle='#bfe4f5';g.lineWidth=2;g.beginPath();g.moveTo(W-30-1000*k,Hh-22);g.lineTo(W-30,Hh-22);g.stroke();g.fillText('1 m',W-30-1000*k,Hh-28);
  g.font='11px Arial';[['#38e8ff','Path'],['#ffc542','Gas caution'],['#ff4d5e','Gas danger'],['#ff9d5c','Obstacle']].forEach((l,i)=>{g.fillStyle=l[0];g.fillRect(14,14+i*18,10,10);g.fillStyle='#d5ecfb';g.fillText(l[1],30,23+i*18);});
}

function fit(c){const w=Math.round(c.clientWidth),h=Math.round(c.clientHeight);if(w>50&&h>50&&(c.width!==w||c.height!==h)){c.width=w;c.height=h;}}
function drawMap(){if(MAP.mode==='2d')drawMap2D();else drawMap3D();}
function mapRot(d){MAP.yaw+=d;drawMap();}
function markPoint(){MAP.marks.push([odo.x,odo.y,odo.z]);log('Point P'+MAP.marks.length+' marked on map');drawMap();}
function baseNav(){
  const d=Math.hypot(odo.x,odo.y)/1000;setText('baseD',d.toFixed(1));
  const fx=-Math.sin(odo.th),fy=Math.cos(odo.th),rx=Math.cos(odo.th),ry=Math.sin(odo.th),vx=-odo.x,vy=-odo.y;
  const a=Math.atan2(vx*rx+vy*ry,vx*fx+vy*fy),i=((Math.round(a/(Math.PI/4))%8)+8)%8;
  setText('baseA',['\u2191','\u2197','\u2192','\u2198','\u2193','\u2199','\u2190','\u2196'][i]);
}
function cellMark(){
  const S=250,ix=Math.round(odo.x/S),iy=Math.round(odo.y/S),k=ix+','+iy,g=gasLv();let c=MAP.cells[k];
  if(!c){MAP.cells[k]={x:ix*S,y:iy*S,z:odo.z,g:g};const ks=Object.keys(MAP.cells);if(ks.length>500)delete MAP.cells[ks[0]];}
  else{c.z=c.z*.7+odo.z*.3;c.g=Math.max(c.g,g);}
}
function box3(g,P,x,y,z0,z1,w,col,fa,wire){
  const a=[[x-w,y-w],[x+w,y-w],[x+w,y+w],[x-w,y+w]],t=a.map(q=>P(q[0],q[1],z1)),b=a.map(q=>P(q[0],q[1],z0));
  g.lineWidth=1;
  for(let i=0;i<4;i++){const j=(i+1)%4;g.beginPath();g.moveTo(b[i][0],b[i][1]);g.lineTo(b[j][0],b[j][1]);g.lineTo(t[j][0],t[j][1]);g.lineTo(t[i][0],t[i][1]);g.closePath();
    if(wire){g.strokeStyle=col;g.stroke();}else{g.globalAlpha=fa*.5;g.fillStyle=col;g.fill();g.globalAlpha=1;}}
  g.beginPath();t.forEach((q,i)=>i?g.lineTo(q[0],q[1]):g.moveTo(q[0],q[1]));g.closePath();
  if(wire){g.strokeStyle=col;g.stroke();}else{g.globalAlpha=fa;g.fillStyle=col;g.fill();g.globalAlpha=1;g.strokeStyle='rgba(255,255,255,.28)';g.stroke();}
}
function tag3(g,x,y,txt,col){g.font='bold 12px Arial';const w=g.measureText(txt).width+16;g.fillStyle='rgba(4,19,43,.9)';g.strokeStyle=col;g.lineWidth=1.2;g.beginPath();g.rect(x,y-16,w,24);g.fill();g.stroke();g.fillStyle='#fff';g.fillText(txt,x+8,y);}
// small 3D car: body, cabin, 4 wheels, glowing headlights at the nose
function prism(g,P,x,y,z0,z1,hl,hw,th,col,lines){
  const fx=-Math.sin(th),fy=Math.cos(th),rx=Math.cos(th),ry=Math.sin(th);
  const C=[[1,1],[1,-1],[-1,-1],[-1,1]].map(q=>[x+fx*hl*q[0]+rx*hw*q[1],y+fy*hl*q[0]+ry*hw*q[1]]);
  const faces=[];
  for(let i=0;i<4;i++){const a=C[i],b=C[(i+1)%4];const pa=P(a[0],a[1],z0),pb=P(b[0],b[1],z0),pc=P(b[0],b[1],z1),pd=P(a[0],a[1],z1);faces.push([(pa[2]+pb[2])/2,[pa,pb,pc,pd],.72]);}
  faces.sort((u,v)=>v[0]-u[0]);
  faces.push([-1e9,C.map(q=>P(q[0],q[1],z1)),1]);
  faces.forEach(f=>{g.fillStyle=col;g.globalAlpha=f[2];g.beginPath();f[1].forEach((q,i)=>i?g.lineTo(q[0],q[1]):g.moveTo(q[0],q[1]));g.closePath();g.fill();g.globalAlpha=1;g.strokeStyle='rgba(220,240,255,.6)';g.lineWidth=1;g.stroke();});
}
function car3(g,P,x,y,z,th){
  const fx=-Math.sin(th),fy=Math.cos(th),rx=Math.cos(th),ry=Math.sin(th);
  [[1,1],[1,-1],[-1,1],[-1,-1]].forEach(q=>prism(g,P,x+fx*105*q[0]+rx*100*q[1],y+fy*105*q[0]+ry*100*q[1],z,z+55,28,16,th,'#10243d'));
  prism(g,P,x,y,z+25,z+95,150,85,th,'#1a74d0');
  prism(g,P,x-fx*20,y-fy*20,z+95,z+145,70,68,th,'#2f9bff');
  const hl=[-1,1].map(q=>P(x+fx*152+rx*55*q,y+fy*152+ry*55*q,z+70));
  g.save();g.fillStyle='#ffe27a';g.shadowColor='#ffe27a';g.shadowBlur=14;hl.forEach(q=>{g.beginPath();g.arc(q[0],q[1],4,0,6.2832);g.fill();});g.restore();
}
function drawMap3D(){
  const c=$('mapCanvas');if(!c||!c.offsetParent)return;fit(c);
  const g=c.getContext('2d'),W=c.width,Hh=c.height,sT=Math.sin(1),cT=Math.cos(1),k=ZOOMS[MAP.zoom],cx0=W/2,cy0=Hh*.62,cs=Math.cos(MAP.yaw),sn=Math.sin(MAP.yaw),ez=CFG.elevX;
  const oh=OBJ_H/Math.max(1,ez),fLive=!!(MAP.front&&Date.now()-MAP.front.t<1500);
  const P=(x,y,z)=>{const dx=x-odo.x,dy=y-odo.y,xr=dx*cs-dy*sn,yr=dx*sn+dy*cs;return [cx0+xr*k,cy0-(yr*sT+(z-odo.z)*ez*cT)*k,yr];};
  const bg=g.createRadialGradient(cx0,cy0,30,cx0,cy0,W*.8);bg.addColorStop(0,'#0c315e');bg.addColorStop(1,'#04132b');g.fillStyle=bg;g.fillRect(0,0,W,Hh);
  g.strokeStyle='rgba(80,160,240,.16)';g.lineWidth=1;
  const gx=Math.round(odo.x/500)*500,gy=Math.round(odo.y/500)*500,R=5000;
  for(let i=-10;i<=10;i++){let a=P(gx+i*500,gy-R,0),b=P(gx+i*500,gy+R,0);g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke();a=P(gx-R,gy+i*500,0);b=P(gx+R,gy+i*500,0);g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke();}
  const cells=Object.values(MAP.cells),COL=['#2fb4ff','#ffc542','#ff4d5e'];
  cells.forEach(q=>{if(!q.g)return;const p=P(q.x,q.y,0),r=800*k,cl=q.g>1?'255,77,94':'255,197,66';g.save();g.translate(p[0],p[1]);g.scale(1,sT);const gr=g.createRadialGradient(0,0,0,0,0,r);gr.addColorStop(0,'rgba('+cl+',.55)');gr.addColorStop(1,'rgba('+cl+',0)');g.fillStyle=gr;g.fillRect(-r,-r,2*r,2*r);g.restore();});
  cells.map(q=>[q,P(q.x,q.y,0)[2]]).sort((a,b)=>b[1]-a[1]).forEach(e=>box3(g,P,e[0].x,e[0].y,0,e[0].z+40,105,COL[e[0].g],.9));
  g.lineCap='round';g.lineWidth=5;
  for(let i=1;i<MAP.trail.length;i++){const a=MAP.trail[i-1],b=MAP.trail[i],cl=COL[b[2]||0],pa=P(a[0],a[1],a[3]+60),pb=P(b[0],b[1],b[3]+60);g.strokeStyle=cl;g.shadowColor=cl;g.shadowBlur=8;g.beginPath();g.moveTo(pa[0],pa[1]);g.lineTo(pb[0],pb[1]);g.stroke();}
  g.shadowBlur=0;
  const lab=[];
  MAP.pts.slice(-250).map(p=>[p,P(p[0],p[1],0)[2]]).sort((a,b)=>b[1]-a[1]).forEach(e=>{const p=e[0],z0=p[3]||0,dd=Math.hypot(p[0]-odo.x,p[1]-odo.y),cl=dd<500?'#ff4d5e':dd<1000?'#ff9d5c':'#ffc542',gp=P(p[0],p[1],z0);
    g.fillStyle='rgba(0,0,0,.35)';g.beginPath();g.ellipse(gp[0],gp[1],40*k*1.6,40*k*sT*1.6,0,0,6.2832);g.fill();   // ground shadow
    box3(g,P,p[0],p[1],z0,z0+oh,30,cl,.9,false);   // v8.44: small marker
    if(Date.now()-p[2]<6000&&!(fLive&&Math.hypot(p[0]-MAP.front.x,p[1]-MAP.front.y)<200)){const tq=P(p[0],p[1],z0+oh);lab.push([Math.max(0,(dd-BODY_MM)/10),tq[0],tq[1]]);}});
  {const done=[];lab.sort((a,b)=>a[0]-b[0]).forEach(l=>{   // distance label on the nearest recent objects (max 5, none on top of another)
    if(done.length>=5||done.some(q=>Math.abs(q[0]-l[1])<46&&Math.abs(q[1]-l[2])<16))return;done.push([l[1],l[2]]);
    g.font='bold 11px Arial';const t=l[0].toFixed(0)+' cm',w=g.measureText(t).width+8;g.fillStyle='rgba(4,19,43,.88)';g.fillRect(l[1]-w/2,l[2]-19,w,15);g.fillStyle='#ffd9a8';g.fillText(t,l[1]-w/2+4,l[2]-7);});}
  if(fLive){const f=MAP.front,fz=odo.z,pr=P(odo.x,odo.y,fz+60),pf=P(f.x,f.y,fz+oh/2),tp=P(f.x,f.y,fz+oh);
    g.save();g.setLineDash([8,6]);g.strokeStyle='#ff4d5e';g.lineWidth=2;g.beginPath();g.moveTo(pr[0],pr[1]);g.lineTo(pf[0],pf[1]);g.stroke();g.restore();
    g.save();g.shadowColor='#ff4d5e';g.shadowBlur=10;box3(g,P,f.x,f.y,fz,fz+oh,45,'#ff2a3a',.95,false);g.restore();   // v8.44: small marker
    {const t='OBJECT '+f.cm.toFixed(0)+' cm';g.font='bold 12px Arial';const tw=g.measureText(t).width+16;tag3(g,tp[0]-tw/2,tp[1]-10,t,'#ff4d5e');}}
  MAP.haz.forEach(z=>{const p=P(z[0],z[1],0),t=P(z[0],z[1],900),cl=COL[z[2]];g.strokeStyle=cl;g.lineWidth=1.5;g.beginPath();g.moveTo(p[0],p[1]);g.lineTo(t[0],t[1]);g.stroke();g.fillStyle=cl;g.beginPath();g.arc(t[0],t[1],10,0,6.2832);g.fill();g.fillStyle='#04132b';g.font='bold 13px Arial';g.fillText('!',t[0]-3,t[1]+5);});
  const hz=MAP.haz.slice().reverse().find(z=>z[2]===2);if(hz){const t=P(hz[0],hz[1],900);tag3(g,t[0]+16,t[1]-10,'High Gas: raw '+(Number.isFinite(hz[3])?hz[3]:'--'),'#ff4d5e');}
  MAP.marks.forEach((m,i)=>{const p=P(m[0],m[1],m[2]),t=P(m[0],m[1],m[2]+700);g.strokeStyle='#bfe4f5';g.lineWidth=2;g.beginPath();g.moveTo(p[0],p[1]);g.lineTo(t[0],t[1]);g.stroke();g.fillStyle='#38e8ff';g.beginPath();g.moveTo(t[0],t[1]);g.lineTo(t[0]+16,t[1]+6);g.lineTo(t[0],t[1]+12);g.fill();g.fillStyle='#fff';g.font='bold 11px Arial';g.fillText('P'+(i+1),t[0]+4,t[1]-4);});
  const b0=P(0,0,0);g.strokeStyle='#38e8ff';g.lineWidth=2;g.beginPath();g.ellipse(b0[0],b0[1],12,12*sT,0,0,6.2832);g.stroke();g.fillStyle='#bfe4f5';g.font='bold 11px Arial';g.fillText('BASE',b0[0]+16,b0[1]+4);
  const p0=P(odo.x,odo.y,odo.z);
  if(MAP.cur){const bA=radarBeam(),useA=Number.isFinite(bA)?bA:MAP.cur.a,len=(MAP.cur.dm>0?MAP.cur.dm:RADAR_MAX_CM*10)+BODY_MM,ph=useA*Math.PI/180+odo.th;g.fillStyle='rgba(56,232,255,.28)';g.beginPath();g.moveTo(p0[0],p0[1]);let tip=p0;for(let i=-3;i<=3;i++){const a=ph+i*.04,q=P(odo.x+len*Math.cos(a),odo.y+len*Math.sin(a),odo.z);g.lineTo(q[0],q[1]);tip=q;}g.closePath();g.fill();
    if(MAP.cur.dm>0&&!(fLive&&Math.hypot(odo.x+len*Math.cos(ph)-MAP.front.x,odo.y+len*Math.sin(ph)-MAP.front.y)<250)){g.fillStyle='#ff9d5c';g.beginPath();g.arc(tip[0],tip[1],6,0,6.2832);g.fill();tag3(g,tip[0]+10,tip[1]-10,'Obstacle '+(MAP.cur.dm/10).toFixed(0)+' cm','#ffc542');}}
  car3(g,P,odo.x,odo.y,odo.z,odo.th);
  g.font='bold 12px Arial';g.fillStyle='#fff';g.fillText('Gas Level',14,24);
  [['#ff4d5e','High (Danger)'],['#ffc542','Elevated'],['#2fb4ff','Normal'],['#ff9d5c','Obstacle']].forEach((l,i)=>{g.fillStyle=l[0];g.beginPath();g.arc(20,40+i*18,5,0,6.2832);g.fill();g.fillStyle='#d5ecfb';g.font='11px Arial';g.fillText(l[1],32,44+i*18);});
  const nd=[-sn,-cs*sT],nl=Math.hypot(nd[0],nd[1]);g.strokeStyle='#8fc4f0';g.lineWidth=1.5;g.beginPath();g.arc(W-40,42,22,0,6.2832);g.stroke();
  g.fillStyle='#ff6b7d';g.beginPath();g.moveTo(W-40+nd[0]/nl*18,42+nd[1]/nl*18);g.lineTo(W-40-nd[1]/nl*6,42+nd[0]/nl*6);g.lineTo(W-40+nd[1]/nl*6,42-nd[0]/nl*6);g.closePath();g.fill();
  g.fillStyle='#bfe4f5';g.font='11px Arial';g.fillText('Elevation x'+ez+'  |  drag to rotate',14,Hh-12);
}

// ---------- horizon ----------
function dial(id,val){
  const c=$(id);if(!c||!c.offsetParent)return;
  const g=c.getContext('2d'),W=c.width,Hh=c.height,cx=W/2,cy=Hh/2+6,R=Math.min(W,Hh)/2-14,a0=Math.PI*.75,sw=Math.PI*1.5;
  g.clearRect(0,0,W,Hh);g.lineCap='round';g.lineWidth=11;g.strokeStyle='#0d2c4d';g.beginPath();g.arc(cx,cy,R,a0,a0+sw);g.stroke();
  for(let i=0;i<=6;i++){const t=a0+sw*i/6;g.strokeStyle='#5b94d0';g.lineWidth=1.6;g.beginPath();g.moveTo(cx+(R-12)*Math.cos(t),cy+(R-12)*Math.sin(t));g.lineTo(cx+(R-19)*Math.cos(t),cy+(R-19)*Math.sin(t));g.stroke();}
  if(!Number.isFinite(val))return;
  const v=Math.max(-45,Math.min(45,val)),f=(v+45)/90,ab=Math.abs(val),col=ab>=35?'#ff4d5e':ab>=25?'#ffc542':'#38e8ff',t=a0+sw*f;
  g.strokeStyle=col;g.shadowColor=col;g.shadowBlur=14;g.lineWidth=11;g.beginPath();g.arc(cx,cy,R,a0+sw*.5,t,v<0);g.stroke();g.shadowBlur=0;
  g.strokeStyle='#fff';g.lineWidth=3;g.beginPath();g.moveTo(cx+(R-30)*Math.cos(t),cy+(R-30)*Math.sin(t));g.lineTo(cx+(R+3)*Math.cos(t),cy+(R+3)*Math.sin(t));g.stroke();
}
function drawHorizon(p,r){AN.tp=p;AN.tr=r;AN.force=true;}

// ---------- sparklines ----------
function spark(id,arr,color){
  const c=$(id);if(!c||!c.offsetParent)return;
  const w=c.clientWidth||260,h=70;if(c.width!==w)c.width=w;c.height=h;
  const g=c.getContext('2d');g.clearRect(0,0,w,h);
  const pts=arr.filter(v=>v!==null);if(pts.length<2)return;
  let mn=Math.min(...pts),mx=Math.max(...pts);if(mx-mn<1e-6){mn-=1;mx+=1;}
  const pad=(mx-mn)*.15;mn-=pad;mx+=pad;
  g.strokeStyle='#0b3a52';g.lineWidth=1;
  for(let i=1;i<4;i++){g.beginPath();g.moveTo(0,h*i/4);g.lineTo(w,h*i/4);g.stroke();}
  const step=w/(HMAX-1),n=arr.length;let on=false,lx=0,ly=0;
  g.beginPath();
  arr.forEach((v,i)=>{if(v===null){on=false;return;}const px=w-(n-1-i)*step,py=h-3-(v-mn)/(mx-mn)*(h-6);if(!on){g.moveTo(px,py);on=true;}else g.lineTo(px,py);lx=px;ly=py;});
  g.strokeStyle=color;g.lineWidth=2;g.stroke();
  g.fillStyle=color;g.beginPath();g.arc(lx,ly,3,0,6.283);g.fill();
  g.fillStyle='#7ea9ba';g.font='10px Arial';g.fillText(mx.toFixed(1),3,10);g.fillText(mn.toFixed(1),3,h-3);
}
function drawSparks(){spark('spT',HS.T,'#ff9f43');spark('spH',HS.H,'#38e8ff');spark('spG',HS.G,'#ffd740');spark('spV',HS.V,'#00e676');spark('spD',HS.D,'#c792ff');}
(function(){const c=$('mapCanvas');let x0=null;c.addEventListener('pointerdown',e=>{x0=e.clientX;});addEventListener('pointerup',()=>{x0=null;});c.addEventListener('pointermove',e=>{if(x0===null||MAP.mode!=='3d')return;MAP.yaw+=(e.clientX-x0)*.01;x0=e.clientX;drawMap();});})();
let ENV='T';
const ENVD={T:{a:'T',c:'#ff9f43',d:1,u:' °C'},H:{a:'H',c:'#38e8ff',d:1,u:' %'},G:{a:'G',c:'#ffc542',d:0,u:''},V:{a:'V',c:'#2fb4ff',d:2,u:' V'},D:{a:'D',c:'#c792ff',d:0,u:' cm'}};
function envTab(k){ENV=k;document.querySelectorAll('#envTabs button').forEach(b=>b.classList.toggle('on',b.dataset.k===k));drawEnv();}
function drawEnv(){
  const c=$('envChart');if(!c||!c.offsetParent)return;
  const w=c.clientWidth||340,h=c.clientHeight||200;if(c.width!==w||c.height!==h){c.width=w;c.height=h;}
  const g=c.getContext('2d'),d=ENVD[ENV],arr=HS[d.a],pts=arr.filter(v=>v!==null),L=40,R=10,T=12,B=22;
  g.clearRect(0,0,w,h);g.font='10px Arial';
  if(pts.length<2){g.fillStyle='#7ea9ba';g.fillText('Waiting for data...',L,h/2);['envNow','envMin','envMax','envAvg'].forEach(i=>setText(i,'--'));return;}
  let mn=Math.min(...pts),mx=Math.max(...pts);if(mx-mn<1e-6){mn-=1;mx+=1;}const pad=(mx-mn)*.2;mn-=pad;mx+=pad;
  for(let i=0;i<=4;i++){const y=T+(h-T-B)*i/4;g.strokeStyle='rgba(80,160,240,.18)';g.beginPath();g.moveTo(L,y);g.lineTo(w-R,y);g.stroke();g.fillStyle='#8db3c4';g.fillText((mx-(mx-mn)*i/4).toFixed(d.d),4,y+3);}
  g.fillStyle='#8db3c4';g.fillText('-3 min',L,h-6);g.fillText('now',w-R-22,h-6);
  const step=(w-L-R)/(HMAX-1),n=arr.length,X=i=>w-R-(n-1-i)*step,Y=v=>T+(h-T-B)*(1-(v-mn)/(mx-mn));
  let first=-1,last=-1;arr.forEach((v,i)=>{if(v!==null){if(first<0)first=i;last=i;}});
  const gr=g.createLinearGradient(0,T,0,h-B);gr.addColorStop(0,d.c+'66');gr.addColorStop(1,d.c+'00');
  g.beginPath();let on=false;arr.forEach((v,i)=>{if(v===null)return;if(!on){g.moveTo(X(i),h-B);g.lineTo(X(i),Y(v));on=true;}else g.lineTo(X(i),Y(v));});g.lineTo(X(last),h-B);g.closePath();g.fillStyle=gr;g.fill();
  g.beginPath();on=false;arr.forEach((v,i)=>{if(v===null){on=false;return;}if(!on){g.moveTo(X(i),Y(v));on=true;}else g.lineTo(X(i),Y(v));});g.strokeStyle=d.c;g.lineWidth=2;g.shadowColor=d.c;g.shadowBlur=8;g.stroke();g.shadowBlur=0;
  g.fillStyle=d.c;g.beginPath();g.arc(X(last),Y(arr[last]),3.5,0,6.2832);g.fill();
  const av=pts.reduce((a,b)=>a+b,0)/pts.length,f=v=>v.toFixed(d.d)+d.u;
  setText('envNow',f(arr[last]));setText('envMin',f(Math.min(...pts)));setText('envMax',f(Math.max(...pts)));setText('envAvg',f(av));
}

function extRedraw(){drawEnv();drawSparks();drawMap();drawHorizon(sNow.P,sNow.Ro);drawWheelsNow();}

// ---------- battery ----------
const LIPO=[[3.30,0],[3.50,5],[3.60,10],[3.70,25],[3.75,40],[3.80,55],[3.85,65],[3.95,80],[4.05,92],[4.20,100]];
function pctV(v){const lo=CFG.vEmpty,hi=CFG.vFull;return Math.max(0,Math.min(100,(v-lo)/(hi-lo)*100));}   // % = share of the full voltage (12 V)
function cellPct(v){if(v<=LIPO[0][0])return 0;for(let i=1;i<LIPO.length;i++){if(v<=LIPO[i][0]){const a=LIPO[i-1],b=LIPO[i];return a[1]+(v-a[0])/(b[0]-a[0])*(b[1]-a[1]);}}return 100;}
let batEma=NaN;const batHist=[];
function updBattery(V1,V2,now){
  if(Number.isFinite(V1)){
    const pc=pctV(V1);
    batEma=Number.isFinite(batEma)?batEma*0.85+pc*0.15:pc;
    batHist.push([now,batEma]);if(batHist.length>200)batHist.shift();
    setText('batPct',batEma.toFixed(0));$('batbar').style.width=batEma+'%';
    const cv=V1/CFG.cells;
    setText('batPack',CFG.cells+'S · '+V1.toFixed(2)+' V of '+CFG.vFull+' V');
    const a=batHist[0],b=batHist[batHist.length-1],mins=(b[0]-a[0])/60000,drop=a[1]-b[1];
    if(mins>=1.5&&drop>0.3){const eta=b[1]/(drop/mins);setText('batEta',eta>600?'> 10 h':'~'+Math.round(eta)+' min');}
    else setText('batEta','Measuring...');
  }else{
    batEma=NaN;batHist.length=0;setText('batPct','NO DATA');$('batbar').style.width='0%';setText('batPack','No voltage input');setText('batEta','--');
  }
  setText('batV2',Number.isFinite(V2)?V2.toFixed(2)+' V':'NO DATA');
  setText('v1x',Number.isFinite(V1)?V1.toFixed(2)+' V':'NO DATA');
}

// ---------- environment ----------
function updEnv(T,Hu){
  const e=$('envExtra');if(!e)return;
  if(!Number.isFinite(T)||!Number.isFinite(Hu)||Hu<=0){e.textContent='DEW POINT: NO DATA';e.className='status err';return;}
  const a=17.62,b=243.12,al=Math.log(Hu/100)+a*T/(b+T),td=b*al/(a-al);
  let c='Comfortable';
  if(T>=32)c='Very hot';else if(T>=27&&Hu>=60)c='Hot & humid';else if(T>=27)c='Warm';else if(T<15)c='Cool';else if(Hu>70)c='Humid';else if(Hu<25)c='Dry air';
  e.textContent='DEW POINT: '+td.toFixed(1)+' °C  |  '+c;e.className='status'+((T>=40||T>=32)?' warn':'');
}

// ---------- alerts ----------
let AC=null;
['pointerdown','keydown'].forEach(ev=>addEventListener(ev,()=>{if(!AC){try{AC=new(window.AudioContext||window.webkitAudioContext)();}catch(e){}}},{once:true}));
function beep(f,d,at){setTimeout(()=>{try{if(!CFG.sound||!AC)return;const o=AC.createOscillator(),g=AC.createGain();o.type='square';o.frequency.value=f;g.gain.value=.04;o.connect(g);g.connect(AC.destination);o.start();o.stop(AC.currentTime+d);}catch(e){}},at||0);}
let prevAlerts=new Set();
function renderAlerts(list){
  const box=$('alerts');
  box.innerHTML=list.map(a=>'<div class="alert '+a.lv+'">'+(a.lv==='crit'?'⚠ ':'• ')+a.t+'</div>').join('');
  const crit=list.some(a=>a.lv==='crit');
  document.body.classList.toggle('alarm',crit);
  FX.alert=crit?1:(list.length?0.5:0);
  const keys=new Set(list.map(a=>a.k));
  list.forEach(a=>{if(!prevAlerts.has(a.k)){log(a.t,a.lv==='crit'?'err':'warn');if(a.lv==='crit'){beep(880,.14,0);beep(660,.14,200);}
    if(a.k==='ct'&&CFG.sound&&AC&&window.speechSynthesis){try{speechSynthesis.cancel();speechSynthesis.speak(new SpeechSynthesisUtterance('Warning. Board overheating.'));}catch(e){}}}});
  prevAlerts=keys;
}
function buildAlerts(s){
  const L=[];
  if(Number.isFinite(s.front)){
    if(s.front<CFG.alertCm)L.push({k:'obs',lv:'crit',t:'OBSTACLE AHEAD: '+s.front.toFixed(0)+' cm'});
    else if(s.front<CFG.alertCm*2)L.push({k:'obsw',lv:'warn',t:'Object near front: '+s.front.toFixed(0)+' cm'});
  }
  if(Number.isFinite(s.G)){
    if(s.G>=CFG.gasHigh)L.push({k:'gas',lv:'crit',t:'GAS HIGH: raw '+s.G});
    else if(s.G>=CFG.gasMed)L.push({k:'gasw',lv:'warn',t:'Gas level rising: raw '+s.G});
  }
  if(Number.isFinite(batEma)){
    if(batEma<15)L.push({k:'bat',lv:'crit',t:'LOW BATTERY: '+batEma.toFixed(0)+'%'});
    else if(batEma<30)L.push({k:'batw',lv:'warn',t:'Battery getting low: '+batEma.toFixed(0)+'%'});
  }
  const tilt=Math.max(Math.abs(s.P)||0,Math.abs(s.Ro)||0);
  if(tilt>=35)L.push({k:'tilt',lv:'crit',t:'ROVER TILTED '+tilt.toFixed(0)+'° - rollover risk'});
  else if(tilt>=25)L.push({k:'tiltw',lv:'warn',t:'Steep angle: '+tilt.toFixed(0)+'°'});
  if(Number.isFinite(s.CT)){
    if(s.CT>=CFG.ctCrit)L.push({k:'ct',lv:'crit',t:'BOARD OVERHEATING: '+s.CT.toFixed(1)+' °C - reduce load'});
    else if(s.CT>=CFG.ctWarn)L.push({k:'ctw',lv:'warn',t:'Board temperature high: '+s.CT.toFixed(1)+' °C'});
  }
  if(Number.isFinite(s.T)&&s.T>=45)L.push({k:'temp',lv:'warn',t:'High temperature: '+s.T.toFixed(1)+' °C'});
  return L;
}

// ---------- main per-poll update ----------
function extUpdate(d,nano){
  const now=Date.now();lastOk=now;
  const T=d.DHTOK?num(d.T):NaN,Hu=d.DHTOK?num(d.H):NaN,G=nano?num(d.G):NaN;
  const V1=nano?num(d.V1):NaN,V2=nano?num(d.V2):NaN;
  const P=d.MPUOK?num(d.PITCH):NaN,Ro=d.MPUOK?num(d.ROLL):NaN;
  const Lc=nano?num(d.L):NaN,Rc=nano?num(d.R):NaN;
  const front=(d.FD!==undefined)?((d.USOK&&d.FD!=='NA')?+d.FD:NaN):frontDist();
  sNow={T,Hu,G,V1,V2,P,Ro,front,CT:(d.CT!==undefined&&d.CT!=='NA'&&Number.isFinite(+d.CT))?+d.CT:NaN};

  odoStep(Lc,Rc,now);addMapPts(d);
  setText('odoDist',(odo.dist/1000).toFixed(2));setText('odoSpd',odo.spd.toFixed(1));
  setText('odoHdg',String(((Math.round(odo.th*180/Math.PI)%360)+360)%360));
  setText('odoBal',Number.isFinite(odo.bal)?(odo.bal>=0?'+':'')+odo.bal.toFixed(0)+'%':'--');
  FX.speed=Math.min(1,odo.spd/30);

  updBattery(V1,V2,now);updBattery2(V2);updEnv(T,Hu);updWheels(Lc,Rc,now,d.RL,d.RR);hazMark();cellMark();setText('odoZ',(-odo.z/1000).toFixed(2));baseNav();

  hpush(HS.T,T);hpush(HS.H,Hu);hpush(HS.G,G);hpush(HS.V,V1);hpush(HS.D,front);
  setText('spTv',f1(T));setText('spHv',f1(Hu));setText('spGv',Number.isFinite(G)?String(G):'--');setText('spVv',f1(V1,2));setText('spDv',f1(front,0));
  csvRows.push([new Date(now).toISOString(),f1(T),f1(Hu),Number.isFinite(G)?G:'',f1(V1,2),f1(V2,2),f1(front,0),f1(P),f1(Ro),Number.isFinite(Lc)?Lc:'',Number.isFinite(Rc)?Rc:'']);
  if(csvRows.length>5000)csvRows.shift();

  // camera HUD
  setText('hudFront','FRONT '+(Number.isFinite(front)?front.toFixed(0)+' cm':'--'));
  setText('hudBat','BAT '+(Number.isFinite(batEma)?batEma.toFixed(0)+'%':'--'));
  setText('hudTilt','P '+f1(P,0)+'° R '+f1(Ro,0)+'°');
  const bar=$('hudBar');
  if(Number.isFinite(front)){const pc=Math.min(100,front/200*100);bar.style.width=pc+'%';bar.style.background=front<CFG.alertCm?'#ff3355':(front<CFG.alertCm*2?'#ffd740':'#00e676');}
  else bar.style.width='0%';

  // horizon
  setText('hzTxt',f1(P)+'° / '+f1(Ro)+'°');
  const tilt=Math.max(Math.abs(P)||0,Math.abs(Ro)||0);
  setText('hzState',!Number.isFinite(P)?'NO IMU':tilt>=35?'DANGER':tilt>=25?'STEEP':'STABLE');

  // link / system
  latEma=latEma?latEma*0.7+lat*0.3:lat;
  setText('sysLat',Math.round(latEma)+' ms'+(latEma>400?' (slow)':''));
  setText('sysCl',d.CL!==undefined?String(d.CL):'--');
  if(d.UP!==undefined){const u=+d.UP;setText('sysUp',Math.floor(u/3600)+'h '+Math.floor((u%3600)/60)+'m '+(u%60)+'s');}
  if(d.HEAP!==undefined)setText('sysMem',Math.round(d.HEAP/1024)+' KB heap'+(d.PS?' · '+Math.round(d.PS/1048576)+' MB PSRAM':''));
  setText('sysRows',String(csvRows.length));
  if(firstPoll){
    firstPoll=false;
    if(d.FS!==undefined)$('camFs').value=d.FS;
    if(d.Q!==undefined){$('camQ').value=d.Q;setText('camQv',d.Q);}
    if(d.CAM)setText('camName',d.CAM);
    if(d.VF!==undefined)$('camVf').checked=!!d.VF;
    if(d.HM!==undefined)$('camHm').checked=!!d.HM;
  }

  renderAlerts(buildAlerts(sNow));
  riskUpdate();proUpdate(d);
  drawEnv();drawSparks();drawMap();drawHorizon(P,Ro);
}
function gasLv(){const G=sNow.G;return !Number.isFinite(G)?0:(G>=CFG.gasHigh?2:G>=CFG.gasMed?1:0);}
function hazMark(){const l=gasLv();if(!l)return;const z=MAP.haz[MAP.haz.length-1];if(!z||Math.hypot(odo.x-z[0],odo.y-z[1])>300){MAP.haz.push([odo.x,odo.y,l,sNow.G]);if(MAP.haz.length>60)MAP.haz.shift();}}
function nearestObj(){let m=NaN;const now=Date.now();for(const k in radarPts){const p=radarPts[k];if(now-p.t>1500||p.d===null)continue;if(!(m<=p.d))m=p.d;}return m;}
let bat2=NaN;
function updBattery2(V2){
  if(Number.isFinite(V2)&&V2>1){const pc=pctV(V2);bat2=Number.isFinite(bat2)?bat2*.85+pc*.15:pc;setText('batPct2',bat2.toFixed(0));$('bat2bar').style.width=bat2+'%';}
  else{bat2=NaN;setText('batPct2','--');$('bat2bar').style.width='0%';}
}
const WH={t:0,lt:0,L:NaN,R:NaN};
function wheel(id,ang){
  const c=$(id);if(!c||!c.offsetParent)return;const g=c.getContext('2d'),S=c.width,m=S/2;
  g.clearRect(0,0,S,S);g.save();g.translate(m,m);g.rotate(ang);
  g.fillStyle='#07182f';g.beginPath();g.arc(0,0,m-6,0,6.2832);g.fill();
  g.strokeStyle='#2f8ff0';g.lineWidth=3;g.shadowColor='#38e8ff';g.shadowBlur=10;g.stroke();g.shadowBlur=0;
  for(let i=0;i<24;i++){g.rotate(Math.PI/12);g.fillStyle='#1d5f9f';g.fillRect(m-15,-2.5,8,5);}
  g.strokeStyle='#38e8ff';g.lineWidth=2;
  for(let i=0;i<5;i++){g.rotate(Math.PI*2/5);g.beginPath();g.moveTo(8,0);g.lineTo(m-24,0);g.stroke();}
  g.fillStyle='#38e8ff';g.beginPath();g.arc(0,0,7,0,6.2832);g.fill();g.restore();
}
const AN={p:NaN,r:NaN,tp:NaN,tr:NaN,aL:0,aR:0,wl:0,wr:0,t:0,force:true};
function drawWheelsNow(){wheel('wheelL',AN.aL);wheel('wheelR',AN.aR);}
function updWheels(L,R,now,rl,rr){
  if(rl!==undefined&&rr!==undefined){   // RPM now comes from the firmware: instant, 0 when stopped, minus in reverse
    const cap=v=>Math.max(-25,Math.min(25,v));
    setText('rpmL',String(Math.round(rl)));setText('rpmR',String(Math.round(rr)));
    setText('left',String(Math.round(rl*CFG.ppr/60))+' p/s');setText('right',String(Math.round(rr*CFG.ppr/60))+' p/s');
    AN.wl=cap(rl/60*6.2832);AN.wr=cap(rr/60*6.2832);
    if(rl||rr)WH.lt=now;
    WH.L=L;WH.R=R;WH.t=now;AN.force=true;return;
  }
  const dt=(now-WH.t)/1000;
  if(WH.t&&dt>0&&Number.isFinite(L)&&Number.isFinite(WH.L)){
    const dL=Math.abs(L-WH.L),dR=Math.abs(R-WH.R);
    setText('rpmL',String(Math.round(dL/CFG.ppr/dt*60)));setText('rpmR',String(Math.round(dR/CFG.ppr/dt*60)));
    const cmd=driveCmd||((now-driveEnd<1200)?lastDrive:''),sg={F:[1,1],B:[-1,-1],L:[-1,1],R:[1,-1]}[cmd]||[1,1],cap=v=>Math.max(-25,Math.min(25,v));
    AN.wl=dL>0?cap(sg[0]*dL/CFG.ppr*6.2832/dt):0;AN.wr=dR>0?cap(sg[1]*dR/CFG.ppr*6.2832/dt):0;
    if(dL>0||dR>0)WH.lt=now;
  }
  WH.L=L;WH.R=R;WH.t=now;AN.force=true;
}
function animTick(ts){
  requestAnimationFrame(animTick);
  if(document.hidden)return;
  const dt=Math.min(.1,(ts-AN.t)/1000||0);if(dt<1/30)return;AN.t=ts;
  let ch=AN.force;AN.force=false;
  [['p','tp'],['r','tr']].forEach(([k,t])=>{const c=AN[k],tg=AN[t];
    if(!Number.isFinite(tg)){if(Number.isFinite(c)){AN[k]=NaN;ch=true;}return;}
    if(!Number.isFinite(c)){AN[k]=tg;ch=true;return;}
    if(Math.abs(tg-c)>.02){AN[k]=c+(tg-c)*Math.min(1,dt*7);ch=true;}});
  if(ch){dial('pitchGauge',AN.p);dial('rollGauge',AN.r);}
  if(Date.now()-WH.lt>900){AN.wl=0;AN.wr=0;}
  if(AN.wl||AN.wr||ch){AN.aL+=AN.wl*dt;AN.aR+=AN.wr*dt;drawWheelsNow();}
}
requestAnimationFrame(animTick);
let EFF_INST=null;
function applyInstalled(d){
  const I=Object.assign({},CFG.inst);
  if(d.INST){for(const k in d.INST){if(k in I)I[k]=I[k]&&!!d.INST[k];}}   // firmware HAS_xxx switches always win
  EFF_INST=I;
  if(!I.dht){d.DHTOK=false;d.T='NA';d.H='NA';}
  if(!I.gas)d.G='NA';
  if(!I.mpu){d.MPUOK=false;d.PITCH='NA';d.ROLL='NA';}
  if(!I.us){d.USOK=false;d.USE=false;d.D='NA';d.scan=[];}
  if(!I.enc){d.L='NA';d.R='NA';}
  if(!I.v1)d.V1='NA';
  if(!I.v2)d.V2='NA';
}
function notInstalledLabels(){
  [['dht','dhtStatus'],['gas','gasStatus'],['mpu','mpuStatus'],['us','usStatus'],['enc','encStatus'],['v1','vStatus1'],['v2','vStatus2']].forEach(([k,id])=>{
    if(!(EFF_INST||CFG.inst)[k]){const e=$(id);if(e){e.textContent='NOT INSTALLED';e.className='status ni';}}
  });
}
function camRetry(){setText('camMsgTxt','Restarting the camera, wait a few seconds...');fetch('/camreinit').catch(()=>{});}
function tagEl(id,t,l){const e=$(id);e.textContent=t;e.className='l'+l;}
function riskUpdate(){
  const s=sNow,lv=(v,a,b)=>!Number.isFinite(v)?-1:(v>=b?2:v>=a?1:0);
  const tilt=Math.max(Math.abs(s.P)||0,Math.abs(s.Ro)||0);
  const f=Number.isFinite(s.front)?(s.front<CFG.alertCm?2:s.front<CFG.alertCm*2?1:0):-1;
  const R=[['rkGas',lv(s.G,CFG.gasMed,CFG.gasHigh)],['rkHeat',lv(s.T,38,45)],['rkSlope',Number.isFinite(s.P)?(tilt>=35?2:tilt>=20?1:0):-1],['rkObs',f],['rkChip',lv(s.CT,CFG.ctWarn,CFG.ctCrit)]];
  setText('ctVal',Number.isFinite(s.CT)?s.CT.toFixed(1)+' °C':'NO DATA');
  let m=0;
  R.forEach(([id,l])=>{m=Math.max(m,l);const e=$(id);e.textContent=['NO DATA','NORMAL','CAUTION','HIGH'][l+1];e.className='rk l'+l;});
  const e=$('riskLvl');e.textContent=['NORMAL','CAUTION','HIGH RISK'][m];e.className='l'+m;
  setText('riskWhy',m===0?'All readings normal':m===1?'Check highlighted factors':'Stop and review hazards');
  tagEl('tSt',!Number.isFinite(s.T)?'No data':s.T>=45?'High':s.T>=38?'Warm':'Normal',!Number.isFinite(s.T)?-1:s.T>=45?2:s.T>=38?1:0);
  tagEl('hSt',!Number.isFinite(s.Hu)?'No data':s.Hu>85?'Humid':s.Hu<20?'Dry':'Normal',!Number.isFinite(s.Hu)?-1:(s.Hu>85||s.Hu<20)?1:0);
  tagEl('dSt',f<0?(SONAR_OK?'No object within 4 m':'Offline'):['Clear','Near','Blocked'][f],f<0?(SONAR_OK?0:-1):f);
}
let SCAN_ON=false,ENC_SEEN=false,SONAR_OK=false,BR_ON=false,TG_ON=false,SCAN_MS=45,BR_LAST=0,TG_LAST=0;
const RTB={on:false,list:[],i:0,t0:0,gap:0,Ls:0,Rs:0,pp:0,ppT:0,rate:0};
// v8.43 RETURN TO BASE = replay of what you drove, backwards, measured by the WHEEL ENCODERS (distance), not by time.
// Every held move (F/B/L/R) is saved with the wheel pulses it travelled. The return runs the moves in reverse order,
// each one inverted (F<->B, L<->R), until the same number of pulses has been counted. Time is only the fallback.
const REC={segs:[],cur:null},INV={F:'B',B:'F',L:'R',R:'L'},ENCN={L:NaN,R:NaN,t:0};
function encNow(){return Number.isFinite(ENCN.L)&&Number.isFinite(ENCN.R);}
function recNote(c){if(!INV[c])return;if(REC.cur&&REC.cur.c===c)return;recEnd();REC.cur={c,t0:Date.now(),L:ENCN.L,R:ENCN.R};}
function recEnd(){const s=REC.cur;if(!s)return;REC.cur=null;const ms=Date.now()-s.t0;if(ms<80)return;
  REC.segs.push({c:s.c,ms,L:s.L,R:s.R,tr:null,tEnd:Date.now()});if(REC.segs.length>400)REC.segs.shift();}
function recSettle(force){   // travel pulses of a finished move are read a moment after it stops (coasting pulses included)
  const now=Date.now();
  REC.segs.forEach(s=>{if(s.tr===null&&(force||now-s.tEnd>800)){s.tr=(encNow()&&Number.isFinite(s.L))?Math.abs(ENCN.L-s.L)+Math.abs(ENCN.R-s.R):0;}});
}
function rtbBtnUI(){const b=$('rtbBtn');if(!b)return;b.textContent=RTB.on?'STOP RETURN':'RETURN TO BASE';b.classList.toggle('on',RTB.on);}
function rtbStop(why){if(!RTB.on)return;RTB.on=false;driveRelease();mfetch('/motor?cmd=S').catch(()=>{});rtbBtnUI();log('Return to base: '+why,why==='arrived at base'?'ok':'warn');}
function segText(s){const mm=Math.PI*CFG.wheelMm/CFG.ppr;
  if(s.c==='F'||s.c==='B')return s.c+' '+(s.tr/2*mm/10).toFixed(0)+' cm';
  return s.c+' '+(s.tr/2*mm/CFG.baseMm*57.3).toFixed(0)+'\u00b0';}
function rtbToggle(){
  if(RTB.on){rtbStop('stopped');return;}
  recEnd();recSettle(true);
  if(!REC.segs.length){log('Return to base: no moves recorded yet (drive first)','warn');return;}
  const useEnc=ENC_SEEN&&REC.segs.some(s=>s.tr>=2);
  RTB.list=REC.segs.slice().reverse().map(s=>({c:INV[s.c],ms:s.ms,tr:s.tr,o:s}));RTB.i=0;RTB.t0=0;RTB.gap=0;RTB.on=true;RTB.enc=useEnc;rtbBtnUI();
  log('Return to base ('+(useEnc?'by encoder distance':'by time')+'): '+RTB.list.map(s=>segText({c:s.o.c,tr:s.tr})).slice(0,6).join(', ')+(RTB.list.length>6?' ...':'')+' - reversed. Turn AUTO BRAKE on for safety.','ok');
}
function rtbTick(){
  if(!RTB.on)return;
  const now=Date.now();
  if(RTB.i>=RTB.list.length){REC.segs.length=0;rtbStop('arrived at base');return;}
  if(RTB.gap&&now<RTB.gap)return;
  const s=RTB.list[RTB.i];
  if(!RTB.t0){RTB.t0=now;RTB.Ls=ENCN.L;RTB.Rs=ENCN.R;RTB.pp=0;RTB.ppT=ENCN.t;RTB.rate=0;}
  let done=false;
  if(RTB.enc&&s.tr>=2&&encNow()){
    const p=Math.abs(ENCN.L-RTB.Ls)+Math.abs(ENCN.R-RTB.Rs);
    if(p!==RTB.pp){const dt=(ENCN.t-RTB.ppT)/1000;if(dt>0.05&&RTB.ppT)RTB.rate=(p-RTB.pp)/dt;RTB.pp=p;RTB.ppT=ENCN.t;}
    const est=p+RTB.rate*Math.max(0,Math.min(.5,(now-ENCN.t)/1000))+RTB.rate*.15;   // data is up to 0.4 s old and the rover coasts a little after STOP
    done=est>=s.tr||(now-RTB.t0)>s.ms*2+2000;
  }else done=(now-RTB.t0)>=s.ms;
  if(done){driveRelease();RTB.i++;RTB.t0=0;RTB.gap=now+900;return;}
  driveSend(s.c);
}
setInterval(rtbTick,100);
addEventListener('pointerdown',e=>{if(RTB.on&&e.target.closest&&e.target.closest('[data-hold],.stp'))rtbStop('manual control');},true);
addEventListener('keydown',e=>{if(RTB.on&&(keyOf(e)||e.key===' '))rtbStop('manual control');},true);
function battSave(){const l=Number($('battLow').value)||0,c=Number($('battCut').value)||0;fetch('/batt?low='+l+'&cut='+c).then(()=>log('Battery limits saved','ok')).catch(()=>log('Save failed','err'));}
let BAT_LM=false,BAT_CT=false;
function battUI(d){
  const l=$('battLow'),c=$('battCut');
  if(l&&document.activeElement!==l&&d.BL!==undefined)l.value=Number(d.BL)||0;
  if(c&&document.activeElement!==c&&d.BC!==undefined)c.value=Number(d.BC)||0;
  setText('battNote',d.BCT?' CUTOFF ACTIVE: motors blocked':(d.BLM?' LOW BATTERY: speed limited':''));
  if(!!d.BLM!==BAT_LM){BAT_LM=!!d.BLM;if(BAT_LM)log('Low motor battery: speed limited','warn');}
  if(!!d.BCT!==BAT_CT){BAT_CT=!!d.BCT;if(BAT_CT)log('Motor battery cutoff: rover stopped (Settings has an override)','err');}
}
function safetyUI(){const b=$('brakeBtn'),t=$('tiltBtn');if(b){b.textContent='AUTO BRAKE: '+(BR_ON?'ON':'OFF');b.classList.toggle('on',BR_ON);}if(t){t.textContent='ROLLOVER GUARD: '+(TG_ON?'ON':'OFF');t.classList.toggle('on',TG_ON);}}
function brakeToggle(){fetch('/safety?brake='+(BR_ON?0:1)+'&cm='+Math.max(10,Math.round(CFG.alertCm||25))).then(()=>{BR_ON=!BR_ON;safetyUI();}).catch(()=>{});}
function tiltToggle(){fetch('/safety?tilt='+(TG_ON?0:1)).then(()=>{TG_ON=!TG_ON;safetyUI();}).catch(()=>{});}
function scanSpeed(v){fetch('/scancfg?ms='+v).then(()=>{SCAN_MS=Number(v);}).catch(()=>{});}
function hwTest(u){fetch(u).then(r=>r.text()).then(t=>log(t,'warn')).catch(()=>log('Test request failed','err'));}
function radarAdvice(){
  const now=Date.now(),S={R:[15,60,[]],F:[61,119,[]],L:[120,165,[]]};
  for(const k in radarPts){const p=radarPts[k];if(now-p.t>RADAR_FADE_MS)continue;const a=Number(k);
    for(const n in S){if(a>=S[n][0]&&a<=S[n][1])S[n][2].push(p.d===null?999:p.d);}}
  const res=[];for(const n in S){const v=S[n][2];if(v.length)res.push({n:n,m:Math.min.apply(null,v)});}
  if(res.length<2)return '';
  res.sort((a,b)=>b.m-a.m);const nm={R:'RIGHT',F:'FRONT',L:'LEFT'};
  return 'Clearest: '+nm[res[0].n]+(res[0].m>=999?' (free)':' ('+res[0].m.toFixed(0)+' cm)');
}
async function setLevel(){try{const r=await fetch('/level');const t=await r.text();alert(t);}catch(e){alert('Could not reach the rover');}}
function scanUI(){const b=$('scanBtn');if(!b)return;b.textContent=SCAN_ON?'SCAN: ON (tap to stop)':'SCAN: OFF (tap to start)';b.classList.toggle('on',SCAN_ON);setText('scanNote',SCAN_ON?'Servo sweeping 15° to 165°.':'Servo parked straight ahead (90°). Distance is still measured.');}
function scanToggle(){const want=SCAN_ON?0:1;fetch('/scan?on='+want).then(()=>{SCAN_ON=!!want;scanUI();}).catch(()=>{});}
function proUpdate(d){
  const cm=$('camMsg');
  if(d.CR===false){
    const ce=num(d.CE),E={262:'the camera answered but the driver rejected JPEG mode (0x106). Software JPEG fallback also failed: check the flat cable, press it fully in, and try another OV3660/OV2640 module',261:'camera not detected. Push the flat cable fully in (right direction) and check the camera pin map',257:'not enough memory. Set Tools > PSRAM > OPI PSRAM and upload again',259:'camera is in a wrong state, press Retry',131073:'camera not detected. Check the flat cable and the pin map'};
    setText('camMsgTxt','Error 0x'+(Number.isFinite(ce)?ce.toString(16):'?')+': '+(E[ce]||'camera start failed')+'. PSRAM: '+(d.PF?'found':'NOT found, set OPI PSRAM')+'.');
    cm.hidden=false;
  }else cm.hidden=true;
  if(d.SC!==undefined&&!!d.SC!==SCAN_ON){SCAN_ON=!!d.SC;scanUI();}
  battUI(d);
  if(d.BR!==undefined){BR_ON=!!d.BR;TG_ON=!!d.TG;if(d.SMS)SCAN_MS=Number(d.SMS);safetyUI();
    const sn=$('safeNote');if(sn)sn.textContent=d.BCT?'BATTERY CUTOFF: motors blocked (see Settings)':d.BLM?'LOW BATTERY: speed limited':d.BRH?'AUTO BRAKE stopped the rover: obstacle ahead':(d.TGH?'ROLLOVER GUARD stopped the rover: slope too steep':(d.GGH?'GAS GATE stopped the rover: gas level too high':((d.TG&&!d.MPUOK)?'ROLLOVER GUARD is ON but the MPU6500 is offline: it cannot protect':((d.BR&&!d.USOK)?'AUTO BRAKE is ON but the ultrasonic sensor is offline: it cannot protect':''))));
    if(d.BRH&&Date.now()-BR_LAST>5000){BR_LAST=Date.now();log('Auto brake: obstacle ahead, rover stopped','warn');}
    if(d.TGH&&Date.now()-TG_LAST>5000){TG_LAST=Date.now();log('Tilt guard: rover stopped','warn');}}
  const pn=num(d.pan),tl=num(d.tilt),q=num(d.Q);
  setText('panV',Number.isFinite(pn)?String(pn):'--');setText('tiltV',Number.isFinite(tl)?String(tl):'--');
  setText('panS',Number.isFinite(pn)?String(pn):'--');setText('tiltS',Number.isFinite(tl)?String(tl):'--');
  const nr=nearestObj(),fr=sNow.front,ra=radarAdvice();setText('scDist',Number.isFinite(fr)?fr.toFixed(0)+' cm':(SONAR_OK?'No object ahead':'NO DATA'));setText('scInfo',(Number.isFinite(nr)?'Nearest anywhere: '+nr.toFixed(0)+' cm':'')+(ra?'   |   '+ra:''));
  const RES=['320x240','400x296','640x480','800x600','1024x768','1280x720','1600x1200','1920x1080','2048x1536'],fq=num(d.FS);
  setText('camQL',Number.isFinite(q)?(q<=14?'High':q<=22?'Medium':'Low')+(Number.isFinite(fq)&&RES[fq]?' · '+RES[fq]:''):'--');
  setText('clCnt',d.CL!==undefined?String(d.CL):'--');
  const n=latEma<150?4:latEma<300?3:latEma<600?2:1;
  document.querySelectorAll('#sig i').forEach((e,i)=>e.classList.toggle('on',i<n));
}
function extOffline(){
  renderAlerts([{k:'link',lv:'crit',t:'LINK LOST: rover not responding'}]);
  setText('sysLat','no link');
  try{sNow=Object.assign({},sNow,{front:NaN});setText('scDist','NO DATA');setText('batPct','--');MAP.cur=null;MAP.front=null;drawMap();}catch(e){}   // v8.45: link lost = the map stops drawing live items
}
function csvDownload(){
  const head='time,temp_c,humidity_pct,gas_adc,batt_v,supply2_v,front_cm,pitch_deg,roll_deg,left_pulses,right_pulses\n';
  const blob=new Blob([head+csvRows.map(r=>r.join(',')).join('\n')],{type:'text/csv'});
  const a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download='rover_telemetry_'+Date.now()+'.csv';a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),2000);log('Telemetry CSV saved ('+csvRows.length+' rows)');
}
function camFull(){const w=document.querySelector('.camwrap');(w.requestFullscreen||w.webkitRequestFullscreen||function(){}).call(w);}

// ===================== dark telemetry + LiDAR terrain background =====================
(function(){
  const cv=document.getElementById('bgfx');if(!cv)return;
  const g=cv.getContext('2d');
  const reduce=window.matchMedia&&matchMedia('(prefers-reduced-motion: reduce)').matches;
  let mode='high',W=0,H=0,t0=3,last=0,acc=0,off=0,raf=0;
  function mk(seed){const v=new Float32Array(256);let s=seed;for(let i=0;i<256;i++){s=(s*1664525+1013904223)>>>0;v[i]=s/4294967296;}
    return x=>{const i=Math.floor(x),f=x-i,a=v[i&255],b=v[(i+1)&255],u=f*f*(3-2*f);return a+(b-a)*u;};}
  const A=mk(7),B=mk(23),C=mk(41);
  const hf=(x,z)=>A(x*.13+z*.31)*.5+B(x*.31-z*.17+9)*.3+C(x*.07+z*.09+4)*.6;
  function draw(dt){
    t0+=dt;if(mode==='high')off+=dt*1.1;
    const small=W<700,hy=H*.34,R=small?30:50,NX=small?40:76,fr=off%1,zb=Math.floor(off);
    let bg=g.createLinearGradient(0,0,0,H);bg.addColorStop(0,'#010812');bg.addColorStop(.4,'#03172e');bg.addColorStop(1,'#020b17');
    g.globalAlpha=1;g.fillStyle=bg;g.fillRect(0,0,W,H);
    if(mode==='off')return;
    let gl=g.createRadialGradient(W*.85,0,0,W*.85,0,W*.7);gl.addColorStop(0,'rgba(30,130,230,.24)');gl.addColorStop(1,'rgba(30,130,230,0)');g.fillStyle=gl;g.fillRect(0,0,W,H);
    gl=g.createRadialGradient(W*.1,H,0,W*.1,H,W*.6);gl.addColorStop(0,'rgba(0,190,210,.16)');gl.addColorStop(1,'rgba(0,190,210,0)');g.fillStyle=gl;g.fillRect(0,0,W,H);
    // horizon glow
    const hg=g.createLinearGradient(0,hy-20,0,hy+60);hg.addColorStop(0,'rgba(56,232,255,0)');hg.addColorStop(.35,'rgba(56,232,255,.18)');hg.addColorStop(1,'rgba(56,232,255,0)');g.fillStyle=hg;g.fillRect(0,hy-20,W,80);
    // telemetry radar ring (top right)
    const rx=W*.9,ry=H*.15,rr=Math.min(W,H)*.16;
    g.lineWidth=1;g.strokeStyle='rgba(90,190,255,.14)';
    [1,.66,.33].forEach(k=>{g.beginPath();g.arc(rx,ry,rr*k,0,6.2832);g.stroke();});
    g.beginPath();g.moveTo(rx-rr,ry);g.lineTo(rx+rr,ry);g.moveTo(rx,ry-rr);g.lineTo(rx,ry+rr);g.stroke();
    const ang=t0*1.1,sw=g.createRadialGradient(rx,ry,0,rx,ry,rr);sw.addColorStop(0,'rgba(56,232,255,.0)');sw.addColorStop(1,'rgba(56,232,255,.22)');
    g.fillStyle=sw;g.beginPath();g.moveTo(rx,ry);g.arc(rx,ry,rr,ang-.6,ang);g.closePath();g.fill();
    // LiDAR terrain point cloud
    const sweepPos=(t0*.16)%1.3;
    for(let r=0;r<R;r++){
      const t=(r+fr)/R,zi=r-zb,y0=hy+(H*1.05-hy)*Math.pow(t,1.7),span=W*(.3+1.6*t),sc=(.35+t)*H*.2;
      const near=Math.abs(t-sweepPos)<.035,sz=(.9+2.3*t)*(near?1.7:1);
      let px=0,py=0;
      for(let xi=0;xi<=NX;xi++){
        const h=hf(xi*(76/NX),zi),x=W/2+(xi/NX-.5)*span,y=y0-h*sc;
        const a=Math.min(1,(.2+1.0*Math.pow(t,.8))*(.45+h*.9)*(near?2.2:1));
        g.globalAlpha=a;
        g.fillStyle=near?'#e6fbff':(h>1.0?'#ffc060':(h>.62?'#38e8ff':'#2f8cff'));
        g.fillRect(x,y,sz,sz);
        if(r%4===0&&xi>0){g.globalAlpha=a*.35;g.strokeStyle='#4aa8ff';g.lineWidth=.6;g.beginPath();g.moveTo(px,py);g.lineTo(x,y);g.stroke();}
        px=x;py=y;
      }
    }
    g.globalAlpha=1;
    // HUD corner brackets
    g.strokeStyle='rgba(90,190,255,.35)';g.lineWidth=1.5;const m=14,L=22;
    [[m,m,1,1],[W-m,m,-1,1],[m,H-m,1,-1],[W-m,H-m,-1,-1]].forEach(c=>{g.beginPath();g.moveTo(c[0],c[1]+c[3]*L);g.lineTo(c[0],c[1]);g.lineTo(c[0]+c[2]*L,c[1]);g.stroke();});
    g.fillStyle='rgba(120,200,255,.35)';g.font='10px monospace';g.fillText('LIDAR TERRAIN SCAN',m+8,H-m-6);
  }
  function resize(){W=cv.width=innerWidth;H=cv.height=innerHeight;draw(0);}
  function loop(ts){
    raf=requestAnimationFrame(loop);
    if(document.hidden||mode!=='high')return;
    const dt=Math.min(.1,(ts-last)/1000||0);acc+=dt;last=ts;
    if(acc<1/24)return;const s=acc;acc=0;draw(s);
  }
  window.setFx=m=>{mode=(reduce&&m==='high')?'low':m;cancelAnimationFrame(raf);draw(0);if(mode==='high'){last=performance.now();raf=requestAnimationFrame(loop);}};
  addEventListener('resize',resize);
  resize();
  window.setFx(typeof CFG!=='undefined'?CFG.fx:'high');
})();

let updBusy=false;
const IMU_LAST={p:null,r:null,t:0};
let failCnt=0;
async function update(){
  if(updBusy)return;   // never pile up requests on the small web server
  updBusy=true;
  const ac=new AbortController(),tmo=setTimeout(()=>ac.abort(),6000);   // v8.45: 4 s -> 6 s
  try{
    const t0=performance.now();
    const r=await fetch('/data?x='+Date.now(),{cache:'no-store',signal:ac.signal});
    const d=await r.json();
    failCnt=0;
    {   // hold the last good pitch/roll for 2.5 s: one missing sample must not make the needles fall and climb back
      const ok=d.MPUOK&&d.PITCH!=='NA'&&d.ROLL!=='NA';
      if(ok){IMU_LAST.p=d.PITCH;IMU_LAST.r=d.ROLL;IMU_LAST.t=Date.now();}
      else if(IMU_LAST.t&&Date.now()-IMU_LAST.t<2500){d.MPUOK=true;d.PITCH=IMU_LAST.p;d.ROLL=IMU_LAST.r;}
    }
    lat=performance.now()-t0;
    applyInstalled(d);

    setText('ip',location.hostname);

    const nano=!!d.nano;
    setText('nanoTop',nano?'- Online':'NO DATA');
    document.getElementById('nanoTop').className=nano?'ok':'bad';

    setText('temp',d.DHTOK?d.T:'NO DATA');
    setText('hum',d.DHTOK?d.H:'NO DATA');
    setText('gas',nano&&d.G!=='NA'?d.G:'NO DATA');
    if(!(nano&&d.L!=='NA')){setText('left','NO DATA');setText('right','NO DATA');}

    const pitchNum = d.MPUOK && d.PITCH!=='NA' ? Number(d.PITCH) : NaN;
    const rollNum = d.MPUOK && d.ROLL!=='NA' ? Number(d.ROLL) : NaN;
    setText('pitch',Number.isFinite(pitchNum)?pitchNum.toFixed(1):'NO DATA');
    setText('roll',Number.isFinite(rollNum)?rollNum.toFixed(1):'NO DATA');
    document.getElementById('pitchbar').style.width=Number.isFinite(pitchNum)?Math.min(100,Math.abs(pitchNum)/90*100)+'%':'0%';
    document.getElementById('rollbar').style.width=Number.isFinite(rollNum)?Math.min(100,Math.abs(rollNum)/90*100)+'%':'0%';
    setText('imuSummary',d.MPUOK?'Orientation data live':'MPU6500 unavailable');
    setText('mpuRaw',(d.MPUOK&&d.AX!=='NA')?d.AX+' / '+d.AY+' / '+d.AZ:'--');setText('mpuGyr',(d.MPUOK&&d.GX!=='NA')?d.GX+' / '+d.GY+' / '+d.GZ:'--');
    const imuDot=document.querySelector('.imu-dot');
    imuDot.style.background=d.MPUOK?'#00e676':'#ff3355';
    imuDot.style.boxShadow='0 0 9px '+(d.MPUOK?'#00e676':'#ff3355');

    // Ultrasonic + scanning servo (real values only)
    if(nano&&d.USOK)window.V9U=Date.now();
    const us=nano&&(d.USOK||(Date.now()-(window.V9U||0)<6000));
    const fdv=(d.FD!==undefined)?d.FD:d.D;
    const distNum=us&&fdv!=='NA'?Number(fdv):NaN;
    const angNum=nano&&d.SA!=='NA'?Number(d.SA):NaN;
    const usSilent=!us&&nano&&d.USE;
    SONAR_OK=!!us;
    setText('dist',Number.isFinite(distNum)?distNum.toFixed(1):(us?'NO OBJECT':(usSilent?'NO ECHO':'NO DATA')));
    setText('scanAng',us&&Number.isFinite(angNum)?String(angNum):'N/A');
    if(nano&&Array.isArray(d.scan)){
      d.scan.forEach(s=>{radarPts[s[0]]={d:s[1]<0?null:s[1],t:Date.now()-s[2]};});
    }
    if(us)radarNote(angNum);

    updateGas(nano,d.G);
    updateVolt(nano,d);

    status('dhtStatus',nano&&d.DHTOK);
    status('gasStatus',nano&&d.G!=='NA');
    status('mpuStatus',nano&&d.MPUOK);
    if(nano&&(num(d.L)>0||num(d.R)>0))ENC_SEEN=true;
    {const e=document.getElementById('encStatus');if(nano&&d.INST&&d.INST.enc){e.textContent=ENC_SEEN?'ONLINE':'ONLINE (idle)';e.className='status';}else status('encStatus',ENC_SEEN,'NO PULSES YET');}
    if(usSilent){const e=document.getElementById('usStatus');e.textContent='NO ECHO';e.className='status warn';}else status('usStatus',us,'OFFLINE');
    {const e=document.getElementById('servoStatus');if(d.INST&&!d.INST.scan){e.textContent='NOT INSTALLED';e.className='status ni';}else{e.textContent=nano?(SCAN_ON?'SWEEPING':'ONLINE'):'OFFLINE';e.className='status '+(nano?'':'err');}}
    status('uartStatus',nano);

    const g=(!nano||d.G==='NA')?NaN:Number(d.G);
    document.getElementById('gasbar').style.width=Number.isFinite(g)?Math.min(100,Math.max(0,g/1023*100))+'%':'0%';
    const t=d.DHTOK?Number(d.T):NaN;
    const h=d.DHTOK?Number(d.H):NaN;
    document.getElementById('tempbar').style.width=Number.isFinite(t)?Math.min(100,Math.max(0,t/50*100))+'%':'0%';
    document.getElementById('hbar').style.width=Number.isFinite(h)?Math.min(100,Math.max(0,h))+'%':'0%';

    notInstalledLabels();
    try{extUpdate(d,nano);}catch(e2){console.error('ext',e2);}
  }catch(e){
    if(++failCnt<5) return;   // v8.45: 3 -> 5: a few slow replies (camera busy) are not 'offline': keep showing the last values
    try{extOffline();}catch(e3){}
    ['dhtStatus','gasStatus','mpuStatus','encStatus','usStatus','servoStatus','uartStatus'].forEach(id=>status(id,false));
    setText('dist','NO DATA');
    setText('scanAng','N/A');
    updateGas(false,'NA');
    updateVolt(false,{});
  }finally{clearTimeout(tmo);updBusy=false;}
}

setInterval(update,250);
update();
setInterval(()=>{
  const s=Math.floor((Date.now()-startTime)/1000);
  setText('mission',String(Math.floor(s/3600)).padStart(2,'0')+':'+String(Math.floor((s%3600)/60)).padStart(2,'0')+':'+String(s%60).padStart(2,'0'));
},1000);

setupHold();
cfgInit();setView('dash');
(function(){
  let fpsC=0;$('stream').addEventListener('load',()=>fpsC++);
  setInterval(()=>{const d=new Date();setText('clock',d.toLocaleDateString()+' '+d.toLocaleTimeString());setText('fps',String(fpsC));fpsC=0;$('recDot').style.display=recording?'inline':'none';},1000);
})();
log('Dashboard initialized');
</script>

<style>
.v9blk{margin-top:12px;padding-top:10px;border-top:1px solid rgba(80,170,255,.25)}
.v9blk h4{margin:0 0 8px;font-size:12px;letter-spacing:1.5px;color:#7fd8ff}
.v9row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}
.v9b{background:linear-gradient(#10508f,#082f5e);border:1px solid #2f8ff0;color:#eaf6ff;border-radius:9px;padding:9px 14px;font-weight:800;letter-spacing:1px;font-size:12px;cursor:pointer}
.v9b:hover{filter:brightness(1.2)}.v9b.red{background:linear-gradient(#a32035,#5c0f1d);border-color:#ff6b81}
.v9t{width:100%;border-collapse:collapse;font-size:12px}.v9t td,.v9t th{padding:5px 8px;border-bottom:1px solid rgba(80,170,255,.18);text-align:left}
.v9tag{display:inline-block;padding:2px 9px;border-radius:12px;font-size:11px;font-weight:800;border:1px solid}
.v9ok{color:#33ff99;border-color:#33ff99}.v9w{color:#ffd24a;border-color:#ffd24a}.v9c{color:#ff5470;border-color:#ff5470}
#v9info{display:grid;grid-template-columns:1.2fr 1fr;gap:14px;margin-top:12px}
.v9k{display:flex;justify-content:space-between;padding:6px 0;border-bottom:1px solid rgba(80,170,255,.15);font-size:12px}
</style>
<script>
(function(){
const $=id=>document.getElementById(id),num=v=>{const n=parseFloat(v);return isFinite(n)?n:null};
let D=null,DT=0;const BB=[],LS=k=>{try{return localStorage.getItem(k)}catch(e){return null}},SS=(k,v)=>{try{localStorage.setItem(k,v)}catch(e){}};
const V=JSON.parse(LS('v9')||'{}');V.v1=V.v1||7.0;V.v2=V.v2||6.5;V.gap=V.gap||20;
const of=window.fetch;window.fetch=function(u,o){const r=of.apply(this,arguments);if(String(u).indexOf('/data')===0)r.then(x=>x.clone().json()).then(d=>{D=d;DT=Date.now();window.V9LAST=d;window.V9T=DT;BB.push({t:DT,d});while(BB.length&&DT-BB[0].t>300000)BB.shift()}).catch(()=>{});return r};
function api(u){return fetch(u).catch(()=>{})}
// ---------- Light (flash) controls ----------
function addLight(){if($('v9light'))return;const t=[...document.querySelectorAll('.panel')].find(p=>/CONTROL PANEL/i.test((p.querySelector('.title')||{}).textContent||''));if(!t)return;
 t.insertAdjacentHTML('beforeend','<div class="v9blk" id="v9light"><h4>LIGHT / FLASH</h4><div class="v9row"><button class="v9b" data-l="on">LIGHT ON</button><button class="v9b" data-l="off">OFF</button><button class="v9b" data-l="blink">BLINK</button><button class="v9b red" data-l="sos">SOS</button><input type="color" id="v9col" value="#ffffff" style="width:44px;height:34px;border:0;background:none"></div><small style="color:#8fb4e0">Board RGB LED. Needs the firmware light command.</small></div>');
 t.querySelectorAll('[data-l]').forEach(b=>b.onclick=()=>api('/light?mode='+b.dataset.l+'&c='+$('v9col').value.slice(1)))}
// ---------- Rename guard, settings rows ----------
function tidy(){document.querySelectorAll('button,span,b').forEach(e=>{if(e.children.length===0&&/ROLLOVER GUARD/.test(e.textContent))e.textContent=e.textContent.replace('ROLLOVER GUARD','ROLLOVER GUARD')})}
function addSet(){const g=document.querySelector('.setgrid');if(!g||$('v9set'))return;
 g.insertAdjacentHTML('beforeend','<div class="set-row" id="v9set" style="grid-column:1/-1"><span><b>Rollover guard limit</b><small>Forward is blocked only when pitch or roll passes this angle (very steep). Reverse and turns always work.</small></span><span><input type="range" id="v9lim" min="15" max="80" value="65"> <b id="v9limv">65</b>&deg;</span></div><div class="set-row"><span><b>Motor battery alert (V1)</b><small>Message and beep below this voltage.</small></span><input type="number" step="0.1" id="v9v1" value="'+V.v1+'" style="width:70px"></div><div class="set-row"><span><b>Board battery alert (V2)</b><small>Message and beep below this voltage.</small></span><input type="number" step="0.1" id="v9v2" value="'+V.v2+'" style="width:70px"></div><div class="set-row"><span><b>Robot width</b><small>Used for the tunnel gap estimate (cm).</small></span><input type="number" id="v9gap" value="'+V.gap+'" style="width:70px"></div>');
 $('v9lim').oninput=e=>{$('v9limv').textContent=e.target.value;api('/safety?lim='+e.target.value)};
 ['v9v1','v9v2','v9gap'].forEach(i=>$(i).onchange=()=>{V.v1=+$('v9v1').value;V.v2=+$('v9v2').value;V.gap=+$('v9gap').value;SS('v9',JSON.stringify(V))})}
// ---------- Radar additions ----------
function radarX(){const c=$('radarCanvas');if(!c||!c.offsetParent||typeof radarPts==='undefined')return;const L0=window.V9LAST;if(!L0||Date.now()-(window.V9U||0)>6000||Date.now()-(window.V9T||0)>8000){if($('v9obj'))$('v9obj').innerHTML='<tr><td colspan="4" style="color:#7893b8">NO DATA</td></tr>';['v9L','v9R','v9G','v9B'].forEach(i=>{if($(i))$(i).textContent='NO DATA'});return}const x=c.getContext('2d'),W=c.width,H=c.height,cx=W/2,cy=H-26,R=Math.min(H-52,W/2-30),Dg=Math.PI/180,now=Date.now(),MX=RADAR_MAX_CM;
 const hits=[];for(const k in radarPts){const p=radarPts[k];if(p.d===null||p.d>=MX)continue;const age=now-p.t;if(age>RADAR_FADE_MS)continue;hits.push({a:+k,d:p.d,al:Math.max(.15,1-age/RADAR_FADE_MS)})}
 
 x.fillStyle='#8fe36a';x.font='bold 11px Arial';x.textAlign='right';x.fillText('HC-SR04 range: 2-'+MX+' cm  |  beam about 15\u00b0',W-14,16);x.textAlign='left';
 x.strokeStyle='rgba(255,90,90,.5)';x.beginPath();x.arc(cx,cy,Math.max(3,R*2/MX),Math.PI,2*Math.PI);x.stroke();
 hits.sort((a,b)=>a.d-b.d);const near=hits.slice(0,6);
 const side=(lo,hi)=>{const v=hits.filter(h=>h.a>=lo&&h.a<=hi).map(h=>h.d);return v.length?Math.min(...v):null},L=side(150,180),Rr=side(0,30);
 let best=null;for(const k in radarPts){const p=radarPts[k];if(now-p.t>RADAR_FADE_MS)continue;const d=p.d===null?MX:p.d;if(!best||d>best.d)best={a:+k,d}}
 if(!$('v9info')){const cv=c.parentNode;cv.insertAdjacentHTML('beforeend','<div id="v9info"><div><div class="v9blk" style="margin:0;border:0"><h4>DETECTED OBJECTS</h4><table class="v9t"><thead><tr><th>#</th><th>Distance</th><th>Angle</th><th>Level</th></tr></thead><tbody id="v9obj"></tbody></table></div></div><div><h4 style="margin:0 0 8px;font-size:12px;letter-spacing:1.5px;color:#7fd8ff">TUNNEL AND PATH</h4><div class="v9k"><span>Left wall</span><b id="v9L">--</b></div><div class="v9k"><span>Right wall</span><b id="v9R">--</b></div><div class="v9k"><span>Gap vs robot width</span><b id="v9G">--</b></div><div class="v9k"><span>Clearest direction</span><b id="v9B">--</b></div></div></div>')}
 const lv=d=>d<=20?['DANGER','v9c']:d<=60?['CLOSE','v9w']:['CLEAR','v9ok'];
 $('v9obj').innerHTML=near.length?near.map((h,i)=>{const l=lv(h.d);return '<tr><td>OBJ '+(i+1)+'</td><td>'+h.d.toFixed(0)+' cm</td><td>'+h.a+'\u00b0</td><td><span class="v9tag '+l[1]+'">'+l[0]+'</span></td></tr>'}).join(''):'<tr><td colspan="4" style="color:#7893b8">No objects in range</td></tr>';
 $('v9L').textContent=L===null?'--':L.toFixed(0)+' cm';$('v9R').textContent=Rr===null?'--':Rr.toFixed(0)+' cm';
 if(L!==null&&Rr!==null){const w=L+Rr,ok=w>V.gap+10;$('v9G').innerHTML=w.toFixed(0)+' cm <span class="v9tag '+(ok?'v9ok':'v9c')+'">'+(ok?'FITS':'TOO NARROW')+'</span>'}else $('v9G').textContent='--';
 $('v9B').textContent=best?best.a+'\u00b0 ('+(best.d>=MX?'over '+MX:best.d.toFixed(0))+' cm)':'--'}
const dr0=window.drawRadar;if(typeof dr0==='function')window.drawRadar=function(){dr0.apply(this,arguments);try{radarX()}catch(e){}};
// ---------- Mission tools ----------
function addMission(){if($('v9m'))return;const s=[...document.querySelectorAll('section.panel')].find(p=>/LINK & SYSTEM/.test(p.textContent));if(!s)return;
 s.insertAdjacentHTML('afterend','<section class="panel" id="v9m" data-v="sens logs"><div class="title"><span>MISSION TOOLS</span></div><div class="v9row"><button class="v9b" id="v9chk">PRE-MISSION CHECK</button><button class="v9b" id="v9bb">DOWNLOAD BLACK BOX (5 MIN)</button><button class="v9b" id="v9rep">MISSION REPORT</button></div><div id="v9res" style="margin-top:10px"></div><div class="v9blk"><h4>LIVE ANALYSIS</h4><div class="v9k"><span>Gas trend</span><b id="v9gt">--</b></div><div class="v9k"><span>Tilt jitter (vibration estimate)</span><b id="v9vb">--</b></div><div class="v9k"><span>Heat index</span><b id="v9hi">--</b></div><div class="v9k"><span>Wheel balance (L vs R RPM)</span><b id="v9wb">--</b></div><div class="v9k"><span>Last data received</span><b id="v9ls">--</b></div></div></section>');
 $('v9chk').onclick=check;$('v9bb').onclick=blackbox;$('v9rep').onclick=report}
function check(){if(!D){$('v9res').innerHTML='<span class="v9tag v9c">NO DATA FROM ROVER</span>';return}
 const t=(n,ok,w)=>'<div class="v9k"><span>'+n+'</span><span class="v9tag '+(ok?'v9ok':w?'v9w':'v9c')+'">'+(ok?'PASS':w?'WARN':'FAIL')+'</span></div>',v1=num(D.V1),v2=num(D.V2);
 $('v9res').innerHTML=t('Temperature / humidity sensor',!!D.DHTOK)+t('Gas sensor',num(D.G)!==null)+t('MPU6500 orientation',!!D.MPUOK)+t('Ultrasonic sensor',!!D.USOK)+t('Wheel encoders',num(D.L)!==null&&num(D.R)!==null,1)+t('Motor battery above alert',v1!==null&&v1>V.v1,v1===null)+t('Board battery above alert',v2!==null&&v2>V.v2,v2===null)+t('Camera ready',!!D.CR)+t('Rover level (pitch/roll under 10\u00b0)',num(D.PITCH)!==null&&Math.abs(D.PITCH)<10&&Math.abs(D.ROLL)<10,1)}
function dl(n,txt){const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([txt],{type:'text/csv'}));a.download=n;a.click()}
function blackbox(){if(!BB.length)return;const k=['T','H','G','PITCH','ROLL','RL','RR','D','SA','V1','V2'];dl('blackbox_'+Date.now()+'.csv','time,'+k.join(',')+'\n'+BB.map(r=>new Date(r.t).toISOString()+','+k.map(x=>r.d[x]).join(',')).join('\n'))}
function report(){const lg=(window.LOGH||[]).slice(-300).map(l=>l.replace(/,/g,';'));const mx=k=>{const v=BB.map(r=>num(r.d[k])).filter(x=>x!==null);return v.length?Math.max(...v):'NO DATA'};
 dl('mission_report_'+Date.now()+'.csv',['Mine Safety Rescue Rover mission report',new Date().toLocaleString(),'Max gas raw,'+mx('G'),'Max temperature C,'+mx('T'),'Max pitch deg,'+mx('PITCH'),'Samples kept,'+BB.length,'','Event log'].concat(lg).join('\n'))}
// ---------- Alerts and live analysis ----------
let lastA=0;function beep(){if(!CFG.sound)return;try{const a=new (window.AudioContext||webkitAudioContext)(),o=a.createOscillator(),g=a.createGain();o.frequency.value=880;g.gain.value=.08;o.connect(g);g.connect(a.destination);o.start();o.stop(a.currentTime+.3)}catch(e){}}
function tick(){addLight();addSet();addMission();tidy();if(!D||Date.now()-DT>4000){if($('v9ls'))$('v9ls').textContent=DT?((Date.now()-DT)/1000).toFixed(0)+' s ago':'no data';return}
 const now=Date.now(),msg=[],v1=num(D.V1),v2=num(D.V2);if(v1!==null&&v1<=V.v1)msg.push('Motor battery low: '+v1.toFixed(2)+' V');if(v2!==null&&v2<=V.v2)msg.push('Board battery low: '+v2.toFixed(2)+' V');
 let bn=$('v9al');if(!bn){const m=$('alerts');if(m){m.insertAdjacentHTML('afterbegin','<div id="v9al" style="display:none;margin:8px 0;padding:10px;border-radius:10px;background:#8d1530;color:#fff;font-weight:800;text-align:center"></div>');bn=$('v9al')}}
 if(bn){bn.style.display=msg.length?'block':'none';bn.textContent=msg.join('  |  ')}
 if(msg.length&&now-lastA>6000){lastA=now;beep();if(typeof log==='function')log(msg.join(' / '),'bad')}
 const g=BB.map(r=>[r.t,num(r.d.G)]).filter(r=>r[1]!==null),gt=$('v9gt');
 if(gt&&g.length>8){const a=g.slice(0,Math.ceil(g.length/2)),b=g.slice(Math.floor(g.length/2)),av=x=>x.reduce((s,y)=>s+y[1],0)/x.length,df=av(b)-av(a);gt.innerHTML='<span class="v9tag '+(df>15?'v9c':df<-15?'v9ok':'v9w')+'">'+(df>15?'RISING':df<-15?'FALLING':'STEADY')+'</span> '+(df>=0?'+':'')+df.toFixed(0)}
 const pr=BB.slice(-40).map(r=>num(r.d.PITCH)).filter(x=>x!==null);if($('v9vb')&&pr.length>5){const m=pr.reduce((a,b)=>a+b,0)/pr.length,sd=Math.sqrt(pr.reduce((a,b)=>a+(b-m)*(b-m),0)/pr.length);$('v9vb').textContent=sd.toFixed(2)+'\u00b0 '+(sd>3?'(rough)':'(smooth)')}
 const T=num(D.T),H=num(D.H);if($('v9hi'))$('v9hi').textContent=T!==null&&H!==null?(T+0.5555*(6.11*Math.exp(5417.753*(1/273.16-1/(273.15+T)))*H/100-10)).toFixed(1)+' \u00b0C':'--';
 const rl=num(D.RL),rr=num(D.RR);if($('v9wb'))$('v9wb').textContent=rl!==null&&rr!==null&&(Math.abs(rl)+Math.abs(rr))>5?'L '+rl+' / R '+rr+(Math.abs(rl-rr)>.25*Math.max(Math.abs(rl),Math.abs(rr))?'  (drift)':'  (balanced)'):'--';
 if($('v9ls'))$('v9ls').textContent=((now-DT)/1000).toFixed(1)+' s ago'}
setInterval(tick,700);
})();
</script>

<script>
(function(){
const $=id=>document.getElementById(id),num=v=>{const n=parseFloat(v);return isFinite(n)?n:null};
let D=null,DT=0;const of=window.fetch;window.fetch=function(u,o){const r=of.apply(this,arguments);if(String(u).indexOf('/data')===0)r.then(x=>x.clone().json()).then(d=>{D=d;DT=Date.now()}).catch(()=>{});return r};
const G=[],api=u=>fetch(u).catch(()=>{});
async function frame(w){try{const r=await fetch((typeof CAMB==='string'?CAMB:'')+'/camera?x='+Date.now(),{cache:'no-store'});const bm=await createImageBitmap(await r.blob());const c=document.createElement('canvas');c.width=w||bm.width;c.height=Math.round(c.width*bm.height/bm.width);c.getContext('2d').drawImage(bm,0,0,c.width,c.height);return c}catch(e){return null}}
async function grab(why){const f=await frame(0);if(!f)return;const t=document.createElement('canvas');t.width=150;t.height=Math.round(150*f.height/f.width);t.getContext('2d').drawImage(f,0,0,t.width,t.height);G.unshift({why,time:new Date().toLocaleTimeString(),full:f.toDataURL('image/jpeg',.85),th:t.toDataURL('image/jpeg',.7)});if(G.length>12)G.pop();draw()}
function draw(){const g=$('v9gal');if(!g)return;g.innerHTML=G.length?G.map((p,i)=>'<a href="'+p.full+'" download="rover_'+i+'.jpg" title="'+p.why+' '+p.time+'" style="display:inline-block;margin:0 8px 8px 0;text-align:center;color:#8fb4e0;font-size:11px"><img src="'+p.th+'" style="display:block;width:120px;border:1px solid #2f8ff0;border-radius:6px">'+p.why+' '+p.time+'</a>').join(''):'<span style="color:#7893b8;font-size:12px">No photos yet. Captured photos and gas-alert snapshots appear here.</span>'}
const sn=window.snapshot;if(typeof sn==='function')window.snapshot=function(){const r=sn.apply(this,arguments);setTimeout(()=>grab('Photo'),300);return r};
function build(){
 const cam=[...document.querySelectorAll('.panel')].find(p=>/LIVE CAMERA/i.test((p.querySelector('.title')||{}).textContent||''));
 if(cam&&!$('v9gal'))cam.insertAdjacentHTML('beforeend','<div class="v9blk"><h4>PHOTO GALLERY (auto snapshot on gas alert)</h4><div id="v9gal"></div></div>'),draw();
 const lb=$('v9light');if(lb&&!$('v9auto'))lb.insertAdjacentHTML('beforeend','<label style="display:block;margin-top:8px;font-size:12px;color:#8fb4e0"><input type="checkbox" id="v9auto"> AUTO FLASH when the camera view is dark</label>');
 const bb=$('brakeBtn');if(bb&&!$('v9gg')){bb.insertAdjacentHTML('afterend','<button class="ctrl" id="v9gg" style="margin-left:8px">GAS GATE: OFF</button>');$('v9gg').onclick=()=>{const on=!(D&&D.GG);api('/safety?gas='+(on?1:0)+'&glim='+(CFG.gasHigh||800));if(D)D.GG=on}}
 const mc=$('mapCanvas');if(mc&&!$('v9exp')){mc.insertAdjacentHTML('afterend','<button class="v9b" id="v9exp" style="margin-top:8px">EXPORT MAP PNG</button>');$('v9exp').onclick=()=>{const a=document.createElement('a');a.href=mc.toDataURL('image/png');a.download='map_'+Date.now()+'.png';a.click()}}}
// stuck-wheel detection: forward / backward held but both wheels not turning
let hold=0;const hs=e=>{const b=e.target.closest&&e.target.closest('[data-hold]');if(b&&/^[FB]$/.test(b.dataset.hold))hold=Date.now()};
document.addEventListener('pointerdown',hs,true);['pointerup','pointercancel'].forEach(t=>document.addEventListener(t,()=>hold=0,true));
addEventListener('keydown',e=>{if(!e.repeat&&/^[ws]$/i.test(e.key))hold=Date.now()});addEventListener('keyup',()=>hold=0);
let lastLog=0,lastGas=0,auto=0,lastLight='';
function tick(){build();if(!D||Date.now()-DT>4000)return;const now=Date.now(),msgs=[];
 const gg=$('v9gg');if(gg){gg.textContent='GAS GATE: '+(D.GG?'ON':'OFF');gg.classList.toggle('on',!!D.GG)}
 const rl=num(D.RL),rr=num(D.RR);if(hold&&now-hold>1800&&rl!==null&&rr!==null&&Math.abs(rl)+Math.abs(rr)<3)msgs.push('WHEEL STUCK: motors are on but the encoders are not turning');
 const g=num(D.G),lim=num(D.GGL)||400;if(g!==null&&g>=lim&&now-lastGas>30000){lastGas=now;grab('Gas alert')}
 const t=num(D.T);if(t!==null&&t>=45)msgs.push('HEAT STOP advice: surroundings '+t.toFixed(0)+' C, stop and retreat');
 const v1=num(D.V1);if(v1!==null&&D.BL&&v1<=D.BL+0.3){const a=$('v9al');if(a&&a.style.display!=='none'&&!a.querySelector('button')){a.insertAdjacentHTML('beforeend',' <button class="v9b" onclick="rtbToggle()">RETURN TO BASE</button>')}}
 if(msgs.length&&now-lastLog>8000){lastLog=now;if(typeof log==='function')log(msgs.join(' | '),'bad')}
 const al=$('alerts');if(al){let b=$('v9al2');if(!b){al.insertAdjacentHTML('afterbegin','<div id="v9al2" style="display:none;margin:8px 0;padding:10px;border-radius:10px;background:#7a5a05;color:#fff3c4;font-weight:800;text-align:center"></div>');b=$('v9al2')}b.style.display=msgs.length?'block':'none';b.textContent=msgs.join('  |  ')}
 const ca=$('v9auto');if(ca&&ca.checked&&now-auto>2500){auto=now;frame(32).then(f=>{if(!f)return;const px=f.getContext('2d').getImageData(0,0,f.width,f.height).data;let s=0;for(let i=0;i<px.length;i+=4)s+=0.299*px[i]+0.587*px[i+1]+0.114*px[i+2];const l=s/(px.length/4),m=l<40?'on':l>90?'off':lastLight;if(m&&m!==lastLight){lastLight=m;api('/light?mode='+m+'&c=ffffff')}})}}
setInterval(tick,800);
})();
</script>
<style>#v10cam{display:flex;flex-direction:column}#v10cam .v10fill{flex:1 1 auto;min-height:300px;display:flex;align-items:center;justify-content:center;background:#000;aspect-ratio:auto!important;height:auto!important}#v10cam .v10fill img{max-width:100%;max-height:100%;width:auto;height:auto;object-fit:contain}</style>
<style id="camfix">.camwrap,#v10cam .v10fill{height:auto!important;min-height:0!important;max-height:75vh!important;aspect-ratio:4/3!important;flex:0 0 auto!important;background:#000!important}.camwrap #stream,#stream,#v10cam .v10fill img{width:100%!important;height:100%!important;max-width:100%!important;min-height:0!important;object-fit:contain!important}</style>
<script>(function(){function fit(){const i=document.getElementById('stream');if(!i)return;const p=i.closest('.panel');if(!p||p.id==='v10cam')return;p.id='v10cam';let w=i.parentElement;while(w&&w.parentElement!==p)w=w.parentElement;if(w)w.classList.add('v10fill')}setInterval(fit,1000)})();</script></body>
</html>
)HTML";

void handleDashboard() {
  server.send_P(200, "text/html", DASHBOARD_HTML);
}
