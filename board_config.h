#pragma once

// Board-level hardware configuration
// Conditional compilation selects ESP32, ESP32-C3 or ESP32-S3 automatically, no manual edits needed

#ifdef CONFIG_IDF_TARGET_ESP32C3
// ---------------------- ESP32C3 ------------------------- 

// ---- Motor pins (array order: RL, RR, FR, FL, matches the constants in motors.ino) ----
// GPIO0/1/3/10 have no internal pull-up and no strapping function (C3 strapping pins are only GPIO2/8/9)
#define BOARD_MOTOR_PINS   {3, 10, 0, 1}    // RL=GPIO3, RR=GPIO10, FR=GPIO0, FL=GPIO1

// ---- Battery ADC ----
// GPIO2 is a strapping pin (weak internal pull-up), but in ADC input mode the pull-up does not affect accuracy
// Strapping is sampled at boot, so the pin is a normal input when analogRead() is called
#define BOARD_VBAT_ADC_PIN 2               // ADC1_CH2 (GPIO2)

// ---- RC serial (CRSF/ELRS by default; SBUS selectable via parameter RC_PROTOCOL=0) ----
// GPIO9 is the CRSF RX, standard logic level, no inverter needed
#define BOARD_RC_SERIAL    Serial1
#define BOARD_RC_RX_PIN    9
#define BOARD_RC_TX_PIN    -1          // reserved for telemetry return, -1=not enabled yet
#define BOARD_RC_PROTOCOL  1           // 0=SBUS, 1=CRSF(ELRS)
#define BOARD_RC_BAUD      420000      // CRSF standard baud rate, default 420000; SBUS is 100000

// ---- IMU SPI (documented / Arduino pins_arduino.h default pins) ----
// Identical to the SPI defaults of the Arduino ESP32-C3 core, so SPI.begin() can be called without arguments
#define BOARD_SPI_SCK      4               // documented SCK  = GPIO4
#define BOARD_SPI_MISO     5               // documented MISO = GPIO5
#define BOARD_SPI_MOSI     6               // documented MOSI = GPIO6
#define BOARD_SPI_CS       7               // documented SS   = GPIO7

// ---- I2C (ESP32-C3 default I2C pins) ----
#define BOARD_I2C_SDA          (-1)        // GPIO8 (shared with the LED, do not enable the LED together with the expansion board)
#define BOARD_I2C_SCL          (-1)        // GPIO9

// ---- LED: GPIO8, blue status LED, active low ----
#define BOARD_LED_ENABLED  1
#define BOARD_LED_PIN      8
#define BOARD_LED_INVERTED 1               // lit when LOW

// ---- Performance and resource configuration (C3 lightweight) ----
#define BOARD_VBAT_ADC_SAMPLES       8    // ADC sample count, reduced to shorten ADC blocking time, ESP32/S3 default 16
#define BOARD_LOG_DURATION           4    // 4 s log buffer, saves about 22 KB RAM, ESP32/S3 default 8 s
#define BOARD_CONSOLE_LINES          20   // console line count, saves about 7 KB RAM, ESP32/S3 default 50
#define BOARD_CONSOLE_LINE_LEN       160  // characters per line, ESP32/S3 default 240
#define BOARD_MAVLINK_TELEM_FAST_HZ  5    // MAVLink fast telemetry rate reduced to lower WiFi load, ESP32/S3 default 10 Hz
#define BOARD_WIFI_ENABLED           0    // C3 is single-core: WiFi shares the CPU with the flight controller, disabling it frees all resources for flight control
#define BOARD_WEB_RC_ENABLED         0    // Web RC depends on WiFi, disabled together with BOARD_WIFI_ENABLED

// ---- Expansion board sensors ----
#undef  EXPANSION_BOARD_ENABLED
#define EXPANSION_BOARD_ENABLED      0    // pin conflict on C3 hardware, expansion board forcibly disabled
#define BOARD_VL53_XSHUT_PIN   (-1)        // VL53L1X XSHUT, tentatively GPIO10
#define BOARD_PMW_CS_PIN       (-1)        // PMW3901 CS, not assigned on C3 yet, -1 disables it

#elif defined(CONFIG_IDF_TARGET_ESP32S3)
// ---------------------- ESP32S3 -------------------------

// ---- Motor pins: GPIO4-7, away from the FSPI area (GPIO10-13), no strapping constraints ----
#define BOARD_MOTOR_PINS   {4, 5, 6, 7}    // RL=GPIO4, RR=GPIO5, FR=GPIO6, FL=GPIO7

// ---- Battery ADC: GPIO1 (ADC1_CH0, S3 ADC1 covers GPIO1-10) ----
#define BOARD_VBAT_ADC_PIN 1

// ---- RC serial (CRSF/ELRS by default): GPIO8, no conflict with FSPI/UART0 ----
#define BOARD_RC_SERIAL    Serial2
#define BOARD_RC_RX_PIN    8
#define BOARD_RC_TX_PIN    -1
#define BOARD_RC_PROTOCOL  1
#define BOARD_RC_BAUD      420000

// ---- IMU SPI: ESP32-S3 FSPI default pins ----
// SCK=12 (default), MISO=13 (default), MOSI=11 (default), CS=10 (default SS)
#define BOARD_SPI_SCK      12
#define BOARD_SPI_MISO     13
#define BOARD_SPI_MOSI     11
#define BOARD_SPI_CS       10

// ---- I2C (ESP32-S3 default I2C pins) ----
#define BOARD_I2C_SDA          35          // GPIO35
#define BOARD_I2C_SCL          36          // GPIO36

// ---- LED: the new PCB has a regular LED on GPIO2, driven the same way as on ESP32 ----
#define BOARD_LED_ENABLED  1
#define BOARD_LED_PIN      2
#define BOARD_LED_INVERTED 0

// ---- Performance and resource configuration (S3 standard) ----
#define BOARD_VBAT_ADC_SAMPLES       16 // ADC sample count
#define BOARD_LOG_DURATION           8  // log buffer duration (s)
#define BOARD_CONSOLE_LINES          50  // console line count
#define BOARD_CONSOLE_LINE_LEN       240  // characters per line
#define BOARD_MAVLINK_TELEM_FAST_HZ  10  // MAVLink fast telemetry rate
#define BOARD_WIFI_ENABLED           1
#define BOARD_WEB_RC_ENABLED         1

// ---- Expansion board sensors ----
#define EXPANSION_BOARD_ENABLED      1 // 1 = enable expansion board sensor probing (BMP388/VL53L1X/QMC5883L/PMW3901); 0 = skip probing, all capability flags stay false, basic flight is unaffected
#define BOARD_VL53_XSHUT_PIN   37      // VL53L1X XSHUT, tentatively GPIO37
#define BOARD_PMW_CS_PIN       38      // PMW3901 CS, tentatively GPIO38

#else  // ---- Default ESP32 configuration ----
// ---------------------- Default ESP32 -------------------------

#define BOARD_MOTOR_PINS   {12, 13, 15, 14}  // motor pins RL=GPIO12, RR=GPIO13, FR=GPIO15, FL=GPIO14

#define BOARD_VBAT_ADC_PIN 36              // battery voltage ADC pin (GPIO36, input only)

#define BOARD_RC_SERIAL    Serial2         // RC serial (CRSF/ELRS by default)
#define BOARD_RC_RX_PIN    4               // RC RX pin (GPIO4)
#define BOARD_RC_TX_PIN    -1              // reserved for telemetry return, -1=not enabled yet
#define BOARD_RC_PROTOCOL  1               // 0=SBUS, 1=CRSF(ELRS)
#define BOARD_RC_BAUD      420000          // CRSF standard baud rate, default 420000; SBUS is 100000

#define BOARD_SPI_SCK      18              // SPI clock (GPIO18)
#define BOARD_SPI_MISO     19              // SPI MISO (GPIO19)
#define BOARD_SPI_MOSI     23              // SPI MOSI (GPIO23)
#define BOARD_SPI_CS       5               // SPI chip select (GPIO5)

#define BOARD_I2C_SDA      21              // GPIO21 (ESP32 default I2C SDA)
#define BOARD_I2C_SCL      22              // GPIO22 (ESP32 default I2C SCL)

#define BOARD_LED_ENABLED  1               // onboard LED enabled
#define BOARD_LED_PIN      2               // LED pin (GPIO2)
#define BOARD_LED_INVERTED 0               // lit when HIGH

// ---- Performance and resource configuration (ESP32 standard) ----
#define BOARD_VBAT_ADC_SAMPLES       16 // ADC sample count
#define BOARD_LOG_DURATION           8  // log buffer duration (s)
#define BOARD_CONSOLE_LINES          50  // console line count
#define BOARD_CONSOLE_LINE_LEN       240  // characters per line
#define BOARD_MAVLINK_TELEM_FAST_HZ  10  // MAVLink fast telemetry rate
#define BOARD_WIFI_ENABLED           1  // WiFi switch
#define BOARD_WEB_RC_ENABLED         1  // Web RC switch

// ---- Expansion board sensors ----
#define EXPANSION_BOARD_ENABLED      1 // 1 = enable expansion board sensor probing (BMP388/VL53L1X/QMC5883L/PMW3901); 0 = skip probing, all capability flags stay false, basic flight is unaffected
#define BOARD_VL53_XSHUT_PIN   32          // VL53L1X XSHUT (GPIO32)
#define BOARD_PMW_CS_PIN       33          // PMW3901 SPI CS (GPIO33)

#endif

// ---- Fallback configuration (everything on by default for unknown chips) ----

// ---- Expansion board master switch ----
//   1 = enable expansion board sensor probing (BMP388/VL53L1X/QMC5883L/PMW3901)
//   0 = skip probing, all capability flags stay false, basic flight is unaffected
#if !defined(EXPANSION_BOARD_ENABLED)
#define EXPANSION_BOARD_ENABLED 1  // fallback: enabled by default for unknown chips
#endif

// ---- WiFi / Web RC switch fallback (on by default for unknown chips) ----
#if !defined(BOARD_WIFI_ENABLED)
#define BOARD_WIFI_ENABLED   1
#endif
#if !defined(BOARD_WEB_RC_ENABLED)
#define BOARD_WEB_RC_ENABLED 1
#endif
