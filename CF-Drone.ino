// Main program
// Build with Arduino IDE 2.3.x or newer; the old 1.8.19 is not supported!
// The ESP32 board core (esp32 by Espressif Systems) and dependencies (MAVLINK etc.) must be installed

#include "vector.h"
#include "quaternion.h"
#include "util.h"
#include "board_config.h"

// The WiFi and Web RC switches are set per chip by board_config.h:
// to override manually, #undef and re-#define them here
#define WIFI_ENABLED    BOARD_WIFI_ENABLED
#define WEB_RC_ENABLED  BOARD_WEB_RC_ENABLED

float t = NAN; // current step time, in seconds
float dt; // time delta since the previous step, in seconds
float controlRoll, controlPitch, controlYaw, controlThrottle; // pilot input commands, range [-1, 1]
float controlMode = NAN;
Vector gyro; // gyroscope data
Vector acc; // accelerometer data, in m/s/s
Vector rates; // filtered angular rates, in rad/s
Quaternion attitude; // estimated attitude (quaternion)
bool landed; // are we landed and stationary

void setup() {
	Serial.begin(115200); // initialize serial port, baud rate 115200
	disableBrownOut(); // disable ESP32 brownout detection, prevents false resets from the voltage dip when motors start
	print("CHERGLOW CF-Drone Flight Controller\n"); // Brand name (LICENSE Article 2 requires the brand name to be kept in the firmware boot output)
	print("Initialization started!\n");
	setupParameters(); // load parameters from flash (defaults are used if none are stored)
	setupLED(); // initialize status LED
	setupMotors(); // initialize motor outputs (PWM/DShot)
	setLED(true); // turn LED on, indicating initialization in progress
#if WIFI_ENABLED
	setupWiFi(); // initialize WiFi (for Web RC/MAVLink etc.)
#endif
#if WEB_RC_ENABLED
	setupWebRC();  // initialize Web RC
#endif
	setupIMU(); // initialize IMU (gyroscope/accelerometer)
	setupRC(); // initialize RC receiver (SBUS/ELRS etc. protocols)
	setLED(false); // turn LED off, indicating initialization is done
	print("Initialization complete!\n");
	print("================================\n");
}

void loop() {
	readIMU(); // read raw IMU data (gyroscope/accelerometer), apply calibration and axis rotation
	step(); // compute main loop step time t and delta dt, and measure loop frequency
	readRC(); // read RC receiver input
#if WEB_RC_ENABLED
	readWebRC();  // read Web RC input
	processConsoleCommandQueue(); // run web commands in the main loop to avoid blocking the HTTP callback
#endif
	estimate(); // attitude and state estimation (complementary filter fusing IMU data)
	updateBatteryVoltage(); // update battery voltage sampling and low-voltage protection checks
	control(); // flight control core: attitude-loop PID, outputs motor commands
	sendMotors(); // output motor commands to the motors (PWM/DShot)
	handleInput(); // handle serial/Web console input commands
#if WIFI_ENABLED
	processMavlink(); // handle MAVLink communication
#endif
	logData(); // record flight log data
	syncParameters(); // write changed parameters to flash with a delay, avoids frequent erase/write cycles
	updateLED(); // refresh the LED indication for the current flight state
}
