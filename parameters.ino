// Parameters storage in flash memory

#include <Preferences.h>
#include <nvs_flash.h> // nvs_flash_init()/nvs_flash_erase(): used to erase and rebuild NVS when Preferences.begin() fails
#include "util.h"

extern float channelZero[16];
extern float channelMax[16];
extern float rollChannel, pitchChannel, throttleChannel, yawChannel, modeChannel;
extern int wifiMode, udpLocalPort, udpRemotePort;
extern int motorPins[4];
extern int pwmFrequency, pwmResolution, pwmStop, pwmMin, pwmMax;
extern float motThrMin;
extern float motThrMax;
extern int mavlinkSysId;
extern Rate telemetrySlow, telemetryFast;
extern float rcLossTimeout, descendTime;
extern int flightModes[3];
extern Vector accBias, accScale;
extern Vector imuRotation;
extern LowPassFilter<Vector> gyroBiasFilter;
extern int rcRxPin;
extern int rcProtocol;   // RC protocol: 0=SBUS, 1=CRSF(ELRS)
extern int rcTxPin;      // telemetry return TX pin, -1=disabled
extern int rcBaud;       // serial baud rate
extern float trimRoll, trimPitch;         // software trim parameters, defined in control.ino
extern float levelGateThreshold;         // stick gating threshold, defined in estimate.ino
extern float levelBiasGain;              // Mahony I-term gain, defined in estimate.ino
extern Vector levelGyroBias;             // Mahony virtual gyro bias, defined in estimate.ino

Preferences storage;

struct Parameter {
	const char *name; // max length is 15 (Preferences key limit)
	bool integer;
	union { float *f; int *i; };
	float cache; // what's stored in flash
	void (*callback)(); // called after parameter change
	Parameter(const char *name, float *variable, void (*callback)() = nullptr) : name(name), integer(false), f(variable), cache(0), callback(callback) {};
	Parameter(const char *name, int *variable, void (*callback)() = nullptr) : name(name), integer(true), i(variable), cache(0), callback(callback) {};
	float getValue() const { return integer ? *i : *f; }
	void setValue(const float value) { if (integer) *i = (int)value; else *f = value; }
};

Parameter parameters[] = {
	// ===== Control (inner rate-loop PID) =====
	// The rate loop directly controls the body rotation rate; it is the innermost control loop.
	// P: proportional gain; higher is faster, too high oscillates;
	// I: integral gain; removes steady-state error (e.g. motor differences), too high causes windup;
	// D: derivative gain; damps overshoot, too high amplifies high-frequency noise;
	// WU (windup): integral clamp magnitude, prevents the I term from growing too large.
	{"CTL_R_RATE_P",  &rollRatePID.p},      // roll rate P gain (rad/s -> torque)
	{"CTL_R_RATE_I",  &rollRatePID.i},      // roll rate I gain
	{"CTL_R_RATE_D",  &rollRatePID.d},      // roll rate D gain
	{"CTL_R_RATE_WU", &rollRatePID.windup}, // roll rate integral limit (±windup)
	{"CTL_P_RATE_P",  &pitchRatePID.p},     // pitch rate P gain
	{"CTL_P_RATE_I",  &pitchRatePID.i},     // pitch rate I gain
	{"CTL_P_RATE_D",  &pitchRatePID.d},     // pitch rate D gain
	{"CTL_P_RATE_WU", &pitchRatePID.windup},// pitch rate integral limit
	{"CTL_Y_RATE_P",  &yawRatePID.p},       // yaw rate P gain (yaw inertia is small, usually needs a larger value)
	{"CTL_Y_RATE_I",  &yawRatePID.i},       // yaw rate I gain
	{"CTL_Y_RATE_D",  &yawRatePID.d},       // yaw rate D gain

	// ===== Control (outer angle-loop PID) =====
	// The angle loop converts the target attitude error into a rate command for the inner loop.
	// The I term automatically compensates a constant hover offset caused by physical asymmetry; WU must also be set for it to take effect.
	{"CTL_R_P",  &rollPID.p},      // roll angle P gain (angle error rad -> rate command rad/s)
	{"CTL_R_I",  &rollPID.i},      // roll angle I gain, compensates constant offset from physical asymmetry (default 0.5)
	{"CTL_R_D",  &rollPID.d},      // roll angle D gain (usually 0)
	{"CTL_R_WU", &rollPID.windup}, // roll angle integral limit (rad/s), must be set when I is non-zero to prevent divergence
	{"CTL_P_P",  &pitchPID.p},     // pitch angle P gain
	{"CTL_P_I",  &pitchPID.i},     // pitch angle I gain (default 0.5)
	{"CTL_P_D",  &pitchPID.d},     // pitch angle D gain (usually 0)
	{"CTL_P_WU", &pitchPID.windup},// pitch angle integral limit (rad/s)
	{"CTL_Y_P",  &yawPID.p},       // yaw angle P gain

	// ===== Control (limits) =====
	{"CTL_P_RATE_MAX", &maxRate.y}, // max pitch rate (rad/s), stick commands beyond it are clipped
	{"CTL_R_RATE_MAX", &maxRate.x}, // max roll rate (rad/s)
	{"CTL_Y_RATE_MAX", &maxRate.z}, // max yaw rate (rad/s)
	{"CTL_TILT_MAX",   &tiltMax},   // max tilt angle in stabilized mode (rad), the outer angle loop is clamped beyond it

	// ===== Control (software trim) =====
	// Compensates hover drift caused by CG offset or uneven motor thrust, no physical adjustment needed.
	{"CTL_TRIM_ROLL",  &trimRoll},  // roll trim angle (rad), positive rolls right, suggested step 0.005 rad
	{"CTL_TRIM_PITCH", &trimPitch}, // pitch trim angle (rad), positive pitches back, suggested step 0.005 rad

	// ===== Control (flight modes) =====
	// The RC mode channel (RC_MODE) maps the three switch positions to flight mode enum values:
	// 0=RAW (passthrough), 1=ACRO, 2=STAB (self-leveling), 3=ALTHOLD (barometer altitude hold), 4=AUTO
	{"CTL_FLT_MODE_0", &flightModes[0]}, // flight mode for mode channel position 0
	{"CTL_FLT_MODE_1", &flightModes[1]}, // flight mode for mode channel position 1
	{"CTL_FLT_MODE_2", &flightModes[2]}, // flight mode for mode channel position 2

	// ===== IMU (mounting rotation compensation) =====
	// If the IMU mounting orientation differs from the body frame, set the rotation angles (rad) here for software compensation.
	{"IMU_ROT_ROLL",  &imuRotation.x}, // IMU mounting angle about body X axis (roll axis) (rad)
	{"IMU_ROT_PITCH", &imuRotation.y}, // IMU mounting angle about body Y axis (pitch axis) (rad)
	{"IMU_ROT_YAW",   &imuRotation.z}, // IMU mounting angle about body Z axis (yaw axis) (rad)

	// ===== IMU (gyro bias filter) =====
	// The static gyro bias is estimated at power-up by a low-pass filter (exponential moving average).
	// Smaller alpha filters harder (slower convergence); larger converges faster but is more sensitive to vibration noise.
	{"IMU_GYRO_BIAS_A", &gyroBiasFilter.alpha}, // gyro bias low-pass filter coefficient alpha (0~1)

	// ===== IMU (accelerometer calibration) =====
	// After factory assembly or reinstallation, run a six-sided accelerometer calibration; results are stored in the parameters below.
	// Formula: acc_corrected = (acc_raw - bias) * scale
	{"IMU_ACC_BIAS_X", &accBias.x},  // accelerometer X-axis bias (m/s²)
	{"IMU_ACC_BIAS_Y", &accBias.y},  // accelerometer Y-axis bias (m/s²)
	{"IMU_ACC_BIAS_Z", &accBias.z},  // accelerometer Z-axis bias (m/s²)
	{"IMU_ACC_SCALE_X", &accScale.x}, // accelerometer X-axis gain correction factor (unitless, ideal is 1.0)
	{"IMU_ACC_SCALE_Y", &accScale.y}, // accelerometer Y-axis gain correction factor
	{"IMU_ACC_SCALE_Z", &accScale.z}, // accelerometer Z-axis gain correction factor

	// ===== Attitude estimation =====
	// Complementary filter: gyro integration provides the high-frequency dynamics, the accelerometer provides low-frequency gravity correction.
	{"EST_ACC_WEIGHT",   &accWeight},          // accelerometer weight in attitude correction (0~1), larger corrects harder but is more vibration-sensitive
	{"EST_RATES_LPF_A",  &ratesFilter.alpha},  // rate low-pass filter coefficient alpha (0~1), smaller means lower cutoff (about 40Hz@0.2)
	{"EST_LVL_GATE_THR", &levelGateThreshold}, // stick gating threshold (0~1); when stick deflection exceeds this ratio the applyLevel weight fades to zero, preventing drift after releasing the stick
	{"EST_LVL_BIAS_GAIN",&levelBiasGain},      // Mahony I-term gain: rate at which gravity error is integrated into the virtual gyro bias, larger converges faster (about 30s@0.00002)

	// ===== Motors (pin configuration) =====
	// After a change, setupMotors() is called immediately to re-initialize the LEDC channels, no reboot needed.
	{"MOT_PIN_FL", &motorPins[MOTOR_FRONT_LEFT],  setupMotors}, // front-left motor GPIO pin
	{"MOT_PIN_FR", &motorPins[MOTOR_FRONT_RIGHT], setupMotors}, // front-right motor GPIO pin
	{"MOT_PIN_RL", &motorPins[MOTOR_REAR_LEFT],   setupMotors}, // rear-left motor GPIO pin
	{"MOT_PIN_RR", &motorPins[MOTOR_REAR_RIGHT],  setupMotors}, // rear-right motor GPIO pin

	// ===== Motors (PWM configuration) =====
	// Direct MOSFET drive mode: pwmMax=-1, pwmStop/pwmMin=0, pure duty-cycle control.
	// ESC mode: pwmMax is the pulse-width upper limit (μs), pwmMin the lower limit, pwmFrequency drops to 400Hz.
	{"MOT_PWM_FREQ", &pwmFrequency, setupMotors}, // PWM frequency (Hz), 25000 recommended for direct MOSFET drive, 400 for ESC
	{"MOT_PWM_RES",  &pwmResolution, setupMotors},// PWM resolution (bits), sets the LEDC counter max to 2^n-1, 10 bit is common
	{"MOT_PWM_STOP", &pwmStop},                   // PWM value when motors are stopped; 0 in pure duty mode, idle pulse width (μs) in ESC mode
	{"MOT_PWM_MIN",  &pwmMin},                    // minimum motor PWM value; 0 in pure duty mode, minimum pulse width (μs) in ESC mode
	{"MOT_PWM_MAX",  &pwmMax},                    // maximum motor PWM value; -1=pure duty mode (MOSFET), positive integer=ESC pulse-width upper limit (μs)

	// ===== Motors (thrust mapping) =====
	// Linearly maps the normalized throttle (0~1) to the motor thrust output range, leaving headroom for attitude correction.
	{"MOT_THR_MIN", &motThrMin}, // thrust lower limit (0~1), motor output at lowest stick position, >=0.05 recommended to avoid stall
	{"MOT_THR_MAX", &motThrMax}, // thrust upper limit (0~1), motor output at highest stick position, <=0.9 recommended to keep attitude-correction headroom

	// ===== RC (channel calibration) =====
	// Raw RC signals are calibrated into normalized values (-1~1 or 0~1).
	// channelZero[n]: raw stick center value; channelMax[n]: raw stick max travel value.
	// Calibration formula: normalized = (raw - zero) / max
	{"RC_ZERO_0", &channelZero[0]}, // channel 0 center (for calibration)
	{"RC_ZERO_1", &channelZero[1]}, // channel 1 center
	{"RC_ZERO_2", &channelZero[2]}, // channel 2 center
	{"RC_ZERO_3", &channelZero[3]}, // channel 3 center
	{"RC_ZERO_4", &channelZero[4]}, // channel 4 center
	{"RC_ZERO_5", &channelZero[5]}, // channel 5 center
	{"RC_ZERO_6", &channelZero[6]}, // channel 6 center
	{"RC_ZERO_7", &channelZero[7]}, // channel 7 center
	{"RC_MAX_0",  &channelMax[0]},  // channel 0 travel range (for calibration)
	{"RC_MAX_1",  &channelMax[1]},  // channel 1 travel range
	{"RC_MAX_2",  &channelMax[2]},  // channel 2 travel range
	{"RC_MAX_3",  &channelMax[3]},  // channel 3 travel range
	{"RC_MAX_4",  &channelMax[4]},  // channel 4 travel range
	{"RC_MAX_5",  &channelMax[5]},  // channel 5 travel range
	{"RC_MAX_6",  &channelMax[6]},  // channel 6 travel range
	{"RC_MAX_7",  &channelMax[7]},  // channel 7 travel range

	// ===== RC (channel function mapping) =====
	// Selects the physical channel number (0-based integer) used by each function axis.
	{"RC_ROLL",     &rollChannel},     // roll channel number
	{"RC_PITCH",    &pitchChannel},    // pitch channel number
	{"RC_THROTTLE", &throttleChannel}, // throttle channel number
	{"RC_YAW",      &yawChannel},      // yaw channel number
	{"RC_MODE",     &modeChannel},     // flight mode switch channel number (3-position switch)

	// ===== RC (serial hardware configuration) =====
	// All four parameters are bound to the setupRC callback: a change re-initializes the RC serial port immediately, no reboot needed.
	{"RC_RX_PIN",   &rcRxPin,    setupRC}, // RC receiver data input GPIO pin (UART RX)
	{"RC_PROTOCOL", &rcProtocol, setupRC}, // RC protocol: 0=SBUS (inverted), 1=CRSF/ELRS (normal logic, 420000 baud)
	{"RC_TX_PIN",   &rcTxPin,    setupRC}, // telemetry return GPIO pin (UART TX); -1=return disabled
	{"RC_BAUD",     &rcBaud,     setupRC}, // RC serial baud rate (bps); SBUS=100000, CRSF=420000

	// ===== WiFi =====
	{"WIFI_MODE",     &wifiMode},      // WiFi mode: 0=off, 1=AP (create own hotspot), 2=STA (connect to existing hotspot)
	{"WIFI_LOC_PORT", &udpLocalPort},  // local UDP listen port (ground station sends to this port)
	{"WIFI_REM_PORT", &udpRemotePort}, // remote UDP target port (flight controller sends to this port)

	// ===== MAVLink telemetry =====
	{"MAV_SYS_ID",    &mavlinkSysId},       // MAVLink system ID (1~254), must be unique when running multiple vehicles
	{"MAV_RATE_SLOW", &telemetrySlow.rate}, // slow telemetry rate (Hz), for low-frequency data such as heartbeat and battery
	{"MAV_RATE_FAST", &telemetryFast.rate}, // fast telemetry rate (Hz), for high-frequency data such as attitude and rates

	// ===== Failsafe =====
	{"SF_RC_LOSS_TIME",  &rcLossTimeout}, // RC signal loss timeout (s), auto-descend mode is entered after it expires
	{"SF_DESCEND_TIME",  &descendTime},   // time (s) for auto-descent to bring throttle to zero, smaller descends faster
};

void setupParameters() {
	print("Setup parameters\n");
	if (!storage.begin("flix", false)) {
		// If nvs_flash_init() fails inside Preferences.begin(), it returns false directly (common after partition table changes, NVS data version mismatch, or NVS corruption from abnormal power loss).
		// The standard ESP-IDF remedy is to erase the partition and retry; otherwise it fails silently forever (no parameter can be persisted).
		print("[NVS] Preferences.begin failed, trying to erase NVS partition and re-initialize...\n");
		nvs_flash_erase();
		esp_err_t err = nvs_flash_init();
		print("[NVS] nvs_flash_init retry result: err=%d\n", err);
		if (!storage.begin("flix", false)) {
			print("[NVS] Second init still failed, parameters cannot be persisted, check partition table/hardware!\n");
		} else {
			print("[NVS] Erase and rebuild succeeded, parameters restart from code defaults (old data lost, redo ca/cr etc. calibration)\n");
		}
	}
	// Read parameters from storage
	for (auto &parameter : parameters) {
		if (!storage.isKey(parameter.name)) {
			storage.putFloat(parameter.name, parameter.getValue()); // store default value
		}
		float stored = storage.getFloat(parameter.name, parameter.getValue());
		// If an integer parameter reads as NaN (flash corruption), fall back to the code default and rewrite it
		if (parameter.integer && !isfinite(stored)) {
			stored = (float)parameter.getValue();
			storage.putFloat(parameter.name, stored);
		}
		parameter.setValue(stored);
		parameter.cache = parameter.getValue();
	}
}

int parametersCount() {
	return sizeof(parameters) / sizeof(parameters[0]);
}

const char *getParameterName(int index) {
	if (index < 0 || index >= parametersCount()) return "";
	return parameters[index].name;
}

float getParameter(int index) {
	if (index < 0 || index >= parametersCount()) return NAN;
	return parameters[index].getValue();
}

float getParameter(const char *name) {
	for (auto &parameter : parameters) {
		if (strcasecmp(parameter.name, name) == 0) {
			return parameter.getValue();
		}
	}
	return NAN;
}

bool setParameter(const char *name, const float value) {
	for (auto &parameter : parameters) {
		if (strcasecmp(parameter.name, name) == 0) {
			if (parameter.integer && !isfinite(value)) return false; // can't set integer to NaN or Inf
			parameter.setValue(value);
			if (parameter.callback) parameter.callback();
			return true;
		}
	}
	return false;
}

void syncParameters() {
	static Rate rate(1);
	if (!rate) return; // sync once per second
	if (motorsActive()) return; // don't use flash while flying, it may cause a delay

	for (auto &parameter : parameters) {
		if (parameter.getValue() == parameter.cache) continue;
		if (isnan(parameter.getValue()) && isnan(parameter.cache)) continue; // handle NAN != NAN
		size_t written = storage.putFloat(parameter.name, parameter.getValue());
		if (written != sizeof(float)) continue; // on write failure the cache is not updated, the old value is kept and the next 1Hz cycle retries automatically
		parameter.cache = parameter.getValue();
	}
}

void printParameters() {
	for (auto &parameter : parameters) {
		print("%s = %g\n", parameter.name, parameter.getValue());
	}
}

void resetParameters() {
	storage.clear();
	ESP.restart();
}
