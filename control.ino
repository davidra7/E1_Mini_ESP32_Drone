// Flight control

#include "vector.h"
#include "quaternion.h"
#include "pid.h"
#include "lpf.h"
#include "util.h"

#if WEB_RC_ENABLED
#include "control.h"
#endif

// Parameters tuned for a micro quadcopter with a 118mm wheelbase
// ============== Angular rate loop (inner loop) parameters ==============
#define PITCHRATE_P 0.06 // larger P increases response speed
#define PITCHRATE_I 0.1 // moderate I compensates motor differences
#define PITCHRATE_D 0.001 // small D damps oscillation
#define PITCHRATE_I_LIM 0.3 // limit integral accumulation
#define ROLLRATE_P PITCHRATE_P // roll and pitch use the same parameters
#define ROLLRATE_I PITCHRATE_I 
#define ROLLRATE_D PITCHRATE_D
#define ROLLRATE_I_LIM PITCHRATE_I_LIM
#define YAWRATE_P 0.3 // yaw needs a higher P (lower inertia)
#define YAWRATE_I 0.01 // moderate I compensation
#define YAWRATE_D 0.01 // small D
#define YAWRATE_I_LIM 0.3
// ============== Angle loop (outer loop) parameters ==============
#define ROLL_P 6 // higher P for fast response
#define ROLL_I 0 // outer-loop I term
#define ROLL_D 0 // angle loop usually needs no D term
#define ROLL_I_LIM radians(5.0f) // outer-loop roll integral limit (rad/s), ~5°/s, prevents integral windup at low throttle / on mode switch
#define PITCH_P ROLL_P // roll and pitch are the same
#define PITCH_I ROLL_I
#define PITCH_D ROLL_D
#define PITCH_I_LIM ROLL_I_LIM
#define YAW_P 3 // yaw responds a bit slower

// ============== Limits ==============
#define PITCHRATE_MAX radians(360) // high rate limit (1000°/s)
#define ROLLRATE_MAX radians(360)
#define YAWRATE_MAX radians(300) // yaw rate slightly lower
#define TILT_MAX radians(30) // max tilt angle 30°
#define ALTHOLD_HOVER_THRUST 0.5f   // altitude-hold base hover thrust (stub, replace once barometer is implemented)
#define ARM_THROTTLE_LIMIT   0.05f  // arming throttle limit (normalized 0~1), 5%; arming is refused above this
#define RATES_D_LPF_ALPHA 0.2 // cutoff frequency ~ 40 Hz

float motThrMin = 0.10f;  // minimum thrust (output at lowest stick position), adjustable via parameter MOT_THR_MIN
float motThrMax = 0.9f;   // maximum thrust (output at highest stick position), adjustable via parameter MOT_THR_MAX; 10% headroom kept for attitude correction

const int RAW = 0, ACRO = 1, STAB = 2, ALTHOLD = 3, AUTO = 4; // flight modes
int mode = STAB;
bool armed = false;
int flightModes[] = {STAB, STAB, STAB}; // flight modes for the three RC mode-switch positions, configurable via parameters CTL_FLT_MODE_0/1/2

#if WEB_RC_ENABLED
extern uint16_t webRCButtons;
#endif

PID rollRatePID(ROLLRATE_P, ROLLRATE_I, ROLLRATE_D, ROLLRATE_I_LIM, RATES_D_LPF_ALPHA);
PID pitchRatePID(PITCHRATE_P, PITCHRATE_I, PITCHRATE_D, PITCHRATE_I_LIM, RATES_D_LPF_ALPHA);
PID yawRatePID(YAWRATE_P, YAWRATE_I, YAWRATE_D);
PID rollPID(ROLL_P, ROLL_I, ROLL_D, ROLL_I_LIM);
PID pitchPID(PITCH_P, PITCH_I, PITCH_D, PITCH_I_LIM);
PID yawPID(YAW_P, 0, 0);
Vector maxRate(ROLLRATE_MAX, PITCHRATE_MAX, YAWRATE_MAX);
float tiltMax = TILT_MAX;

Quaternion attitudeTarget;
Vector ratesTarget;
Vector ratesExtra; // feedforward rates
Vector torqueTarget;
float thrustTarget;

// ============== Software trim parameters ==============
// Compensates fixed-direction drift caused by mechanical asymmetry (CG offset, motor/prop thrust differences, IMU mounting skew, etc.).
// Unit: radians (rad).
//
// How to adjust (serial / Web console, no reflashing needed):
//   Command format: p <param name> <value>
//   Suggested step 0.005 rad (~0.3°) each time; converge gradually until the aircraft does not drift with sticks released.
//   Parameters are stored to Flash automatically and persist across power cycles.
//
// Drift direction vs. parameter (observe with sticks released):
//   Drifts left → p CTL_TRIM_ROLL  +0.01  (positive: command right tilt for a rightward force to cancel the left drift)
//   Drifts right → p CTL_TRIM_ROLL  -0.01  (negative: command left tilt for a leftward force to cancel the right drift)
//   Drifts forward → p CTL_TRIM_PITCH -0.01  (negative: command nose up for a backward force to cancel the forward drift)
//   Drifts backward → p CTL_TRIM_PITCH +0.01  (positive: command nose down for a forward force to cancel the backward drift)
//
// Note: trim may shift slightly after battery level or payload changes; re-tune occasionally.
float trimRoll  = 0.0f; // roll trim angle (rad), parameter: CTL_TRIM_ROLL
float trimPitch = 0.0f; // pitch trim angle (rad), parameter: CTL_TRIM_PITCH

extern const int MOTOR_REAR_LEFT, MOTOR_REAR_RIGHT, MOTOR_FRONT_RIGHT, MOTOR_FRONT_LEFT;
extern float motors[4];
extern float controlRoll, controlPitch, controlThrottle, controlYaw, controlMode;
extern float batteryVoltage;  // battery.ino

void control() {
	interpretControls();
#if WEB_RC_ENABLED
	interpretWebRC();
#endif
	failsafe();
	controlAttitude();
	controlRates();
	controlTorque();
}

void interpretControls() {
	// Apply the RC mode switch only when its position changes. Applying it every loop
	// would overwrite AUTO set by descend() with the last (stale) switch position after
	// RC loss, so the failsafe descent would never progress. NaN (no mode channel,
	// Web RC / MAVLink input) leaves the mode unchanged.
	static int lastModeSwitch = -1;
	int modeSwitch = controlMode < 0.25 ? 0 : controlMode <= 0.75 ? 1 : controlMode > 0.75 ? 2 : -1;
	if (modeSwitch >= 0 && modeSwitch != lastModeSwitch) mode = flightModes[modeSwitch];
	lastModeSwitch = modeSwitch;

	if (mode == AUTO) return; // pilot is not effective in AUTO mode

#if WEB_RC_ENABLED
	if (!isUsingWebRC()) { // SBUS gesture arming only applies when WebRC is not active
#endif
	extern bool imuOK;
	static bool armWarnNotified = false;  // anti-spam: low battery / IMU fault arming-disabled notice
	if (controlThrottle < 0.05 && controlYaw > 0.95) { // arm gesture
		if (!imuOK) {
			// IMU fault: arming disabled
			if (!armWarnNotified) {
				print("IMU fault, arming disabled!\n");
#if WEB_RC_ENABLED
				setWebRCWarn("IMU fault, arming disabled");
#endif
				armWarnNotified = true;
			}
		} else if (batteryVoltage > VBAT_ABSENT_THRESHOLD && batteryVoltage < VBAT_WARN_THRESHOLD) {
			// L1 and below: arming disabled, notify on state change
			if (!armWarnNotified) {
				print("Low battery (%.2fV), arming disabled\n", batteryVoltage);
#if WEB_RC_ENABLED
				char warnBuf[64];
				snprintf(warnBuf, sizeof(warnBuf), "Low battery(%.2fV) arming disabled", batteryVoltage);
				setWebRCWarn(warnBuf);
#endif
				armWarnNotified = true;
			}
		} else {
			armed = true;
			armWarnNotified = false; // reset after successful arming
		}
	}
	if (controlThrottle < 0.05 && controlYaw < -0.95) armed = false; // disarm gesture
#if WEB_RC_ENABLED
	}
#endif

	if (abs(controlYaw) < 0.1) controlYaw = 0; // yaw dead zone

	if (controlThrottle < 0.05f) {
		thrustTarget = 0.0f;   // bottom deadzone → idle, PID not running
	} else {
		thrustTarget = mapf(controlThrottle, 0.05f, 1.0f, motThrMin, motThrMax);
	}

	if (mode == STAB) {
		float yawTarget = attitudeTarget.getYaw();
		if (!armed || invalid(yawTarget) || controlYaw != 0) yawTarget = attitude.getYaw(); // reset yaw target
		// trimRoll/trimPitch are added to the stick command to compensate fixed drift from mechanical asymmetry
		// See the comment at the variable declaration for tuning, or use CLI: set CTL_TRIM_ROLL / CTL_TRIM_PITCH
		attitudeTarget = Quaternion::fromEuler(Vector(controlRoll * tiltMax + trimRoll, controlPitch * tiltMax + trimPitch, yawTarget));
		ratesExtra = Vector(0, 0, -controlYaw * maxRate.z); // positive yaw stick means clockwise rotation in FLU
	}

	if (mode == ACRO) {
		attitudeTarget.invalidate(); // skip attitude control
		ratesTarget.x = controlRoll * maxRate.x;
		ratesTarget.y = controlPitch * maxRate.y;
		ratesTarget.z = -controlYaw * maxRate.z; // positive yaw stick means clockwise rotation in FLU
	}

	if (mode == RAW) { // direct torque control
		attitudeTarget.invalidate(); // skip attitude control
		ratesTarget.invalidate(); // skip rate control
		torqueTarget = Vector(controlRoll, controlPitch, -controlYaw) * 0.1;
	}
}

void controlAttitude() {
	if (!armed || attitudeTarget.invalid() || thrustTarget < motThrMin) return; // skip attitude control

	const Vector up(0, 0, 1);
	Vector upActual = Quaternion::rotateVector(up, attitude);
	Vector upTarget = Quaternion::rotateVector(up, attitudeTarget);

	Vector error = Vector::rotationVectorBetween(upTarget, upActual);

	ratesTarget.x = rollPID.update(error.x) + ratesExtra.x;
	ratesTarget.y = pitchPID.update(error.y) + ratesExtra.y;

	float yawError = wrapAngle(attitudeTarget.getYaw() - attitude.getYaw());
	ratesTarget.z = yawPID.update(yawError) + ratesExtra.z;
}


void controlRates() {
	if (!armed || ratesTarget.invalid() || thrustTarget < motThrMin) return; // skip rates control

	Vector error = ratesTarget - rates;

	// Calculate desired torque, where 0 - no torque, 1 - maximum possible torque
	torqueTarget.x = rollRatePID.update(error.x);
	torqueTarget.y = pitchRatePID.update(error.y);
	torqueTarget.z = yawRatePID.update(error.z);
}

void controlTorque() {
	if (!torqueTarget.valid()) return; // skip torque control

	if (!armed) {
		memset(motors, 0, sizeof(motors)); // stop motors if disarmed
		return;
	}

	if (thrustTarget < motThrMin) {
		for (int i = 0; i < 4; i++) motors[i] = motThrMin; // idle thrust
		return;
	}

	motors[MOTOR_FRONT_LEFT] = thrustTarget + torqueTarget.x - torqueTarget.y + torqueTarget.z;
	motors[MOTOR_FRONT_RIGHT] = thrustTarget - torqueTarget.x - torqueTarget.y - torqueTarget.z;
	motors[MOTOR_REAR_LEFT] = thrustTarget + torqueTarget.x + torqueTarget.y - torqueTarget.z;
	motors[MOTOR_REAR_RIGHT] = thrustTarget - torqueTarget.x + torqueTarget.y + torqueTarget.z;

	desaturate(motors[MOTOR_FRONT_LEFT], motors[MOTOR_FRONT_RIGHT], motors[MOTOR_REAR_LEFT], motors[MOTOR_REAR_RIGHT]);

	motors[0] = constrain(motors[0], 0, 1);
	motors[1] = constrain(motors[1], 0, 1);
	motors[2] = constrain(motors[2], 0, 1);
	motors[3] = constrain(motors[3], 0, 1);
}

void desaturate(float& a, float& b, float& c, float& d) {
	// avg ≈ thrustTarget(torque components sum to zero); keep avg unchanged and scale down the torque deviation proportionally
	float avg = (a + b + c + d) * 0.25f;
	float maxVal = max(max(a, b), max(c, d));
	float minVal = min(min(a, b), min(c, d));

	float scale = 1.0f;
	if (maxVal > 1.0f && maxVal > avg) {
		scale = min(scale, (1.0f - avg) / (maxVal - avg));
	}
	if (minVal < 0.0f && avg > minVal) {
		scale = min(scale, avg / (avg - minVal));
	}

	if (scale < 1.0f) {
		a = avg + (a - avg) * scale;
		b = avg + (b - avg) * scale;
		c = avg + (c - avg) * scale;
		d = avg + (d - avg) * scale;
	}
}

const char* getModeName() {
	switch (mode) {
		case RAW:     return "RAW";
		case ACRO:    return "ACRO";
		case STAB:    return "STAB";
		case ALTHOLD: return "ALTHOLD";
		case AUTO:    return "AUTO";
		default:      return "UNKNOWN";
	}
}

#if WEB_RC_ENABLED
// Web remote button handling (ARM/DISARM and mode switching only)
void interpretWebRC() {
	if (!isUsingWebRC()) return;

	// Handle arm/disarm buttons (rising-edge detection, avoids retriggering every control cycle)
	static uint16_t lastWebRCButtons = 0;
	uint16_t risingEdge = webRCButtons & ~lastWebRCButtons;
	lastWebRCButtons = webRCButtons;

	// Log arm/disarm state changes
	static bool lastArmedState = false;
	if (armed != lastArmedState) {
		print(armed ? "Web RC: armed\n" : "Web RC: disarmed\n");
		lastArmedState = armed;
	}

	// Button 0: arm (rising edge)
	if (risingEdge & 0x0001) {
		extern bool imuOK;
		extern char webRCWarnMsg[];
		if (!imuOK) {
			setWebRCWarn("IMU fault, arming disabled");
		} else if (batteryVoltage > VBAT_ABSENT_THRESHOLD && batteryVoltage < VBAT_WARN_THRESHOLD) {
			// Low battery: arming disabled (consistent with SBUS path interpretControls())
			char warnBuf[64];
			snprintf(warnBuf, sizeof(warnBuf), "Low battery(%.2fV) arming disabled", batteryVoltage);
			setWebRCWarn(warnBuf);
		} else if (controlThrottle > ARM_THROTTLE_LIMIT) {
			setWebRCWarn("Throttle too high, cannot arm");
		} else {
			armed = true;
			webRCWarnMsg[0] = '\0'; // arm succeeded, clear any leftover warning
		}
	}

	// Button 1: disarm (rising edge)
	if (risingEdge & 0x0002) {
		armed = false;
	}

	// Button 2: e-stop (rising edge)
	if (risingEdge & 0x0004) {
		armed = false;
		thrustTarget = 0.0f;
	}

	// Button 6: STAB mode (rising edge)
	if (risingEdge & 0x0040) {
		mode = STAB;
	}

	// Button 7: ACRO mode (rising edge)
	if (risingEdge & 0x0080) {
		mode = ACRO;
	}

	// Button 8: ALTHOLD mode (rising edge) - not implemented yet; falls back to STAB to avoid stalling the front-end mode cycle
	if (risingEdge & 0x0100) {
		mode = STAB;
		setWebRCWarn("AltHold unsupported, switched to Stabilize");
	}

	// Mode switch log
	static int lastMode = STAB;
	if (mode != lastMode) {
		print("Web RC: mode switched to %s\n", getModeName());
		lastMode = mode;
	}
}
#endif
