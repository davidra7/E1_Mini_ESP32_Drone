// Failsafe protection
// Fail-safe functions

bool isInverted = false;  // whether the airframe is currently inverted (Z-axis cos < INVERTED_COS_THRESHOLD)

float rcLossTimeout = 1;        // RC loss timeout (s), configurable via parameter SF_RC_LOSS_TIME
float descendTime = 10;         // time to descend to stop (s), configurable via parameter SF_DESCEND_TIME
#define WEB_RC_LOSS_TIMEOUT_MS 8000UL  // Web remote link-loss threshold (ms); must exceed the 2000ms heartbeat interval

// Inverted protection parameters
#define INVERTED_COS_THRESHOLD -0.7f   // cos(134°), tilt beyond 134° counts as inverted (leaves margin for gyro drift)
#define INVERTED_TIMEOUT        1.5f   // inverted for more than 1.5s triggers stop

extern float controlTime;
extern float controlRoll, controlPitch, controlThrottle, controlYaw;

#if WEB_RC_ENABLED
// Web RC variable declarations
extern bool webRCEnabled;
extern bool useWebRC;
extern unsigned long webRCLastUpdate;
bool isUsingWebRC();
#endif

extern bool armed;
extern int mode;
extern float dt;
extern float thrustTarget;
extern float t;
extern float batteryVoltage;  // battery.ino
extern Quaternion attitudeTarget;
extern Quaternion attitude;
extern Vector ratesExtra;      // control.ino
extern PID rollRatePID, pitchRatePID, yawRatePID;  // control.ino
extern PID rollPID, pitchPID, yawPID;              // control.ino
extern float motThrMin;        // control.ino

void failsafe() {
	rcLossFailsafe();
#if WEB_RC_ENABLED
	webRCLossFailsafe();
#endif
	autoFailsafe();
	invertedFailsafe();
	batteryFailsafe();
}

// RC loss failsafe
void rcLossFailsafe() {
	if (controlTime == 0) return; // no RC at all
	if (!armed) return;
#if WEB_RC_ENABLED
	if (isUsingWebRC()) return; // WebRC handles its own timeout separately (webRCLossFailsafe)
#endif
	if (t - controlTime > rcLossTimeout) {
		descend();
	}
}

// Smooth descend on RC lost
void descend() {
	if (mode != AUTO) {
		// First entry: hold current yaw (only force the body level), zero rate feedforward, reset PID integrals
		float currentYaw = attitude.getYaw();
		attitudeTarget = Quaternion::fromEuler(Vector(0, 0, currentYaw));
		ratesExtra = Vector(0, 0, 0);
		rollRatePID.reset();
		pitchRatePID.reset();
		yawRatePID.reset();
		rollPID.reset();
		pitchPID.reset();
		yawPID.reset();
		// Clamp thrust to hover thrust so a high-throttle trigger does not prolong the landing
		if (thrustTarget > ALTHOLD_HOVER_THRUST) thrustTarget = ALTHOLD_HOVER_THRUST;
		mode = AUTO;
	}
	// Follow actual yaw every frame so the yaw PID does not re-accumulate error during landing
	float currentYaw = attitude.getYaw();
	attitudeTarget = Quaternion::fromEuler(Vector(0, 0, currentYaw));

	thrustTarget -= dt / descendTime;
	if (thrustTarget < 0) {
		thrustTarget = 0;
		armed = false;
	}
}

// Allow pilot to interrupt automatic flight
void autoFailsafe() {
	static float roll, pitch, yaw, throttle;
	
	// control* already unifies SBUS/MAVLink/WebRC input, so check it directly
	if (roll != controlRoll || pitch != controlPitch || yaw != controlYaw || abs(throttle - controlThrottle) > 0.05) {
		if (mode == AUTO) mode = STAB;
	}
	
	roll = controlRoll;
	pitch = controlPitch;
	yaw = controlYaw;
	throttle = controlThrottle;
}

#if WEB_RC_ENABLED
// Web remote loss protection
void webRCLossFailsafe() {
	if (!webRCEnabled || !useWebRC) return;
	if (!armed) return;

	// Compare in milliseconds directly to avoid up to 1s error from integer division
	if (millis() - webRCLastUpdate > WEB_RC_LOSS_TIMEOUT_MS) {
		print("Web RC link lost, starting descent\n");
		descend();
		webRCEnabled = false;
		useWebRC = false;
	}
}
#endif

// Inverted protection: stop if the angle between body Z and world Z exceeds 120° for 1.5s
void invertedFailsafe() {
	if (!armed) {
		isInverted = false;
		return;
	}

	// Take the Z component of the body Z axis in the world frame: ≈+1 upright, ≈-1 inverted
	Vector worldUp = Quaternion::rotateVector(Vector(0, 0, 1), attitude);

	static float invertedStartTime = 0;
	if (worldUp.z < INVERTED_COS_THRESHOLD) {
		isInverted = true;
		if (invertedStartTime == 0) invertedStartTime = t;
		if (t - invertedStartTime > INVERTED_TIMEOUT) {
			armed = false;
			thrustTarget = 0.0f;
			invertedStartTime = 0;
			print("Inverted protection: stopping\n");
		}
	} else {
		isInverted = false;
		invertedStartTime = 0;
	}
}

// Battery voltage protection
// L1 (3.4V): arming disabled when disarmed (handled in control.ino), auto-disarm at idle
// L2 (2.8V): in flight, only a fast LED flash warning
// L3 (2.6V): auto-land in flight (reuses descend(), speed set by SF_DESCEND_TIME)
void batteryFailsafe() {
	static bool l3Latched = false;
	static float lowSince = 0.0f;
	static float l3LastNotify = 0.0f;

	if (batteryVoltage < VBAT_ABSENT_THRESHOLD) return; // no battery connected, ignore
	if (!armed) {
		l3Latched = false;
		lowSince = 0.0f;
		l3LastNotify = 0.0f;
		return;
	}

	// Keep descending after L3 triggers until disarmed, to avoid flapping near the threshold
	if (l3Latched) {
		if (t - l3LastNotify >= 2.0f) {
			print("Battery critical (%.2fV), continuing descent, thrust %.0f%%\n",
			      batteryVoltage, thrustTarget * 100.0f);
#if WEB_RC_ENABLED
			char warnBuf[64];
			snprintf(warnBuf, sizeof(warnBuf),
			         "Battery critical(%.2fV) descending, thrust %.0f%%",
			         batteryVoltage, thrustTarget * 100.0f);
			setWebRCWarn(warnBuf);
#endif
			l3LastNotify = t;
		}
		descend();
		return;
	}

	bool flying = thrustTarget >= BATTERY_FLYING_THRUST_MIN;

	bool actionCondition = false;
	bool criticalAction = false;

	// In flight: only L3 triggers drastic action; L2 stays LED-warning only
	if (flying) {
		if (batteryVoltage < VBAT_CRITICAL_THRESHOLD) {
			actionCondition = true;
			criticalAction = true;
		}
	} else {
		// Armed at idle: L1 triggers auto-disarm
		if (batteryVoltage < VBAT_WARN_THRESHOLD) {
			actionCondition = true;
		}
	}

	if (!actionCondition) {
		lowSince = 0.0f;
		return;
	}

	if (lowSince == 0.0f) lowSince = t;
	if (t - lowSince < BATTERY_ACTION_DEBOUNCE_TIME) return;

	lowSince = 0.0f;
	if (criticalAction) {
		l3Latched = true;
		l3LastNotify = 0.0f;
		print("Battery critical (%.2fV), starting auto-descent\n", batteryVoltage);
#if WEB_RC_ENABLED
		char warnBuf[64];
		snprintf(warnBuf, sizeof(warnBuf),
		         "Battery critical(%.2fV) auto-descent",
		         batteryVoltage);
		setWebRCWarn(warnBuf);
#endif
		descend();
		return;
	}

	armed = false;
	thrustTarget = 0.0f;
	print("Low battery (%.2fV), auto-disarmed\n", batteryVoltage);
#if WEB_RC_ENABLED
	char warnBuf[64];
	snprintf(warnBuf, sizeof(warnBuf), "Low battery(%.2fV) auto-disarmed", batteryVoltage);
	setWebRCWarn(warnBuf);
#endif
}
