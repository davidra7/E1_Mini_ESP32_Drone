// Attitude estimation from gyro and accelerometer

#include "quaternion.h"
#include "vector.h"
#include "lpf.h"
#include "util.h"

float accWeight = 0.003;

// ============== Level correction P term ==============
float levelWeight = 0;  // Level correction P-term weight (disabled: it backfires when gyro thermal drift cannot be told apart from mechanical asymmetry)
float levelMaxTilt = radians(30); // rad, level correction fades out at this tilt angle (matches TILT_MAX)
// Stick-aware gating threshold
// When the pilot stick deflection (max of roll/pitch, range 0~1) exceeds this threshold,
// the applyLevel correction weight decays linearly to 0, avoiding coupling with the PID integral term that causes drift after stick release.
// Tuning:
//   - Smaller: gating is more sensitive (slight stick input stops correction), weaker hover drift suppression.
//   - Larger: applyLevel interferes longer during stick input, less improvement for issue 3.
//   - Recommended range: 0.2 (sensitive) ~ 0.4 (relaxed), default 0.2 (weight reaches zero at 20% stick travel).
//   - Can be changed online via CLI: p EST_LVL_GATE_THR <value>
float levelGateThreshold = 0.2f; // Stick gating threshold, parameter name: EST_LVL_GATE_THR

// ============== Mahony-style level correction I term ==============
// levelBiasGain: integral gain (I term) from gravity error into the virtual gyro bias.
// The integrated value is subtracted from the gyro reading in applyGyro() and does not modify the attitude quaternion directly,
// so the PID loop does not see the correction, eliminating coupled oscillation with the inner-loop I term.
// Tuning: larger converges faster but may over-integrate; converges to steady state in about 30s.
// Parameter name: EST_LVL_BIAS_GAIN
float levelBiasGain = 0;  // Mahony I-term gain (disabled: it backfires when gyro thermal drift cannot be told apart from mechanical asymmetry)
Vector levelGyroBias(0, 0, 0); // Virtual gyro bias estimated by applyLevel() (rad/s)

extern float controlRoll, controlPitch; // Pilot stick input, defined in CF-Drone.ino
LowPassFilter<Vector> ratesFilter(0.2); // cutoff frequency ~ 40 Hz

void estimate() {
	applyGyro();
	applyAcc();
	applyLevel();
}

void applyGyro() {
	// Mahony-style level correction I term: subtract the virtual bias estimated by the Mahony I term from the gyro reading, then filter and integrate
	// This way the long-term effect of level correction goes through the bias path rather than directly into attitude, so PID does not see it
	rates = ratesFilter.update(gyro - levelGyroBias);

	// apply rates to attitude
	attitude = Quaternion::rotate(attitude, Quaternion::fromRotationVector(rates * dt));
}

void applyAcc() {
	// test should we apply accelerometer gravity correction
	float accNorm = acc.norm();
	landed = !motorsActive() && abs(accNorm - ONE_G) < ONE_G * 0.1f;

	if (!landed) return;

	// calculate accelerometer correction
	Vector up = Quaternion::rotateVector(Vector(0, 0, 1), attitude);
	Vector correction = Vector::rotationVectorBetween(acc, up) * accWeight;

	// apply correction
	attitude = Quaternion::rotate(attitude, Quaternion::fromRotationVector(correction));
}

// Level correction (Mahony style: P term corrects attitude directly, I term integrates into virtual gyro bias)
// Architecture:
//   - P term (levelWeight): applies a small correction to attitude for fast response; magnitude halved to reduce kick disturbance.
//   - I term (levelBiasGain): integrates the gravity reference error into levelGyroBias,
//     which is subtracted from the gyro reading in applyGyro(). The correction path bypasses the PID error input,
//     eliminating the inner-loop I-term coupled oscillation caused by modifying attitude directly.
void applyLevel() {
	if (landed) {
		levelGyroBias = Vector(0, 0, 0); // Reset bias after landing; relearn on next takeoff
		return;
	}

	Vector up = Quaternion::rotateVector(Vector(0, 0, 1), attitude);
	float tilt = acos(constrain(up.z, -1.0f, 1.0f));

	// Skip when nearly level: as tilt→0 the cross-product direction is very sensitive to vibration noise, and random direction would introduce erratic drift
	if (tilt < radians(0.1f)) return;

	// P-term weight: the closer the tilt to levelMaxTilt, the smaller the weight
	float dynamicWeight = levelWeight * constrain(1.0f - tilt / levelMaxTilt, 0.0f, 1.0f);

	// ---- Stick-aware gating ----
	float stickDeflection = max(abs(controlRoll), abs(controlPitch));
	float stickGate = constrain(1.0f - stickDeflection / levelGateThreshold, 0.0f, 1.0f);
	dynamicWeight *= stickGate;
	// ------------------------------------

	// Gravity reference error: rotation vector between body Z axis and world Z axis
	Vector error = Vector::rotationVectorBetween(Vector(0, 0, 1), up);

	// P term: corrects attitude directly (very small magnitude, keeps fast drift suppression)
	attitude = Quaternion::rotate(attitude, Quaternion::fromRotationVector(error * dynamicWeight));

	// I term: integrates into virtual gyro bias (Mahony style)
	// Pause integration while sticks are deflected (stickGate=0) so deliberate maneuvers do not accumulate wrongly
	levelGyroBias += error * (levelBiasGain * stickGate);

	// Clamp: equivalent max compensation 3 deg/s, prevents bias divergence
	float biasNorm = levelGyroBias.norm();
	const float biasLimit = radians(3.0f);
	if (biasNorm > biasLimit) levelGyroBias = levelGyroBias * (biasLimit / biasNorm);
}
