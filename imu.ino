// Work with the IMU sensor

#include <SPI.h>
#include "drivers/MPU9250.h"
#include "vector.h"
#include "lpf.h"
#include "util.h"
#include "board_config.h"

MPU9250 imu(SPI, BOARD_SPI_CS);

bool imuOK = false; // Whether IMU init succeeded; if false, arming is forbidden and readIMU() skips waiting

// IMU mounting orientation (Euler angles, rad). Default (0, 0, -PI/2) matches this PCB's mounting:
// Chip face up, X silkscreen → drone right, Y silkscreen → drone front → conversion Vector(data.y, -data.x, data.z)
// For other mounting orientations, change this value and run `preset` to reset parameter storage.
Vector imuRotation(0, 0, -PI / 2);

Vector accBias;
Vector accScale(1, 1, 1);
Vector gyroBias;
LowPassFilter<Vector> gyroBiasFilter(0.001); // Gyro bias low-pass estimation filter

void setupIMU() {
	print("Setup IMU\n");
	SPI.begin(BOARD_SPI_SCK, BOARD_SPI_MISO, BOARD_SPI_MOSI, BOARD_SPI_CS);
	if (!imu.begin()) {
		print("⚠ IMU initialization failed! Check the IMU hardware connection!\n");
		return; // Do not call configureIMU() or start the timer interrupt; imuOK stays false
	}
	imuOK = true;
	configureIMU();
}

void configureIMU() {
	imu.setAccelRange(imu.ACCEL_RANGE_4G);
	imu.setGyroRange(imu.GYRO_RANGE_2000DPS);
	imu.setDLPF(imu.DLPF_MAX);
	imu.setRate(imu.RATE_1KHZ_APPROX);
	imu.setupInterrupt();
}

void readIMU() {
	if (!imuOK) return; // Skip on IMU fault; gyro/acc stay zero and the main loop keeps running
	imu.waitForData();
	imu.getGyro(gyro.x, gyro.y, gyro.z);
	imu.getAccel(acc.x, acc.y, acc.z);
	calibrateGyroOnce();
	// apply scale and bias
	acc = (acc - accBias) / accScale;
	gyro = gyro - gyroBias;
	// rotate to body frame using imuRotation Euler angles
	// Rotation quaternion cache: imuRotation is a runtime constant (changes only on parameter update),
	// with the cache each frame needs only 3 float comparisons, eliminating the previous 6 sinf/cosf calls per frame.
	// The first readIMU() call after a parameter update rebuilds the cache automatically, with only 1 frame (~1 ms) delay.
	static Quaternion _imuRotQuat;
	static float _cachedRotX = NAN, _cachedRotY = NAN, _cachedRotZ = NAN;
	if (imuRotation.x != _cachedRotX || imuRotation.y != _cachedRotY || imuRotation.z != _cachedRotZ) {
		_imuRotQuat = Quaternion::fromEuler(imuRotation).inversed();
		_cachedRotX = imuRotation.x;
		_cachedRotY = imuRotation.y;
		_cachedRotZ = imuRotation.z;
	}
	acc  = Quaternion::rotateVector(acc,  _imuRotQuat);
	gyro = Quaternion::rotateVector(gyro, _imuRotQuat);
}

void calibrateGyroOnce() {
	static Delay landedDelay(2);
	if (!landedDelay.update(landed)) return; // calibrate only if definitely stationary

	gyroBias = gyroBiasFilter.update(gyro);
}

void calibrateAccel() {
	print("Calibrating gyro and accelerometer\n");
	imu.setAccelRange(imu.ACCEL_RANGE_2G); // the most sensitive mode

	print("1/6 Level: nose forward (normal flight direction), bottom down on a flat surface, fully level with no tilt. Hold still; calibration starts in 8 seconds;\n");
	pause(8);
	calibrateAccelOnce();
	print("Level calibration done. Please continue.\n");
	pause(1);
	print("2/6 Nose up: nose forward, point the nose at the sky with the tail down on the support surface, perpendicular to the ground. Hold still; calibration starts in 8 seconds;\n");
	pause(8);
	calibrateAccelOnce();
	print("Nose-up calibration done. Please continue.\n");
	pause(1);
	print("3/6 Nose down: nose forward, point the nose at the ground on the support surface with the tail up, perpendicular to the ground. Hold still; calibration starts in 8 seconds;\n");
	pause(8);
	calibrateAccelOnce();
	print("Nose-down calibration done. Please continue.\n");
	pause(1);
	print("4/6 Right side down: nose forward, put the drone's right side down on the support surface with the left arms up, perpendicular to the ground. Hold still; calibration starts in 8 seconds;\n");
	pause(8);
	calibrateAccelOnce();
	print("Right-side-down calibration done. Please continue.\n");
	pause(1);
	print("5/6 Left side down: nose forward, put the drone's left side down on the support surface with the right arms up, perpendicular to the ground. Hold still; calibration starts in 8 seconds;\n");
	pause(8);
	calibrateAccelOnce();
	print("Left-side-down calibration done. Please continue.\n");
	pause(1);
	print("6/6 Upside down: nose forward, flip the drone fully over, top down and bottom up, level and inverted. Hold still; calibration starts in 8 seconds;\n");
	pause(8);
	calibrateAccelOnce();

	printIMUCalibration();
	print("✓ All calibration done! Set the drone upright and run the ps command to check the result.\n");
	configureIMU();
}

void calibrateAccelOnce() {
	const int samples = 1000;
	static Vector accMax(-INFINITY, -INFINITY, -INFINITY);
	static Vector accMin(INFINITY, INFINITY, INFINITY);

	// Compute the average of the accelerometer readings
	acc = Vector(0, 0, 0);
	for (int i = 0; i < samples; i++) {
		imu.waitForData();
		Vector sample;
		imu.getAccel(sample.x, sample.y, sample.z);
		acc = acc + sample;

	#ifdef CONFIG_IDF_TARGET_ESP32C3
		// Yield 1ms every 10 frames to keep the WiFi task from starving (and losing Beacons) on single-core ESP32-C3 during continuous sampling
		if (i % 10 == 0) delay(1);
	#endif
	
	}
	acc = acc / samples;

	// Update the maximum and minimum values
	if (acc.x > accMax.x) accMax.x = acc.x;
	if (acc.y > accMax.y) accMax.y = acc.y;
	if (acc.z > accMax.z) accMax.z = acc.z;
	if (acc.x < accMin.x) accMin.x = acc.x;
	if (acc.y < accMin.y) accMin.y = acc.y;
	if (acc.z < accMin.z) accMin.z = acc.z;
	// Compute scale and bias
	accScale = (accMax - accMin) / 2 / ONE_G;
	accBias = (accMax + accMin) / 2;
}

void printIMUCalibration() {
	print("gyro bias: %f %f %f\n", gyroBias.x, gyroBias.y, gyroBias.z);
	print("accel bias: %f %f %f\n", accBias.x, accBias.y, accBias.z);
	print("accel scale: %f %f %f\n", accScale.x, accScale.y, accScale.z);
}

void printIMUInfo() {
	imu.status() ? print("status: ERROR %d\n", imu.status()) : print("status: OK\n");
	print("model: %s\n", imu.getModel());
	print("who am I: 0x%02X\n", imu.whoAmI());
	print("rate: %.0f\n", loopRate);
	print("gyro: %f %f %f\n", gyro.x, gyro.y, gyro.z);
	print("acc: %f %f %f\n", acc.x, acc.y, acc.z);
	imu.waitForData();
	Vector rawGyro, rawAcc;
	imu.getGyro(rawGyro.x, rawGyro.y, rawGyro.z);
	imu.getAccel(rawAcc.x, rawAcc.y, rawAcc.z);
	print("raw gyro: %f %f %f\n", rawGyro.x, rawGyro.y, rawGyro.z);
	print("raw acc: %f %f %f\n", rawAcc.x, rawAcc.y, rawAcc.z);
}
