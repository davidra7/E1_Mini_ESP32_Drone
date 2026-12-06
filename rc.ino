// Work with the RC receiver
// Supported protocols: CRSF/ELRS (default), SBUS (compatible)
// Switch via parameter RC_PROTOCOL: 0=SBUS, 1=CRSF(ELRS)

#include "drivers/SBUS.h"
#include "util.h"
#include "board_config.h"

// ---- Protocol config variables (defaults from board macros, overridable via parameters) ----
int rcProtocol = BOARD_RC_PROTOCOL; // 0=SBUS, 1=CRSF(ELRS)
int rcBaud     = BOARD_RC_BAUD;     // Serial baud rate
int rcTxPin    = BOARD_RC_TX_PIN;   // Telemetry return pin, -1 = disabled

// ---- SBUS object (used when rcProtocol==0) ----
SBUS rc(BOARD_RC_SERIAL);

int rcRxPin = BOARD_RC_RX_PIN; // RC RX pin, -1 disables RC, configurable via parameter RC_RX_PIN
uint16_t channels[16]; // raw rc channels
float controlTime; // time of the last controls update
float channelZero[16]; // calibration zero values per-channel "zero" calibration value (minimum/center)
float channelMax[16]; // calibration max values per-channel "max" calibration value

// Channels mapping (using float to store in parameters):
float rollChannel = NAN, pitchChannel = NAN, throttleChannel = NAN, yawChannel = NAN, modeChannel = NAN;

// ============================================================
// CRSF parsing (used only when rcProtocol==1)
// ============================================================
#define CRSF_MAX_FRAME_SIZE 64
static uint8_t crsfBuf[CRSF_MAX_FRAME_SIZE];
static int     crsfBufLen = 0;

// CRC8 lookup table (poly 0xD5), covers TYPE + PAYLOAD
static uint8_t crsf_crc8(const uint8_t *buf, int len) {
	static const uint8_t crc8tab[256] = {
		0x00,0xD5,0x7F,0xAA,0xFE,0x2B,0x81,0x54, 0x29,0xFC,0x56,0x83,0xD7,0x02,0xA8,0x7D,
		0x52,0x87,0x2D,0xF8,0xAC,0x79,0xD3,0x06, 0x7B,0xAE,0x04,0xD1,0x85,0x50,0xFA,0x2F,
		0xA4,0x71,0xDB,0x0E,0x5A,0x8F,0x25,0xF0, 0x8D,0x58,0xF2,0x27,0x73,0xA6,0x0C,0xD9,
		0xF6,0x23,0x89,0x5C,0x08,0xDD,0x77,0xA2, 0xDF,0x0A,0xA0,0x75,0x21,0xF4,0x5E,0x8B,
		0x9D,0x48,0xE2,0x37,0x63,0xB6,0x1C,0xC9, 0xB4,0x61,0xCB,0x1E,0x4A,0x9F,0x35,0xE0,
		0xCF,0x1A,0xB0,0x65,0x31,0xE4,0x4E,0x9B, 0xE6,0x33,0x99,0x4C,0x18,0xCD,0x67,0xB2,
		0x39,0xEC,0x46,0x93,0xC7,0x12,0xB8,0x6D, 0x10,0xC5,0x6F,0xBA,0xEE,0x3B,0x91,0x44,
		0x6B,0xBE,0x14,0xC1,0x95,0x40,0xEA,0x3F, 0x42,0x97,0x3D,0xE8,0xBC,0x69,0xC3,0x16,
		0xEF,0x3A,0x90,0x45,0x11,0xC4,0x6E,0xBB, 0xC6,0x13,0xB9,0x6C,0x38,0xED,0x47,0x92,
		0xBD,0x68,0xC2,0x17,0x43,0x96,0x3C,0xE9, 0x94,0x41,0xEB,0x3E,0x6A,0xBF,0x15,0xC0,
		0x4B,0x9E,0x34,0xE1,0xB5,0x60,0xCA,0x1F, 0x62,0xB7,0x1D,0xC8,0x9C,0x49,0xE3,0x36,
		0x19,0xCC,0x66,0xB3,0xE7,0x32,0x98,0x4D, 0x30,0xE5,0x4F,0x9A,0xCE,0x1B,0xB1,0x64,
		0x72,0xA7,0x0D,0xD8,0x8C,0x59,0xF3,0x26, 0x5B,0x8E,0x24,0xF1,0xA5,0x70,0xDA,0x0F,
		0x20,0xF5,0x5F,0x8A,0xDE,0x0B,0xA1,0x74, 0x09,0xDC,0x76,0xA3,0xF7,0x22,0x88,0x5D,
		0xD6,0x03,0xA9,0x7C,0x28,0xFD,0x57,0x82, 0xFF,0x2A,0x80,0x55,0x01,0xD4,0x7E,0xAB,
		0x84,0x51,0xFB,0x2E,0x7A,0xAF,0x05,0xD0, 0xAD,0x78,0xD2,0x07,0x53,0x86,0x2C,0xF9
	};
	uint8_t crc = 0;
	for (int i = 0; i < len; i++) crc = crc8tab[crc ^ buf[i]];
	return crc;
}

// Parse CRSF frames in the buffer; returns true if channel data was unpacked
static bool parseCRSFBuffer() {
	while (crsfBufLen >= 4) {
		// CRSF frame header address byte: 0xC8=flight controller, 0x00=broadcast, 0xEE=transmitter
		if (crsfBuf[0] != 0xC8 && crsfBuf[0] != 0x00 && crsfBuf[0] != 0xEE) {
			memmove(crsfBuf, crsfBuf + 1, --crsfBufLen);
			continue;
		}
		uint8_t frameLen = crsfBuf[1]; // Byte count of TYPE + PAYLOAD + CRC
		if (frameLen < 2 || frameLen > 62) {
			memmove(crsfBuf, crsfBuf + 1, --crsfBufLen);
			continue;
		}
		int totalLen = 2 + frameLen; // ADDR + LEN + (TYPE+PAYLOAD+CRC)
		if (crsfBufLen < totalLen) break; // Wait for more data

		// CRC check (covers TYPE + PAYLOAD, excludes ADDR/LEN/CRC itself)
		uint8_t calcCrc  = crsf_crc8(&crsfBuf[2], frameLen - 1);
		uint8_t frameCrc = crsfBuf[2 + frameLen - 1];
		if (calcCrc != frameCrc) {
			memmove(crsfBuf, crsfBuf + 1, --crsfBufLen);
			continue;
		}

		// RC Channels Packed frame (type 0x16, payload = 22 bytes, frameLen = 24)
		if (crsfBuf[2] == 0x16 && frameLen == 24) {
			const uint8_t *d = &crsfBuf[3]; // payload start
			channels[ 0] = ((uint16_t)d[ 0]       | (uint16_t)d[ 1] << 8) & 0x7FF;
			channels[ 1] = ((uint16_t)d[ 1] >>  3 | (uint16_t)d[ 2] << 5) & 0x7FF;
			channels[ 2] = ((uint16_t)d[ 2] >>  6 | (uint16_t)d[ 3] << 2 | (uint16_t)d[ 4] << 10) & 0x7FF;
			channels[ 3] = ((uint16_t)d[ 4] >>  1 | (uint16_t)d[ 5] << 7) & 0x7FF;
			channels[ 4] = ((uint16_t)d[ 5] >>  4 | (uint16_t)d[ 6] << 4) & 0x7FF;
			channels[ 5] = ((uint16_t)d[ 6] >>  7 | (uint16_t)d[ 7] << 1 | (uint16_t)d[ 8] <<  9) & 0x7FF;
			channels[ 6] = ((uint16_t)d[ 8] >>  2 | (uint16_t)d[ 9] << 6) & 0x7FF;
			channels[ 7] = ((uint16_t)d[ 9] >>  5 | (uint16_t)d[10] << 3) & 0x7FF;
			channels[ 8] = ((uint16_t)d[11]        | (uint16_t)d[12] << 8) & 0x7FF;
			channels[ 9] = ((uint16_t)d[12] >>  3 | (uint16_t)d[13] << 5) & 0x7FF;
			channels[10] = ((uint16_t)d[13] >>  6 | (uint16_t)d[14] << 2 | (uint16_t)d[15] << 10) & 0x7FF;
			channels[11] = ((uint16_t)d[15] >>  1 | (uint16_t)d[16] << 7) & 0x7FF;
			channels[12] = ((uint16_t)d[16] >>  4 | (uint16_t)d[17] << 4) & 0x7FF;
			channels[13] = ((uint16_t)d[17] >>  7 | (uint16_t)d[18] << 1 | (uint16_t)d[19] <<  9) & 0x7FF;
			channels[14] = ((uint16_t)d[19] >>  2 | (uint16_t)d[20] << 6) & 0x7FF;
			channels[15] = ((uint16_t)d[20] >>  5 | (uint16_t)d[21] << 3) & 0x7FF;
			memmove(crsfBuf, crsfBuf + totalLen, crsfBufLen -= totalLen);
			return true;
		}

		// Other frame types (telemetry/device info etc.): skip
		memmove(crsfBuf, crsfBuf + totalLen, crsfBufLen -= totalLen);
	}
	return false;
}

// If there is no user calibration data in flash, write protocol defaults
static void initDefaultRCCalibration() {
	bool anySet = false;
	for (int i = 0; i < 8; i++) {
		if (channelMax[i] != 0) { anySet = true; break; }
	}
	if (!anySet) {
		// CRSF: 172~1811; SBUS: 0~2047
		uint16_t zeroVal = (rcProtocol == 1) ? 172  : 0;
		uint16_t maxVal  = (rcProtocol == 1) ? 1811 : 2047;
		for (int i = 0; i < 16; i++) channelZero[i] = zeroVal;
		for (int i = 0; i < 16; i++) channelMax[i]  = maxVal;
	}
}

// ============================================================
// Public interface
// ============================================================

void setupRC() {
	if (rcRxPin < 0) return; // Skip RC init if the pin is not configured
	print("Setup RC protocol=%d\n", rcProtocol);
	if (rcProtocol == 1) {
		// CRSF / ELRS: standard level, no inversion, 420000 baud
		BOARD_RC_SERIAL.begin(rcBaud, SERIAL_8N1, rcRxPin, rcTxPin);
	} else {
		// SBUS: 100000 baud, inverted signal (handled inside the SBUS library)
		rc.begin(rcRxPin);
	}
	initDefaultRCCalibration();
}

bool readRC() {
	if (rcRxPin < 0) return false; // RC not enabled

	if (rcProtocol == 1) {
		// CRSF path: read serial data into the buffer and try to parse complete frames
		while (BOARD_RC_SERIAL.available() &&
		       crsfBufLen < (int)sizeof(crsfBuf)) {
			crsfBuf[crsfBufLen++] = BOARD_RC_SERIAL.read();
		}
		if (parseCRSFBuffer()) {
			normalizeRC();
			controlTime = t;
			return true;
		}
		return false;
	} else {
		// SBUS path (original logic, unchanged)
		if (rc.read()) {
			SBUSData data = rc.data();
			for (int i = 0; i < 16; i++) channels[i] = data.ch[i];
			normalizeRC();
			controlTime = t;
			return true;
		}
		return false;
	}
}

void normalizeRC() {
	float controls[16];
	for (int i = 0; i < 16; i++) {
		controls[i] = mapf(channels[i], channelZero[i], channelMax[i], 0, 1);
	}
	// Update control values
	controlRoll = rollChannel >= 0 ? controls[(int)rollChannel] : NAN;
	controlPitch = pitchChannel >= 0 ? controls[(int)pitchChannel] : NAN;
	controlYaw = yawChannel >= 0 ? controls[(int)yawChannel] : NAN;
	controlThrottle = throttleChannel >= 0 ? controls[(int)throttleChannel] : NAN;
	controlMode = modeChannel >= 0 ? controls[(int)modeChannel] : NAN;
}

void calibrateRC() {
	uint16_t zero[16];
	uint16_t center[16];
	uint16_t max[16];
	print("1/8 RC calibration: center all sticks and set all switches to their default positions; calibration starts in 8 seconds\n");
	pause(8);
	calibrateRCChannel(NULL, zero, zero, "2/8 Baseline: left stick down, right stick centered [hold 8 s]\n...     ...\n...     .o.\n.o.     ...\n");
	calibrateRCChannel(NULL, center, center, "3/8 Baseline: left stick centered, right stick centered [hold 3 s]\n...     ...\n.o.     .o.\n...     ...\n");
	calibrateRCChannel(&throttleChannel, zero, max, "4/8 Throttle channel: left stick pushed fully up (max throttle), right stick centered [hold 3 s]\n.o.     ...\n...     .o.\n...     ...\n");
	calibrateRCChannel(&yawChannel, center, max, "5/8 Yaw channel: left stick pushed fully right (yaw right), right stick centered [hold 3 s]\n...     ...\n..o     .o.\n...     ...\n");
	calibrateRCChannel(&pitchChannel, zero, max, "6/8 Pitch channel: left stick fully down, right stick fully up (pitch forward) [hold 3 s]\n...     .o.\n...     ...\n.o.     ...\n");
	calibrateRCChannel(&rollChannel, zero, max, "7/8 Roll channel: left stick fully down, right stick fully right (roll right) [hold 3 s]\n...     ...\n...     ..o\n.o.     ...\n");
	calibrateRCChannel(&modeChannel, zero, max, "8/8 Mode channel: set the mode switch to its highest position (e.g. manual mode) [hold 3 s]\n");
	printRCCalibration();
}

// Step 1: initial position. Action:
// ✓ Center all sticks
// ✓ Set all switches to default positions (usually locked/middle)
// ✓ Hold still for 3 seconds
// Step 2: basic stick movement. Action:
// ✓ Left stick: down
// ✓ Right stick: centered
// ✓ Hold for 3 seconds
// Step 3: sticks centered. Action:
// ✓ Left stick: centered
// ✓ Right stick: centered  
// ✓ Hold for 3 seconds
// Step 4: throttle channel detection. Action:
// ✓ Left stick: fully up (max throttle)
// ✓ Right stick: centered
// ✓ Hold for 3 seconds
// → Throttle channel detected automatically
// Step 5: yaw channel detection. Action:
// ✓ Left stick: fully right (yaw right)
// ✓ Right stick: centered
// ✓ Hold for 3 seconds
// → Yaw channel detected automatically
// Step 6: pitch channel detection. Action:
// ✓ Left stick: fully down
// ✓ Right stick: fully up (pitch forward)
// ✓ Hold for 3 seconds
// → Pitch channel detected automatically
// Step 7: roll channel detection. Action:
// ✓ Left stick: fully down
// ✓ Right stick: fully right (roll right)
// ✓ Hold for 3 seconds
// → Roll channel detected automatically
// Step 8: mode channel detection. Action:
// ✓ First return the arm switch to the locked position (safety note, not part of calibration)
// ✓ Then set the mode switch to its highest position (e.g. manual mode)
// ✓ Hold for 3 seconds
// → Mode channel detected automatically

void calibrateRCChannel(float *channel, uint16_t in[16], uint16_t out[16], const char *str) {
	print("%s", str);
	pause(8);
	for (int i = 0; i < 30; i++) readRC(); // try update 30 times max
	memcpy(out, channels, sizeof(channels));

	if (channel == NULL) {
		print("  -> Current baseline recorded\n"); // Baseline data only (centering steps), no channel detection needed
		return;
	}

	// Find channel that changed the most between in and out
	int ch = -1, diff = 0;
	for (int i = 0; i < 16; i++) {
		if (abs(out[i] - in[i]) > diff) {
			ch = i;
			diff = abs(out[i] - in[i]);
		}
	}
	if (ch >= 0 && diff > 10) { // difference threshold is 10
		*channel = ch;
		channelZero[ch] = in[ch];
		channelMax[ch] = out[ch];
		print("  -> Detected: channel %d (change %d, zero=%u max=%u)\n", ch, diff, in[ch], out[ch]);
	} else {
		*channel = NAN;
		print("  -> Detection failed! Max change was only %d (must be > 10). Make sure you moved the sticks/switches as instructed and the RC signal is OK (use the rc command to check values change when moving the sticks)\n", diff);
	}
}

void printRCCalibration() {
	print("Control   Ch     Zero   Max\n");
	print("Roll      %-7g%-7g%-7g\n", rollChannel, rollChannel >= 0 ? channelZero[(int)rollChannel] : NAN, rollChannel >= 0 ? channelMax[(int)rollChannel] : NAN);
	print("Pitch     %-7g%-7g%-7g\n", pitchChannel, pitchChannel >= 0 ? channelZero[(int)pitchChannel] : NAN, pitchChannel >= 0 ? channelMax[(int)pitchChannel] : NAN);
	print("Yaw       %-7g%-7g%-7g\n", yawChannel, yawChannel >= 0 ? channelZero[(int)yawChannel] : NAN, yawChannel >= 0 ? channelMax[(int)yawChannel] : NAN);
	print("Throttle  %-7g%-7g%-7g\n", throttleChannel, throttleChannel >= 0 ? channelZero[(int)throttleChannel] : NAN, throttleChannel >= 0 ? channelMax[(int)throttleChannel] : NAN);
	print("Mode      %-7g%-7g%-7g\n", modeChannel, modeChannel >= 0 ? channelZero[(int)modeChannel] : NAN, modeChannel >= 0 ? channelMax[(int)modeChannel] : NAN);
}
