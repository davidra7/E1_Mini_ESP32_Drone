// Battery voltage monitoring

#include "board_config.h"

#define VBAT_ADC_PIN       BOARD_VBAT_ADC_PIN     // battery voltage sampling pin
#define VBAT_ADC_SAMPLES   BOARD_VBAT_ADC_SAMPLES  // ADC sample count: C3=8 (less blocking) / ESP32&S3=16 (lower noise)
#define VBAT_DIVIDER       (43.0f / 33.0f)  // divider ratio: 10kΩ upper + 33kΩ lower, Vbat = Vadc × 43/33
#define VBAT_WARN_THRESHOLD     3.5f  // L1: no-load/idle warning threshold (V)
#define VBAT_LOW_THRESHOLD      3.3f  // L2: in-flight low-battery alarm threshold (V)
#define VBAT_CRITICAL_THRESHOLD 3.0f  // L3: in-flight critical threshold, auto-land (V)
#define VBAT_ABSENT_THRESHOLD   0.5f  // below this value no battery is assumed, all alarms are ignored

#define BATTERY_FLYING_THRUST_MIN    0.15f  // thrust >= this value counts as flying, L1 does not apply
#define BATTERY_ACTION_DEBOUNCE_TIME  0.9f  // low-voltage debounce time (s)

extern float t;
float batteryVoltage = 0.0f;  // latest global voltage, refreshed periodically by updateBatteryVoltage()

void updateBatteryVoltage() {
	static float lastCheck = 0;
	if (t - lastCheck < 0.5f) return;  // sample every 0.5 s
	lastCheck = t;
	batteryVoltage = readBatteryVoltage();
}

float readBatteryVoltage() {
	long sum = 0;
	for (int i = 0; i < VBAT_ADC_SAMPLES; i++) sum += analogReadMilliVolts(VBAT_ADC_PIN);
	return (sum / (float)VBAT_ADC_SAMPLES / 1000.0f) * VBAT_DIVIDER;
}
