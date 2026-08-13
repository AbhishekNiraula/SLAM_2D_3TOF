#include <VL53L0X.h>
#include "tof.h"

VL53L0X tof_left;  // ToF 1
VL53L0X tof_front; // ToF 2
VL53L0X tof_right; // ToF 3

void tof_setup()
{
	Wire.begin(21, 22);

	pinMode(TOF1_XSHUT_PIN, OUTPUT);
	pinMode(TOF2_XSHUT_PIN, OUTPUT);
	pinMode(TOF3_XSHUT_PIN, OUTPUT);

	digitalWrite(TOF1_XSHUT_PIN, LOW);
	digitalWrite(TOF2_XSHUT_PIN, LOW);
	digitalWrite(TOF3_XSHUT_PIN, LOW);
	delay(50);

	digitalWrite(TOF1_XSHUT_PIN, HIGH);
	delay(50);
	tof_left.setTimeout(500);
	if (!tof_left.init())
	{
		Serial.println("[ERR] Failed to detect ToF1 (LEFT) on GPIO25!");
		while (1)
			;
	}
	tof_left.setAddress(TOF1_ADDR);
	delay(10);
	Serial.println("[ToF] Left sensor (ToF1) initialized at 0x30");

	digitalWrite(TOF2_XSHUT_PIN, HIGH);
	delay(50);

	tof_front.setTimeout(500);
	if (!tof_front.init())
	{
		Serial.println("[ERR] Failed to detect ToF2 (FRONT) on GPIO26!");
		while (1)
			;
	}
	tof_front.setAddress(TOF2_ADDR);
	delay(10);
	Serial.println("[ToF] Front sensor (ToF2) initialized at 0x31");

	digitalWrite(TOF3_XSHUT_PIN, HIGH);
	delay(50);

	tof_right.setTimeout(500);
	if (!tof_right.init())
	{
		Serial.println("[ERR] Failed to detect ToF3 (RIGHT) on GPIO27!");
		while (1)
			;
	}
	// Sensor stays at default 0x29
	Serial.println("[ToF] Right sensor (ToF3) initialized at 0x29");

	tof_left.setMeasurementTimingBudget(50000);
	tof_front.setMeasurementTimingBudget(50000);
	tof_right.setMeasurementTimingBudget(50000);

	tof_left.startContinuous();
	tof_front.startContinuous();
	tof_right.startContinuous();

	Serial.println("[ToF] All 3 sensors initialized and running!");
}

ToFReadings tof_read_all()
{
	ToFReadings readings;

	readings.left_mm = tof_left.readRangeContinuousMillimeters();
	readings.front_mm = tof_front.readRangeContinuousMillimeters();
	readings.right_mm = tof_right.readRangeContinuousMillimeters();

	// Check for timeouts or out-of-range (>8m) conditions
	if (tof_left.timeoutOccurred() || readings.left_mm > 8000)
		readings.left_mm = 8190;
	if (tof_front.timeoutOccurred() || readings.front_mm > 8000)
		readings.front_mm = 8190;
	if (tof_right.timeoutOccurred() || readings.right_mm > 8000)
		readings.right_mm = 8190;

	return readings;
}