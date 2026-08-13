#pragma once

#ifndef TOF_H
#define TOF_H

#include <Arduino.h>

// ─────────────────────────────────────────────
//  XSHUT PINS & I2C ADDRESSES
// ─────────────────────────────────────────────
#define TOF1_XSHUT_PIN 25
#define TOF2_XSHUT_PIN 26
#define TOF3_XSHUT_PIN 27

#define TOF1_ADDR 0x30
#define TOF2_ADDR 0x31
#define TOF3_ADDR 0x29 // Default address for ToF3

// Structure to hold distance values (in millimeters)
struct ToFReadings
{
	uint16_t front_mm;
	uint16_t left_mm;
	uint16_t right_mm;
};

// ─────────────────────────────────────────────
//  FUNCTION PROTOTYPES
// ─────────────────────────────────────────────
void tof_setup();
ToFReadings tof_read_all();

#endif // TOF_H