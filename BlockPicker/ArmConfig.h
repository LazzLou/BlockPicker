#pragma once
#include <Arduino.h>

// Hardware settings and measured limits. Pulse widths are in microseconds.
const uint8_t GRIP_CHANNEL=15;
const int GRIP_OPEN_US=960, GRIP_CLOSE_US=1340;
const uint8_t CHANNEL[4]={10,11,12,13};
const int MIN_PULSE_US[4]={570,680,430,500};
const int MAX_PULSE_US[4]={2760,2860,2930,2560};
// Kinematic angles: base right-positive; shoulder 0 horizontal/90 upright;
// elbow and wrist 0 aligned, negative toward the front/down.
const float REF_US[4]={1690,1810,1390,1220};
const float REF_DEG[4]={0,90,0,0};
// Separate slopes below/above the reference pulse reproduce all three
// measured base/shoulder reference points. Elbow/wrist use two-point fits;
// angles beyond those references are extrapolated within measured limits.
const float DEG_PER_US_LOW[4]={-90.0f/1120,90.0f/1130,-90.0f/1130,-90.0f/1090};
const float DEG_PER_US_HIGH[4]={-90.0f/1070,90.0f/1050,-90.0f/1130,-90.0f/1090};
const float BASE_HEIGHT_MM=110, UPPER_ARM_MM=104, FOREARM_MM=97;

// Wrist pivot to the chosen tool point. 120 mm is the measured CLOSED length.
// If testing with the fingers fixed open, measure and enter that length.
const float TOOL_MM=120;
// Measured at (0,200): command 10 mm, actual clearance ~2 mm.
const float CLOSED_Z_OFFSET_MM=8.0f;
static float toolZOffset=0; // updated only after a successful C15 write
const float MIN_TCP_Z_MM=0;  // Modeled tool point may touch the tabletop.
constexpr float SPEED_DEG_S=20; // Peak joint speed during the S-curve (deg/s).
const unsigned long MOVE_INTERVAL_MS=20;
static_assert(SPEED_DEG_S>0, "SPEED_DEG_S must be positive");
const float PATH_SAMPLE_DEG=0.5f;


struct Point { float x,y,z; };
// Joint order: base yaw, shoulder, elbow, wrist. Angles are in degrees.
struct Pose { float q[4]; };
