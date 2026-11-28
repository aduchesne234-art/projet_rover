// odometry.h - dead reckoning: where is the rover?
//
//   distance : Hall pulses (HALL_DIST_PER_PULSE_M each) on both wheels
//   heading  : integrated gyro (or, if the gyro is missing, the wheel difference)
//
// Frame: x axis = the direction the rover faced at reset(), y = to its left,
// heading theta in radians, counter-clockwise positive (same as pure_pursuit.h).
//
// A Hall sensor cannot tell forward from backward, so the direction of each wheel is
// the sign of the last non-zero command sent to it.
#pragma once
#include <Arduino.h>
#include <math.h>
#include "config.h"

class Odometry {
 public:
  volatile float x = 0, y = 0, theta = 0;

  void reset(uint32_t pulsesL, uint32_t pulsesR, float gyroTotalDeg) {
    x = 0;
    y = 0;
    theta = 0;
    _pL = pulsesL;
    _pR = pulsesR;
    _gyro0 = gyroTotalDeg;
  }

  // Call every loop. dirL/dirR = +1 forward, -1 backward.
  void update(uint32_t pulsesL, uint32_t pulsesR, int dirL, int dirR,
              bool gyroOk, float gyroTotalDeg) {
    float dL = (float)(int32_t)(pulsesL - _pL) * HALL_DIST_PER_PULSE_M * dirL;
    float dR = (float)(int32_t)(pulsesR - _pR) * HALL_DIST_PER_PULSE_M * dirR;
    _pL = pulsesL;
    _pR = pulsesR;

    float newTheta;
    if (gyroOk) newTheta = GYRO_SIGN * (gyroTotalDeg - _gyro0) * 0.01745329252f;
    else        newTheta = theta + (dR - dL) / TRACK_WIDTH_M;

    float mid = 0.5f * (theta + newTheta);   // heading halfway through this step
    float d = 0.5f * (dL + dR);              // distance travelled by the centre
    x = x + d * cosf(mid);
    y = y + d * sinf(mid);
    theta = newTheta;
  }

 private:
  uint32_t _pL = 0, _pR = 0;
  float _gyro0 = 0;
};