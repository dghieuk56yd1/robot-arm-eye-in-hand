#pragma once
// Smooth joint motion (no Arduino dependency, can be tested on a PC).
#include <math.h>

// One step toward `target` with limited speed and acceleration. `pos` in deg, `vel` in deg/s.
// Brakes in time to stop at the target and never steps past it.
inline void smooth_step(float target, float vmax, float acc, float dt, float &pos, float &vel) {
  const float err = target - pos;
  const float dist = fabsf(err);
  float want = sqrtf(2.0f * acc * dist);  // highest speed that can still stop at the target
  if (want > vmax) want = vmax;
  if (err < 0) want = -want;
  const float dv = acc * dt;
  if (want > vel + dv) vel += dv;
  else if (want < vel - dv) vel -= dv;
  else vel = want;
  const float step = vel * dt;
  if (step * err >= 0 && fabsf(step) >= dist) {  // would reach or pass the target
    pos = target;
    vel = err / dt;                              // actual speed of this step (keeps tracking smooth)
  } else {
    pos += step;
  }
}
