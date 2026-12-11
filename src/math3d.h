// Orientation math. Works however the MPU-6050 is mounted.
#pragma once
#include <math.h>

struct Vec3 { float x, y, z; };

inline float dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
inline float norm(Vec3 a) { return sqrtf(dot(a, a)); }
inline Vec3 scale(Vec3 a, float s) { return {a.x*s, a.y*s, a.z*s}; }
inline Vec3 sub(Vec3 a, Vec3 b) { return {a.x-b.x, a.y-b.y, a.z-b.z}; }
inline Vec3 unit(Vec3 a) { float n = norm(a); return n > 1e-6f ? scale(a, 1.0f/n) : a; }
inline Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}

// From "upright" and "tilted forward" accelerometer readings, find the robot axes
// expressed in sensor coordinates. Returns the tilt angle used (degrees).
inline float findAxes(Vec3 accUp, Vec3 accFwd, Vec3 &up, Vec3 &fwd, Vec3 &left) {
  up = unit(accUp);
  Vec3 a = unit(accFwd);
  float c = fmaxf(-1.0f, fminf(1.0f, dot(a, up)));
  fwd = unit(scale(sub(a, scale(up, dot(a, up))), -1.0f));
  left = cross(up, fwd);   // pitching forward = positive rotation around "left"
  return acosf(c) * 57.29578f;
}

// Pitch in degrees, positive = leaning forward.
inline float pitchFromAcc(Vec3 acc, Vec3 up, Vec3 fwd) {
  return atan2f(-dot(acc, fwd), dot(acc, up)) * 57.29578f;
}
