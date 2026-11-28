// pure_pursuit.h - Pure pursuit path following for a differential-drive robot.
//
// Standalone: only needs <math.h>. No Arduino, no motors, no sensors, no heap.
// It takes the robot pose + a list of waypoints and returns a speed command
// (v, w). What you do with that command (wheel PWM, etc.) is up to you.
//
// Conventions
//   - Units: metres, radians, seconds.
//   - Pose: x, y in a fixed world frame, theta = heading, 0 = +X axis,
//     COUNTER-CLOCKWISE positive (standard maths convention).
//   - Positive w (and curvature) = turn left (CCW).
//
// How it works (the classic algorithm)
//   1. Find the robot's progress along the path (closest point, never goes backwards).
//   2. Find the "lookahead point": where a circle of radius L around the robot
//      crosses the path, ahead of the progress point.
//   3. Express that point in the robot frame (x forward, y left) and compute the
//      circular arc that reaches it:   curvature = 2*y / (x*x + y*y)
//   4. Command speed v and angular speed w = v * curvature.
//
// Tuning in one sentence: a bigger lookahead gives smoother, lazier tracking
// that cuts corners; a smaller one tracks tightly but can oscillate.
#pragma once
#include <math.h>

namespace pp {

struct Point { float x, y; };
struct Pose  { float x, y, theta; };

struct Config {
  // --- lookahead distance (m): L = clamp(lookahead + lookaheadGain * lastSpeed, min, max)
  float lookahead     = 0.30f;
  float lookaheadGain = 0.0f;    // 0 = fixed lookahead; e.g. 0.5 = grows with speed
  float lookaheadMin  = 0.15f;
  float lookaheadMax  = 0.80f;

  // --- speed (m/s)
  float maxSpeed          = 0.30f;
  float minSpeed          = 0.05f;   // never creep slower than this (so it can finish)
  float curvatureSlowdown = 0.30f;   // v = maxSpeed / (1 + slowdown*|curvature|): slow in tight turns
  float slowRadius        = 0.40f;   // start slowing down this close to the goal (m)

  // --- angular limits
  float maxAngularSpeed   = 3.0f;    // rad/s, v is reduced to respect it (curvature kept)
  float rotateInPlaceAngle = 1.2f;   // rad (~70 deg): if the target is further off than
                                     //   this, stop and spin toward it first
  float turnInPlaceSpeed  = 1.5f;    // rad/s used for that spin

  // --- goal
  float goalTolerance = 0.10f;       // m

  // --- progress search: how many segments ahead to look for the closest point
  int searchWindow = 6;
};

struct Output {
  bool  goalReached = false;
  float v = 0;               // linear speed command (m/s)
  float w = 0;               // angular speed command (rad/s), + = left
  float curvature = 0;       // 1/m, + = left
  Point target = {0, 0};     // lookahead point (for debugging / drawing)
  float lookahead = 0;       // lookahead distance actually used (m)
  float headingError = 0;    // angle from robot heading to the target (rad)
  float crossTrackError = 0; // distance from the robot to the path (m)
};

struct WheelSpeeds { float left, right; };

// Converts (v, w) into left/right wheel linear speeds (m/s) for a differential drive.
// If maxWheelSpeed > 0 and a wheel would exceed it, both wheels are scaled down
// together so the turning radius stays the same.
inline WheelSpeeds toWheelSpeeds(float v, float w, float trackWidth, float maxWheelSpeed = 0) {
  float vl = v - w * trackWidth * 0.5f;
  float vr = v + w * trackWidth * 0.5f;
  if (maxWheelSpeed > 0) {
    float m = fmaxf(fabsf(vl), fabsf(vr));
    if (m > maxWheelSpeed) {
      float k = maxWheelSpeed / m;
      vl *= k;
      vr *= k;
    }
  }
  WheelSpeeds ws = {vl, vr};
  return ws;
}

class PurePursuit {
 public:
  explicit PurePursuit(const Config& cfg = Config()) : cfg_(cfg) {}

  Config& config() { return cfg_; }

  // The path is NOT copied: the array must stay valid while you use it.
  // n >= 2 waypoints. Calling this restarts the progress along the path.
  void setPath(const Point* pts, int n) {
    path_ = pts;
    n_ = n;
    reset();
  }

  void reset() { seg_ = 0; t_ = 0; vLast_ = 0; }

  // Index of the path segment the robot is currently on (0 .. n-2).
  int segment() const { return seg_; }

  // Call at a fixed rate (e.g. 20-50 Hz) with the current pose.
  Output update(const Pose& p) {
    Output o;
    if (!path_ || n_ < 2) {          // nothing to follow
      o.goalReached = true;
      return o;
    }
    const Point goal = path_[n_ - 1];
    float dGoal = hypotf(goal.x - p.x, goal.y - p.y);
    if (dGoal <= cfg_.goalTolerance) {
      o.goalReached = true;
      o.target = goal;
      vLast_ = 0;
      return o;
    }

    o.crossTrackError = updateProgress(p);

    // 1) lookahead distance and point
    float L = clampf(cfg_.lookahead + cfg_.lookaheadGain * vLast_,
                     cfg_.lookaheadMin, cfg_.lookaheadMax);
    Point tgt;
    if (!findLookahead(p, L, tgt)) tgt = pointAlong(L);   // robot far off the path / near the end
    o.target = tgt;
    o.lookahead = L;

    // 2) target in the robot frame (x forward, y left)
    float dx = tgt.x - p.x, dy = tgt.y - p.y;
    float c = cosf(p.theta), s = sinf(p.theta);
    float xr =  c * dx + s * dy;
    float yr = -s * dx + c * dy;
    float alpha = atan2f(yr, xr);          // heading error to the target
    o.headingError = alpha;

    // 3) target far to the side or behind: spin in place toward it first
    if (fabsf(alpha) > cfg_.rotateInPlaceAngle) {
      o.v = 0;
      o.w = (alpha > 0 ? 1.0f : -1.0f) * cfg_.turnInPlaceSpeed;
      vLast_ = 0;
      return o;
    }

    // 4) curvature of the arc that reaches the target
    float d2 = xr * xr + yr * yr;
    float kappa = d2 > 1e-6f ? 2.0f * yr / d2 : 0.0f;
    o.curvature = kappa;

    // 5) speed: slower in tight turns and when approaching the goal
    float v = cfg_.maxSpeed / (1.0f + cfg_.curvatureSlowdown * fabsf(kappa));
    if (dGoal < cfg_.slowRadius) v = fminf(v, cfg_.maxSpeed * dGoal / cfg_.slowRadius);
    v = fmaxf(v, cfg_.minSpeed);
    float w = v * kappa;
    if (fabsf(w) > cfg_.maxAngularSpeed) {   // respect the angular limit, keep the curvature
      v = cfg_.maxAngularSpeed / fabsf(kappa);
      w = copysignf(cfg_.maxAngularSpeed, kappa);
    }
    o.v = v;
    o.w = w;
    vLast_ = v;
    return o;
  }

 private:
  static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

  // Closest point on the path, searched only a few segments ahead of the last one and
  // never going backwards (so paths that cross themselves don't confuse it).
  // Updates seg_ / t_ and returns the distance robot <-> path.
  float updateProgress(const Pose& p) {
    int last = seg_ + cfg_.searchWindow;
    if (last > n_ - 2) last = n_ - 2;
    float bestD2 = 1e30f, bestT = t_;
    int bestI = seg_;
    for (int i = seg_; i <= last; i++) {
      const Point& a = path_[i];
      const Point& b = path_[i + 1];
      float dx = b.x - a.x, dy = b.y - a.y;
      float len2 = dx * dx + dy * dy;
      float t = len2 > 1e-9f ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2 : 0.0f;
      t = clampf(t, 0.0f, 1.0f);
      if (i == seg_ && t < t_) t = t_;               // no going backwards on the same segment
      float qx = a.x + t * dx - p.x, qy = a.y + t * dy - p.y;
      float d2 = qx * qx + qy * qy;
      if (d2 < bestD2) { bestD2 = d2; bestI = i; bestT = t; }   // ties keep the earlier segment
    }
    seg_ = bestI;
    t_ = bestT;
    return sqrtf(bestD2);
  }

  // Where does the circle (radius L, centred on the robot) cross the path ahead
  // of the progress point? Takes the first crossing found, preferring the far one.
  bool findLookahead(const Pose& p, float L, Point& out) const {
    for (int i = seg_; i < n_ - 1; i++) {
      const Point& a = path_[i];
      const Point& b = path_[i + 1];
      float dx = b.x - a.x, dy = b.y - a.y;
      float fx = a.x - p.x, fy = a.y - p.y;
      float A = dx * dx + dy * dy;
      if (A < 1e-9f) continue;
      float B = 2.0f * (fx * dx + fy * dy);
      float C = fx * fx + fy * fy - L * L;
      float disc = B * B - 4.0f * A * C;
      if (disc < 0) continue;
      float sq = sqrtf(disc);
      float t2 = (-B + sq) / (2.0f * A);   // far crossing
      float t1 = (-B - sq) / (2.0f * A);   // near crossing
      float tmin = (i == seg_) ? t_ : 0.0f;
      float t;
      if (t2 >= tmin && t2 <= 1.0f) t = t2;
      else if (t1 >= tmin && t1 <= 1.0f) t = t1;
      else continue;
      out.x = a.x + t * dx;
      out.y = a.y + t * dy;
      return true;
    }
    return false;
  }

  // Point at arc-length `dist` along the path from the progress point (the goal if the
  // remaining path is shorter). Used when the circle does not touch the path.
  Point pointAlong(float dist) const {
    int i = seg_;
    float t = t_;
    while (i < n_ - 1) {
      const Point& a = path_[i];
      const Point& b = path_[i + 1];
      float dx = b.x - a.x, dy = b.y - a.y;
      float len = hypotf(dx, dy);
      if (len < 1e-6f) { i++; t = 0; continue; }
      float rem = len * (1.0f - t);
      if (dist <= rem) {
        float tt = t + dist / len;
        Point r = {a.x + tt * dx, a.y + tt * dy};
        return r;
      }
      dist -= rem;
      i++;
      t = 0;
    }
    return path_[n_ - 1];
  }

  Config cfg_;
  const Point* path_ = nullptr;
  int n_ = 0;
  int seg_ = 0;        // segment the robot is on
  float t_ = 0;        // position on that segment, 0..1
  float vLast_ = 0;
};

}  // namespace pp