// test_pure_pursuit.cpp - runs on a PC (no hardware needed).
//
//   g++ -std=c++11 -O2 -o test_pp test_pure_pursuit.cpp && ./test_pp
//
// Simulates a unicycle / differential-drive robot following several paths and
// reports the final error and the worst distance from the path.
#include <stdio.h>
#include <math.h>
#include <vector>
#include "pure_pursuit.h"

using namespace pp;

static float distToPath(const std::vector<Point>& path, const Pose& p) {
  float best = 1e30f;
  for (size_t i = 0; i + 1 < path.size(); i++) {
    float dx = path[i + 1].x - path[i].x, dy = path[i + 1].y - path[i].y;
    float len2 = dx * dx + dy * dy;
    float t = len2 > 0 ? ((p.x - path[i].x) * dx + (p.y - path[i].y) * dy) / len2 : 0;
    t = t < 0 ? 0 : (t > 1 ? 1 : t);
    float d = hypotf(path[i].x + t * dx - p.x, path[i].y + t * dy - p.y);
    if (d < best) best = d;
  }
  return best;
}

static bool runTest(const char* name, const std::vector<Point>& path, Pose pose,
                    const Config& cfg, float maxAllowedError, float maxTimeS = 120) {
  PurePursuit pur(cfg);
  pur.setPath(path.data(), (int)path.size());

  const float dt = 0.02f;
  float maxErr = 0, t = 0;
  bool reached = false;
  int spins = 0;
  while (t < maxTimeS) {
    Output o = pur.update(pose);
    if (o.goalReached) { reached = true; break; }
    if (o.v == 0) spins++;
    // unicycle model
    pose.x += o.v * cosf(pose.theta) * dt;
    pose.y += o.v * sinf(pose.theta) * dt;
    pose.theta += o.w * dt;
    float e = distToPath(path, pose);
    if (e > maxErr) maxErr = e;
    t += dt;
  }
  const Point& g = path.back();
  float finalDist = hypotf(g.x - pose.x, g.y - pose.y);
  bool ok = reached && finalDist <= cfg.goalTolerance + 1e-3f && maxErr <= maxAllowedError;
  printf("%-34s %s  time %5.1fs  final dist %.3f m  max off-path %.3f m (limit %.2f)  spin-steps %d\n",
         name, ok ? "PASS" : "FAIL", t, finalDist, maxErr, maxAllowedError, spins);
  return ok;
}

int main() {
  int failures = 0;
  Config cfg;

  // 1) straight line, starting off to the side with the wrong heading
  {
    std::vector<Point> p = {{0, 0}, {3, 0}};
    failures += !runTest("straight, offset start", p, Pose{0.0f, 0.5f, 0.6f}, cfg, 0.55f);
  }

  // 2) straight line, robot starts facing BACKWARDS (must spin in place first)
  {
    std::vector<Point> p = {{0, 0}, {3, 0}};
    failures += !runTest("straight, facing backwards", p, Pose{0.5f, 0.0f, (float)M_PI}, cfg, 0.2f);
  }

  // 3) sharp 90 degree corner (pure pursuit cuts corners: expected, bounded by lookahead)
  {
    std::vector<Point> p = {{0, 0}, {2, 0}, {2, 2}};
    failures += !runTest("90 deg corner", p, Pose{0, 0, 0}, cfg, 0.45f);
  }

  // 4) sine wave sampled every ~5 cm
  {
    std::vector<Point> p;
    for (float x = 0; x <= 4.0f; x += 0.05f) p.push_back({x, 0.4f * sinf(2.0f * x)});
    failures += !runTest("sine wave", p, Pose{0, 0, 0}, cfg, 0.12f);
  }

  // 5) three quarters of a circle, radius 1 m
  {
    std::vector<Point> p;
    for (float a = 0; a <= 1.5f * (float)M_PI; a += 0.05f) p.push_back({cosf(a) - 1.0f, sinf(a)});
    failures += !runTest("circle r=1 m (270 deg)", p, Pose{0, 0, (float)M_PI / 2}, cfg, 0.12f);
  }

  // 6) path that crosses itself AT the start point (figure-8, stopped before closing):
  //    progress along the path must not jump to the wrong lobe at the crossing
  {
    std::vector<Point> p;
    for (float a = 0; a <= 1.75f * (float)M_PI; a += 0.06f)
      p.push_back({1.0f * sinf(a), 0.5f * sinf(2.0f * a)});
    failures += !runTest("figure-8 (self-crossing)", p, Pose{0, 0, 0.9f}, cfg, 0.2f);
  }

  // 7) adaptive lookahead + wheel-speed conversion sanity check
  {
    Config c2 = cfg;
    c2.lookaheadGain = 0.6f;
    std::vector<Point> p = {{0, 0}, {3, 0}, {3, 1.5f}};
    failures += !runTest("adaptive lookahead", p, Pose{0, 0, 0}, c2, 0.45f);

    WheelSpeeds ws = toWheelSpeeds(0.3f, 1.0f, 0.15f);       // gentle left turn
    bool wheelsOk = fabsf(ws.right - 0.375f) < 1e-4f && fabsf(ws.left - 0.225f) < 1e-4f;
    printf("%-34s %s  left %.3f  right %.3f\n", "wheel speeds (v=0.3,w=1,track=0.15)",
           wheelsOk ? "PASS" : "FAIL", ws.left, ws.right);
    failures += !wheelsOk;
  }

  printf("\n%s (%d failure%s)\n", failures ? "SOME TESTS FAILED" : "ALL TESTS PASSED",
         failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}