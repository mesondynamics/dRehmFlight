#include "../Versions/dRehmFlight_Teensy_BETA_1.3/VisionHover.h"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace tricopter;

static OpenMVVisionPose pose(float x, float y, float height, float confidence=.8f,
                             float imageYaw=0) {
  OpenMVVisionPose p{};
  p.frameValid = true; p.valid = true; p.tagId = 0;
  p.x = x; p.y = y; p.z = height; p.height = height;
  p.qw = 1; p.confidence = confidence; p.tiltDeg = 0;
  p.imageYawDeg = imageYaw;
  return p;
}

int main() {
  VisionHoverConfig cfg;
  cfg.enabled = true;
  cfg.validDwellSeconds = .20f;
  cfg.maxAgeSeconds = .12f;
  cfg.yawGainPerSecond = 1.0f;
  cfg.maxYawRateDps = 10.0f;
  cfg.maxYawErrorDeg = 45.0f;
  VisionHoverController c;
  const auto p0 = pose(0, 0, .75f);

  auto out = c.update(p0, true, 1000, false, true, true, false, false,
                      false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Disabled && !out.active);
  out = c.update(p0, true, 2000, true, true, true, false, false,
                 false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Arming);
  for (int i = 0; i < 20; ++i)
    out = c.update(p0, true, 3000 + i * 10000u, true, true, true, false,
                   false, false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.active && out.justCaptured == false);
  assert(std::fabs(out.targetHeight - .75f) < 1e-6f);
  assert(std::fabs(out.targetYawDeg) < 1e-6f);
  assert(out.yawActive && std::fabs(out.yawRateDps) < 1e-6f);

  // Positive imageYaw is left/CCW. If the tag yaw increases by +10 deg while
  // the captured target is 0, the error is -10 deg and the correction rate
  // must be negative (right) and bounded.
  const auto moved = pose(.05f, .04f, .70f, .8f, 10);
  for (int i = 0; i < 60; ++i)
    out = c.update(moved, true, 300000 + i * 10000u, true, true, true,
                   false, false, false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.active);
  assert(out.rollCorrection > 0);
  assert(out.pitchCorrection < 0);
  assert(out.throttleCorrection > 0);
  assert(out.errorYawDeg < -9.9f && out.errorYawDeg > -10.1f);
  assert(out.yawRateDps < -9.9f && out.yawRateDps > -10.1f);

  // The opposite error produces a positive/left rate.
  const auto movedOtherWay = pose(.05f, .04f, .70f, .8f, -10);
  for (int i = 0; i < 120; ++i)
    out = c.update(movedOtherWay, true, 700000 + i * 10000u, true, true, true,
                   false, false, false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.active);
  assert(out.errorYawDeg > 9.9f && out.errorYawDeg < 10.1f);
  assert(out.yawRateDps > 9.9f && out.yawRateDps < 10.1f);

  // A large yaw error is clamped to maxYawErrorDeg before the rate limit.
  const auto movedFar = pose(.05f, .04f, .70f, .8f, 120);
  for (int i = 0; i < 120; ++i)
    out = c.update(movedFar, true, 1100000 + i * 10000u, true, true, true,
                   false, false, false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.active);
  assert(out.errorYawDeg < -119.9f && out.errorYawDeg > -120.1f);
  assert(out.yawRateDps < -9.9f && out.yawRateDps > -10.1f);

  out = c.update(moved, false, 1900000, true, true, true, false, false,
                 false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Lost && !out.active &&
         out.rollCorrection == 0 && out.pitchCorrection == 0 &&
         out.yawRateDps == 0);

  // A new rising edge can re-arm only after fresh pose data is back.
  out = c.update(p0, true, 2000000, false, true, true, false, false,
                 false, .30f, 0, 0, 0, .01f, cfg);
  out = c.update(p0, true, 2010000, true, true, true, false, false,
                 false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Arming);
  for (int i = 0; i < 25; ++i)
    out = c.update(p0, true, 2210000 + i * 10000u, true, true, true,
                   false, false, false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.active);
  out = c.update(p0, true, 2220000, true, true, true, false, false,
                 true, .30f, 0, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Disabled && !out.active);

  // Manual transverse input cancels instead of fighting the pilot.
  out = c.update(p0, true, 2230000, false, true, true, false, false,
                 false, .30f, 0, 0, 0, .01f, cfg);
  out = c.update(p0, true, 2240000, true, true, true, false, false,
                 false, .30f, 0, 0, 0, .01f, cfg);
  for (int i = 0; i < 20; ++i)
    out = c.update(p0, true, 2250000 + i * 10000u, true, true, true,
                   false, false, false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.active);
  out = c.update(p0, true, 2500000, true, true, true, false, false,
                 false, .30f, .30f, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Cancelled && !out.active);

  // Yaw stick also takes over; it must not leave a stale tag-yaw rate.
  out = c.update(p0, true, 2510000, false, true, true, false, false,
                 false, .30f, 0, 0, 0, .01f, cfg);
  out = c.update(p0, true, 2520000, true, true, true, false, false,
                 false, .30f, 0, 0, 0, .01f, cfg);
  for (int i = 0; i < 20; ++i)
    out = c.update(p0, true, 2530000 + i * 10000u, true, true, true,
                   false, false, false, .30f, 0, 0, 0, .01f, cfg);
  assert(out.active);
  out = c.update(p0, true, 2780000, true, true, true, false, false,
                 false, .30f, 0, 0, .30f, .01f, cfg);
  assert(out.state == VisionHoverState::Cancelled && !out.active &&
         out.yawRateDps == 0);

  std::puts("Vision hover arming, target capture, bounded position/yaw correction, loss and pilot takeover passed");
}
