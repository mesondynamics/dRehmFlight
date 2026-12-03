#include "../Versions/dRehmFlight_Teensy_BETA_1.3/VisionHover.h"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace tricopter;

static OpenMVVisionPose pose(float x, float y, float height, float confidence=.8f) {
  OpenMVVisionPose p{};
  p.frameValid = true; p.valid = true; p.tagId = 0;
  p.x = x; p.y = y; p.z = height; p.height = height;
  p.qw = 1; p.confidence = confidence; p.tiltDeg = 0;
  return p;
}

int main() {
  VisionHoverConfig cfg;
  cfg.enabled = true;
  cfg.validDwellSeconds = .20f;
  cfg.maxAgeSeconds = .12f;
  VisionHoverController c;
  const auto p0 = pose(0, 0, .75f);

  auto out = c.update(p0, true, 1000, false, true, true, false, false,
                      false, .30f, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Disabled && !out.active);
  out = c.update(p0, true, 2000, true, true, true, false, false,
                 false, .30f, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Arming);
  for (int i = 0; i < 20; ++i)
    out = c.update(p0, true, 3000 + i * 10000u, true, true, true, false,
                   false, false, .30f, 0, 0, .01f, cfg);
  assert(out.active && out.justCaptured == false);
  assert(std::fabs(out.targetHeight - .75f) < 1e-6f);

  const auto moved = pose(.05f, .04f, .70f);
  for (int i = 0; i < 30; ++i)
    out = c.update(moved, true, 300000 + i * 10000u, true, true, true,
                   false, false, false, .30f, 0, 0, .01f, cfg);
  assert(out.active);
  assert(out.rollCorrection < 0);
  assert(out.pitchCorrection > 0);
  assert(out.throttleCorrection > 0);

  out = c.update(moved, false, 700000, true, true, true, false, false,
                 false, .30f, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Lost && !out.active &&
         out.rollCorrection == 0 && out.pitchCorrection == 0);

  // A new rising edge can re-arm only after fresh pose data is back.
  out = c.update(p0, true, 800000, false, true, true, false, false,
                 false, .30f, 0, 0, .01f, cfg);
  out = c.update(p0, true, 810000, true, true, true, false, false,
                 false, .30f, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Arming);
  for (int i = 0; i < 25; ++i)
    out = c.update(p0, true, 1010000 + i * 10000u, true, true, true,
                   false, false, false, .30f, 0, 0, .01f, cfg);
  assert(out.active);
  out = c.update(p0, true, 1020000, true, true, true, false, false,
                 true, .30f, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Disabled && !out.active);

  // Manual transverse input cancels instead of fighting the pilot.
  out = c.update(p0, true, 1030000, false, true, true, false, false,
                 false, .30f, 0, 0, .01f, cfg);
  out = c.update(p0, true, 1040000, true, true, true, false, false,
                 false, .30f, 0, 0, .01f, cfg);
  for (int i = 0; i < 20; ++i)
    out = c.update(p0, true, 1050000 + i * 10000u, true, true, true,
                   false, false, false, .30f, 0, 0, .01f, cfg);
  assert(out.active);
  out = c.update(p0, true, 1300000, true, true, true, false, false,
                 false, .30f, .30f, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Cancelled && !out.active);

  // CH7 down/middle is a level, not a toggle: it must immediately disable the
  // visual layer and leave the ordinary attitude loop in control.
  out = c.update(p0, true, 1310000, false, true, true, false, false,
                 false, .30f, 0, 0, .01f, cfg);
  assert(out.state == VisionHoverState::Disabled && !out.active);

  std::puts("Vision hover arming, target capture, measured-axis correction, level-switch exit, loss and pilot takeover passed");
}
