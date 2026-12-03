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

static VisionHoverOutput tick(VisionHoverController &c, const OpenMVVisionPose &p,
                              bool fresh, bool high, float throttle, float roll,
                              float pitch, const VisionHoverConfig &cfg,
                              uint32_t now) {
  return c.update(p, fresh, now, high, true, true, false, false, false,
                  throttle, roll, pitch, .01f, cfg);
}

int main() {
  VisionHoverConfig cfg;
  cfg.enabled = true;
  cfg.validDwellSeconds = .20f;
  cfg.maxAgeSeconds = .12f;
  VisionHoverController c;
  const auto p0 = pose(0, 0, .75f);
  const auto moved = pose(.05f, .04f, .70f);

  auto out = tick(c, p0, true, false, .30f, 0, 0, cfg, 1000);
  assert(out.state == VisionHoverState::Disabled && !out.active);
  out = tick(c, p0, true, true, .30f, 0, 0, cfg, 2000);
  assert(out.state == VisionHoverState::Arming);
  for (int i = 0; i < 20; ++i)
    out = tick(c, p0, true, true, .30f, 0, 0, cfg, 3000 + i * 10000u);
  assert(out.active && out.justCaptured == false);
  assert(std::fabs(out.targetHeight - .75f) < 1e-6f);
  assert(std::fabs(out.baseThrottle - .30f) < 1e-6f);

  for (int i = 0; i < 30; ++i)
    out = tick(c, moved, true, true, .30f, 0, 0, cfg, 300000 + i * 10000u);
  assert(out.active);
  assert(out.rollCorrection < 0);
  assert(out.pitchCorrection > 0);
  assert(out.throttleCorrection > 0);

  // Sticks trim the captured tag-relative target and no longer cancel the
  // visual layer. Full right/forward stick moves OpenMV X up and Y down.
  const float initialX = out.targetX;
  const float initialY = out.targetY;
  const float initialHeight = out.targetHeight;
  for (int i = 0; i < 200; ++i)
    out = tick(c, p0, true, true, .60f, .50f, .50f, cfg, 700000 + i * 10000u);
  assert(out.active);
  assert(out.targetX > initialX + .15f);
  assert(out.targetY < initialY - .15f);
  assert(out.targetHeight > initialHeight + .05f);
  assert(std::fabs(out.baseThrottle - .30f) < 1e-6f);
  assert(out.rollCorrection > 0);
  assert(out.pitchCorrection > 0);
  assert(out.throttleCorrection > 0);

  // A larger deflection is still treated as target trim, not takeover.
  const float trimmedX = out.targetX;
  for (int i = 0; i < 50; ++i)
    out = tick(c, p0, true, true, .65f, .90f, .90f, cfg, 3000000 + i * 10000u);
  assert(out.active && out.targetX > trimmedX);

  // Returning the sticks to center holds the trimmed target.
  const float heldX = out.targetX;
  for (int i = 0; i < 50; ++i)
    out = tick(c, p0, true, true, .30f, 0, 0, cfg, 4000000 + i * 10000u);
  assert(out.active);
  assert(std::fabs(out.targetX - heldX) < 1e-6f);

  out = tick(c, p0, false, true, .30f, 0, 0, cfg, 5000000);
  assert(out.state == VisionHoverState::Lost && !out.active &&
         out.rollCorrection == 0 && out.pitchCorrection == 0);

  // A fresh low/high transition can re-arm only after pose data is back.
  out = tick(c, p0, true, false, .30f, 0, 0, cfg, 5100000);
  out = tick(c, p0, true, true, .30f, 0, 0, cfg, 5200000);
  assert(out.state == VisionHoverState::Arming);
  for (int i = 0; i < 25; ++i)
    out = tick(c, p0, true, true, .30f, 0, 0, cfg, 5300000 + i * 10000u);
  assert(out.active);

  // CH7 middle/down is a level, not a toggle: it immediately disables the
  // visual layer, clears the target, and returns to the ordinary attitude loop.
  out = tick(c, p0, true, false, .30f, 0, 0, cfg, 6000000);
  assert(out.state == VisionHoverState::Disabled && !out.active);
  assert(out.targetHeight == 0 && out.baseThrottle == 0);

  std::puts("Vision hover arming, target capture, measured axes, stick target trim, level-switch exit and loss passed");
}
