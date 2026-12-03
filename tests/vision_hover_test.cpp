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

// Raw camera pose of a tag directly above the aircraft for a given attitude.
// rollRight and pitchForward are positive in the physical body convention.
static OpenMVVisionPose tiltedAbove(float height, float rollRightDeg,
                                    float pitchForwardDeg) {
  constexpr float d2r = .017453292519943295f;
  const float r = rollRightDeg * d2r, p = pitchForwardDeg * d2r;
  OpenMVVisionPose out = pose(-height * std::cos(p) * std::sin(r),
                              height * std::sin(p), height);
  out.z = height * std::cos(p) * std::cos(r);
  return out;
}

static VisionHoverOutput tick(VisionHoverController &c, const OpenMVVisionPose &p,
                              bool fresh, bool high, float throttle, float roll,
                              float pitch, const VisionHoverConfig &cfg,
                              uint32_t now, float rollDeg=0, float pitchDeg=0,
                              float yawDeg=0) {
  return c.update(p, fresh, now, high, true, true, false, false, false,
                  throttle, roll, pitch, rollDeg, pitchDeg, yawDeg, .01f, cfg);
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
  // H=.70 is above the .75 target (smaller distance): throttle must reduce.
  assert(out.throttleCorrection < 0);

  const auto below = pose(.05f, .04f, .80f);
  for (int i = 0; i < 30; ++i)
    out = tick(c, below, true, true, .30f, 0, 0, cfg, 500000 + i * 10000u);
  assert(out.active);
  // H=.80 is below the .75 target: throttle must increase.
  assert(out.throttleCorrection > 0);

  // A body-mounted camera moves the tag in the image when the aircraft tilts.
  // The raw poses below are a tag directly above at H=.75; the level
  // projection must keep zero horizontal error.
  out = tick(c, tiltedAbove(.75f, 10, 0), true, true, .30f, 0, 0,
             cfg, 700000, 10.f, 0);
  assert(out.active);
  assert(std::fabs(out.errorX) < .005f && std::fabs(out.errorY) < .005f);
  out = tick(c, tiltedAbove(.75f, 0, 10), true, true, .30f, 0, 0,
             cfg, 800000, 0, 10.f);
  assert(out.active);
  assert(std::fabs(out.errorX) < .005f && std::fabs(out.errorY) < .005f);

  // Filtered position derivative feeds the velocity damping term. A tag
  // moving right must produce positive velocityX and a left roll correction;
  // a tag moving backward must produce positive velocityY and a forward pitch.
  for (int i=0; i<20; ++i)
    out = tick(c, p0, true, true, .30f, 0, 0, cfg, 900000 + i*10000u);
  for (int i=0; i<10; ++i)
    out = tick(c, pose(i*.001f, 0, .75f), true, true, .30f, 0, 0,
               cfg, 1100000 + i*10000u);
  assert(out.velocityX > .02f && out.rollCorrection < 0);
  for (int i=0; i<20; ++i)
    out = tick(c, p0, true, true, .30f, 0, 0, cfg, 1300000 + i*10000u);
  for (int i=0; i<10; ++i)
    out = tick(c, pose(0, i*.001f, .75f), true, true, .30f, 0, 0,
               cfg, 1500000 + i*10000u);
  assert(out.velocityY > .02f && out.pitchCorrection > 0);

  out = tick(c, p0, false, true, .30f, 0, 0, cfg, 4000000);
  assert(out.state == VisionHoverState::Lost && !out.active &&
         out.rollCorrection == 0 && out.pitchCorrection == 0);

  // Lost must recover automatically when the tag returns, without forcing the
  // pilot to cycle CH7. It resumes the original target after a stable dwell.
  for (int i = 0; i < 50; ++i)
    out = tick(c, p0, true, true, .30f, 0, 0, cfg, 4100000 + i * 10000u);
  assert(out.active && std::fabs(out.targetHeight - .75f) < 1e-6f);
  assert(std::fabs(out.targetX) < 1e-6f && std::fabs(out.targetY) < 1e-6f);

  // Sticks trim the captured tag-relative target and no longer cancel the
  // visual layer. Full right/forward stick moves OpenMV X up and Y down.
  const float initialX = out.targetX;
  const float initialY = out.targetY;
  const float initialHeight = out.targetHeight;
  for (int i = 0; i < 200; ++i)
    out = tick(c, p0, true, true, .60f, .50f, .50f, cfg, 1000000 + i * 10000u);
  assert(out.active);
  assert(out.targetX > initialX + .15f);
  assert(out.targetY < initialY - .15f);
  assert(out.targetHeight < initialHeight - .05f);
  assert(std::fabs(out.baseThrottle - .30f) < 1e-6f);
  assert(out.rollCorrection > 0);
  assert(out.pitchCorrection > 0);
  assert(out.throttleCorrection > 0);

  // A larger deflection is still treated as target trim, not takeover.
  const float trimmedX = out.targetX;
  for (int i = 0; i < 50; ++i)
    out = tick(c, p0, true, true, .65f, .90f, .90f, cfg, 3000000 + i * 10000u);
  assert(out.active && out.targetX > trimmedX);

  // A fixed tag-relative target must rotate into the current heading as the
  // aircraft yaws; otherwise a yaw change pushes the target around a circle.
  {
    VisionHoverController cy;
    const auto offset = pose(.10f, 0, .75f);
    auto y = tick(cy, offset, true, true, .30f, 0, 0, cfg, 6000000, 0, 0, 0);
    for (int i=0; i<20; ++i)
      y = tick(cy, offset, true, true, .30f, 0, 0, cfg, 6010000 + i*10000u, 0, 0, 0);
    assert(y.active && std::fabs(y.targetX - .10f) < 1e-6f &&
           std::fabs(y.targetY) < 1e-6f);
    y = tick(cy, offset, true, true, .30f, 0, 0, cfg, 6300000, 0, 0, 90.f);
    assert(y.active);
    assert(std::fabs(y.targetX) < 1e-4f);
    assert(std::fabs(y.targetY - .10f) < 1e-4f);
    y = tick(cy, offset, true, true, .30f, 0, 0, cfg, 6400000, 0, 0, 0);
    assert(std::fabs(y.targetX - .10f) < 1e-4f &&
           std::fabs(y.targetY) < 1e-4f);
  }

  // S1 spin request must abort and fully release the visual layer; no QR
  // correction may reach the motors/servo in spin mode.
  {
    VisionHoverController cs;
    auto s = tick(cs, p0, true, true, .30f, 0, 0, cfg, 7000000);
    for (int i=0; i<20; ++i)
      s = tick(cs, p0, true, true, .30f, 0, 0, cfg, 7010000 + i*10000u);
    assert(s.active);
    s = cs.update(p0, true, 7300000, true, true, true, false, false,
                  true, .30f, 0, 0, 0, 0, 0, .01f, cfg);
    assert(s.state == VisionHoverState::Disabled && !s.active &&
           s.rollCorrection == 0 && s.pitchCorrection == 0 &&
           s.throttleCorrection == 0 && s.baseThrottle == 0);
  }

  // CH7 middle/down is a level, not a toggle: it immediately disables the
  // visual layer, clears the target, and returns to the ordinary attitude loop.
  out = tick(c, p0, true, false, .30f, 0, 0, cfg, 5000000);
  assert(out.state == VisionHoverState::Disabled && !out.active);
  assert(out.targetHeight == 0 && out.baseThrottle == 0);

  std::puts("Vision hover arming, target capture, measured axes, tilt projection, stick trim, auto re-lock and level-switch exit passed");
}
