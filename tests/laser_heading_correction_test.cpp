#include <cassert>
#include "../Versions/dRehmFlight_Teensy_BETA_1.3/LaserHeadingCorrection.h"
#include "../Versions/dRehmFlight_Teensy_BETA_1.3/LaserSync.h"

using namespace tricopter;

static OpenMVVisionPose tagPose(float yaw, uint32_t receipt) {
  OpenMVVisionPose pose{};
  const float halfAngle = (yaw - 90.f) * radians * .5f;
  pose.receivedUs = receipt;
  pose.qw = std::cos(halfAngle);
  pose.qz = std::sin(halfAngle);
  pose.tagId = 0;
  pose.confidence = .085f;
  pose.valid = pose.frameValid = true;
  return pose;
}

static void compensatesClockwiseDriftAcrossWrapAndOutage() {
  LaserHeadingCorrection correction;
  LaserSync laser;
  LaserSyncConfig config;
  const float drift = 1.43f;
  const uint32_t startUs = UINT32_MAX - 1500000u;
  uint32_t flashes = 0;
  float firstFlashDirection = 0;
  bool crossedWrap = false;
  uint32_t updatesBeforeOutage = 0;
  for (unsigned ms = 0; ms <= 145000; ++ms) {
    const uint32_t now = startUs + ms * 1000u;
    const float time = ms * .001f;
    const float heading = wrapDegrees(110.f - 90.f * time);
    const float trueDirection = wrapDegrees(heading - drift * time + 67.f);
    correction.update(LaserHeadingTrial::Clockwise15, true, false, -90.f, now);
    crossedWrap |= correction.correctionDeg() < -170.f;
    const float phase = heading - correction.correctionDeg();
    const float rate = -90.f - correction.appliedRateDps();
    laser.update(LaserMode::PhasePulse, phase, rate, now, config);
    if (laser.pulseCount() == flashes) continue;
    flashes = laser.pulseCount();
    if (flashes == 1) firstFlashDirection = trueDirection;
    assert(std::fabs(wrapDegrees(trueDirection - firstFlashDirection)) < 2.f);
    const uint32_t receiptAgeUs = 80000u;
    auto pose = tagPose(trueDirection + (90.f + drift) * .08f, now - receiptAgeUs);
    if (time < 20) updatesBeforeOutage = correction.visionUpdates();
    else if (time < 50) pose.valid = false;
    if (flashes == 17) pose = tagPose(trueDirection + 65.f, now - receiptAgeUs);
    if (flashes == 18) pose.receivedUs = now - 500000u;
    const uint32_t before = correction.visionUpdates();
    correction.observeFlash(now, heading, -90.f, pose);
    if (flashes == 1 || (time >= 20 && time < 50) || flashes == 17 || flashes == 18)
      assert(before == correction.visionUpdates());
  }
  assert(crossedWrap && flashes >= 35);
  assert(updatesBeforeOutage > 0 && correction.visionUpdates() > updatesBeforeOutage + 10);
  assert(std::fabs(correction.appliedRateDps() - drift) < .1f);
}

static void holdsPhaseThroughStickChangesAndBraking() {
  LaserHeadingCorrection correction;
  correction.update(LaserHeadingTrial::Clockwise15, true, false, -90.f, 1000000u);
  correction.update(LaserHeadingTrial::Clockwise15, true, false, -90.f, 1010000u);
  const float spinPhase = correction.correctionDeg();
  assert(spinPhase > .01f);
  correction.update(LaserHeadingTrial::None, true, true, -90.f, 1020000u);
  correction.update(LaserHeadingTrial::None, true, true, -90.f, 1030000u);
  assert(correction.correctionDeg() == spinPhase && correction.appliedRateDps() == 0);
  correction.update(LaserHeadingTrial::Clockwise15, true, false, -90.f, 1040000u);
  assert(std::fabs(wrapDegrees(correction.correctionDeg() - spinPhase) - .0139f) < .0001f);
  correction.update(LaserHeadingTrial::None, true, true, -90.f, 1050000u);
  correction.update(LaserHeadingTrial::None, false, false, 0, 1060000u);
  assert(correction.correctionDeg() == 0 && correction.appliedRateDps() == 0);
  correction.update(LaserHeadingTrial::Clockwise15, true, false, -90.f, 1070000u);
  assert(correction.correctionDeg() == 0 && correction.visionUpdates() == 0);
  assert(correction.appliedRateDps() == LaserHeadingCorrection::clockwise15RateDps);
}

static void compensatesCounterclockwise30ThroughRampAndBraking() {
  assert(selectLaserHeadingTrial(180.f, 1) == LaserHeadingTrial::Counterclockwise30);
  assert(selectLaserHeadingTrial(180.f, -1) == LaserHeadingTrial::None);
  assert(selectLaserHeadingTrial(360.f, 1) == LaserHeadingTrial::None);
  assert(selectLaserHeadingTrial(90.f, -1) == LaserHeadingTrial::Clockwise15);

  LaserHeadingCorrection correction;
  LaserSync laser;
  LaserSyncConfig config;
  float heading = -158.f;
  float residual = 0;
  float firstFlashDirection = 0;
  float finalSpinPhase = 0;
  uint32_t flashes = 0;
  const uint32_t startUs = 1500000;
  for (unsigned ms = 0; ms <= 118000; ++ms) {
    const uint32_t now = startUs + ms * 1000u;
    const float time = ms * .001f;
    const bool braking = time >= 100;
    const float rate = braking ? std::fmax(0.f, 180.f - (time - 100.f) * 10) : std::fmin(180.f, time * 10);
    heading = wrapDegrees(heading + rate * .001f);
    residual = wrapDegrees(residual - (2.65f / 180.f) * rate * .001f);
    const float direction = wrapDegrees(heading - residual + 53.f);
    const auto trial = braking ? LaserHeadingTrial::None : LaserHeadingTrial::Counterclockwise30;
    correction.update(trial, true, braking, rate, now);
    if (ms == 99999) finalSpinPhase = correction.correctionDeg();
    if (ms == 100000) {
      const float delta = wrapDegrees(correction.correctionDeg() - finalSpinPhase);
      assert(delta < 0 && delta > -.01f);
    }
    laser.update(LaserMode::PhasePulse, heading - correction.correctionDeg(),
                 rate - correction.appliedRateDps(), now, config);
    if (laser.pulseCount() == flashes) continue;
    flashes = laser.pulseCount();
    if (flashes == 1) firstFlashDirection = direction;
    assert(std::fabs(wrapDegrees(direction - firstFlashDirection)) < 4.f);
    if (!braking) {
      const uint32_t ageUs = 30000;
      auto pose = tagPose(direction - rate * .03f * (1 + 2.65f/180.f), now - ageUs);
      if (flashes % 5 == 0) pose.valid = false;
      correction.observeFlash(now, heading, rate, pose);
    }
  }
  assert(flashes > 49 && correction.visionUpdates() > 20);
  assert(correction.appliedRateDps() == 0);
  assert(std::fabs(wrapDegrees(correction.correctionDeg() - finalSpinPhase)) > 20);
  correction.update(LaserHeadingTrial::None, false, false, 0, startUs + 118001000u);
  assert(correction.correctionDeg() == 0 && correction.visionUpdates() == 0);
}

int main() {
  compensatesClockwiseDriftAcrossWrapAndOutage();
  holdsPhaseThroughStickChangesAndBraking();
  compensatesCounterclockwise30ThroughRampAndBraking();
}
