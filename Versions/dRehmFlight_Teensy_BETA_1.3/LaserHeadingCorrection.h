#pragma once

#include "FlightMath.h"
#include "OpenMVVision.h"
#include "TricopterConfig.h"

namespace tricopter {

enum class LaserHeadingTrial : uint8_t { None, Clockwise15, Counterclockwise30 };

inline LaserHeadingTrial selectLaserHeadingTrial(float configuredRateDps, float spinDemand) {
  if (std::fabs(configuredRateDps - 90.f) < .1f && spinDemand < -.9f)
    return LaserHeadingTrial::Clockwise15;
  if (std::fabs(configuredRateDps - 180.f) < .1f && spinDemand > 0)
    return LaserHeadingTrial::Counterclockwise30;
  return LaserHeadingTrial::None;
}

// The first usable AprilTag observation anchors the phase of the laser indicator.
// Later observations can trim the rate of phase correction across rotations.
class LaserHeadingCorrection {
 public:
  static constexpr float clockwise15RateDps = 1.39f;
  static constexpr float counterclockwise30RateDps = -2.69f;

  void update(LaserHeadingTrial trial, bool phasePulse, bool brakingOrAligning,
              float yawRateDps, uint32_t nowUs) {
    if (!phasePulse) {
      *this = LaserHeadingCorrection{};
      return;
    }
    if (trial != LaserHeadingTrial::None && trial != trial_) {
      *this = LaserHeadingCorrection{};
      trial_ = trial;
      rateDps_ = driftEstimateDps_ = trial == LaserHeadingTrial::Clockwise15 ?
          clockwise15RateDps : counterclockwise30RateDps;
      lastUpdateUs_ = nowUs;
    }
    const uint32_t elapsedUs = nowUs - lastUpdateUs_;
    lastUpdateUs_ = nowUs;
    appliedRateDps_ = 0;
    if (trial_ == LaserHeadingTrial::Counterclockwise30 && (trial == trial_ || brakingOrAligning)) {
      // The 30 RPM residual tracks cumulative rotation. Using measured rate
      // also covers the ramp and leaves the phase continuous during braking.
      appliedRateDps_ = rateDps_ * clamp(yawRateDps / 180.f, 0, 1.2f);
    } else if (trial == LaserHeadingTrial::Clockwise15) {
      appliedRateDps_ = rateDps_;
    }
    if (elapsedUs <= 20000u && appliedRateDps_ != 0)
      correctionDeg_ = wrapDegrees(correctionDeg_ + appliedRateDps_ * (elapsedUs * 1e-6f));
  }

  void observeFlash(uint32_t edgeUs, float headingDeg, float yawRateDps,
                    const OpenMVVisionPose &pose) {
    const uint32_t receiptAgeUs = edgeUs - pose.receivedUs;
    const bool fastTrial = trial_ == LaserHeadingTrial::Counterclockwise30;
    const bool visionRateQualified = fastTrial ? yawRateDps >= 155 && yawRateDps <= 205 :
        yawRateDps >= -110 && yawRateDps <= -65;
    if (appliedRateDps_ == 0 || !visionRateQualified ||
        !pose.valid || !pose.frameValid || pose.confidence < .075f || pose.tiltDeg > 20 ||
        receiptAgeUs > 150000u) return;

    // The OpenMV N6 quaternion is the unfiltered body-to-tag orientation as
    // published by finish_pose(). Project the same body +Y vector used for
    // imageYaw, avoiding the extra lag of the smoothed Euler channel.
    const float tagYaw = degrees * std::atan2(1 - 2*(pose.qx*pose.qx + pose.qz*pose.qz),
                                             2*(pose.qx*pose.qy - pose.qw*pose.qz));
    const float headingAtReceipt = headingDeg - yawRateDps * (receiptAgeUs * 1e-6f);
    const float residual = wrapDegrees(headingAtReceipt - tagYaw);
    if (!std::isfinite(residual)) return;
    if (!haveAnchor_ || pose.tagId != tagId_) {
      haveAnchor_ = true;
      tagId_ = pose.tagId;
      anchorOffsetDeg_ = wrapDegrees(residual - correctionDeg_);
      previousResidualDeg_ = residual;
      previousObservationUs_ = pose.receivedUs;
      return;
    }
    const uint32_t intervalUs = pose.receivedUs - previousObservationUs_;
    if (intervalUs < (fastTrial ? 1200000u : 2500000u)) return;
    const float observedRate = wrapDegrees(residual - previousResidualDeg_) / (intervalUs * 1e-6f);
    // An isolated pose jump cannot snap the indicator or update the filter.
    // Keep the prior estimate until another credible observation arrives.
    const float phaseError = wrapDegrees(residual - anchorOffsetDeg_ - correctionDeg_);
    if (std::fabs(observedRate) > (fastTrial ? 4.5f : 3.f) || std::fabs(phaseError) > 18) return;
    previousResidualDeg_ = residual;
    previousObservationUs_ = pose.receivedUs;
    if (fastTrial) {
      // At 30 RPM camera receipt jitter has more angular leverage. Keep a
      // calibrated baseline and let individual observations trim it slowly.
      const float desiredRate = counterclockwise30RateDps + clamp(.12f * phaseError, -.35f, .35f);
      rateDps_ += .25f * (desiredRate - rateDps_);
    } else {
      if (intervalUs <= 18000000u)
        driftEstimateDps_ += .25f * (observedRate - driftEstimateDps_);
      rateDps_ = clamp(driftEstimateDps_ + clamp(phaseError * .14f, -.6f, .6f), -3.f, 3.f);
    }
    ++visionUpdates_;
  }

  float correctionDeg() const { return correctionDeg_; }
  float appliedRateDps() const { return appliedRateDps_; }
  uint32_t visionUpdates() const { return visionUpdates_; }

 private:
  LaserHeadingTrial trial_ = LaserHeadingTrial::None;
  bool haveAnchor_ = false;
  uint8_t tagId_ = 255;
  uint32_t lastUpdateUs_ = 0, previousObservationUs_ = 0, visionUpdates_ = 0;
  float correctionDeg_ = 0, appliedRateDps_ = 0;
  float rateDps_ = 0, driftEstimateDps_ = 0;
  float anchorOffsetDeg_ = 0, previousResidualDeg_ = 0;
};

} // namespace tricopter
