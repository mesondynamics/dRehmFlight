#pragma once

#include "OpenMVVision.h"
#include "FlightMath.h"
#include <cmath>
#include <cstdint>

namespace tricopter {

struct VisionHoverConfig {
  bool enabled = false;
  float minConfidence = .10f;
  float validDwellSeconds = .30f;
  float maxAgeSeconds = .12f;
  float rollGainPerM = 4.0f;
  float pitchGainPerM = 4.0f;
  float heightGainPerM = 1.5f;
  float maxXYCorrection = .20f;
  float maxHeightCorrection = .12f;
  float maxTiltDeg = 15.0f;
  float maxPositionErrorM = .35f;
  float commandSlewPerSecond = 1.5f;
  // Tag-relative heading hold. imageYawDeg is the OpenMV image-right angle in
  // the tag plane; positive is CCW/left, matching the flight-controller yaw
  // convention. Gains are compile-time defaults for the first v23 test.
  float yawGainPerSecond = 1.0f;
  float maxYawRateDps = 15.0f;
  float maxYawErrorDeg = 45.0f;
  float yawSlewDps2 = 20.0f;

  bool valid() const {
    return std::isfinite(minConfidence) && minConfidence >= 0 && minConfidence <= 1 &&
           std::isfinite(validDwellSeconds) && validDwellSeconds >= .05f &&
           validDwellSeconds <= 3 && std::isfinite(maxAgeSeconds) &&
           maxAgeSeconds >= .04f && maxAgeSeconds <= .5f &&
           std::isfinite(rollGainPerM) && rollGainPerM >= 0 && rollGainPerM <= 20 &&
           std::isfinite(pitchGainPerM) && pitchGainPerM >= 0 && pitchGainPerM <= 20 &&
           std::isfinite(heightGainPerM) && heightGainPerM >= 0 && heightGainPerM <= 10 &&
           std::isfinite(maxXYCorrection) && maxXYCorrection >= .02f &&
           maxXYCorrection <= .6f && std::isfinite(maxHeightCorrection) &&
           maxHeightCorrection >= .01f && maxHeightCorrection <= .3f &&
           std::isfinite(maxTiltDeg) && maxTiltDeg >= 1 && maxTiltDeg <= 45 &&
           std::isfinite(maxPositionErrorM) && maxPositionErrorM >= .05f &&
           maxPositionErrorM <= 2 && std::isfinite(commandSlewPerSecond) &&
           commandSlewPerSecond > 0 && commandSlewPerSecond <= 10 &&
           std::isfinite(yawGainPerSecond) && yawGainPerSecond >= 0 &&
           yawGainPerSecond <= 10 && std::isfinite(maxYawRateDps) &&
           maxYawRateDps > 0 && maxYawRateDps <= 45 &&
           std::isfinite(maxYawErrorDeg) && maxYawErrorDeg >= 5 &&
           maxYawErrorDeg <= 90 && std::isfinite(yawSlewDps2) &&
           yawSlewDps2 > 0 && yawSlewDps2 <= 90;
  }
};

enum class VisionHoverState : uint8_t {
  Disabled = 0,
  Arming = 1,
  Active = 2,
  Lost = 3,
  Cancelled = 4,
};

struct VisionHoverOutput {
  VisionHoverState state = VisionHoverState::Disabled;
  bool active = false;
  bool justCaptured = false;
  bool poseFresh = false;
  float rollCorrection = 0;
  float pitchCorrection = 0;
  float throttleCorrection = 0;
  float targetX = 0, targetY = 0, targetHeight = 0;
  float errorX = 0, errorY = 0, errorHeight = 0;
  float targetYawDeg = 0, errorYawDeg = 0, yawRateDps = 0;
  bool yawActive = false;
  uint32_t transitionCount = 0;
};

class VisionHoverController {
 public:
  void reset() {
    state_ = VisionHoverState::Disabled;
    lastButtonHigh_ = false;
    armingTime_ = validTime_ = 0;
    targetX_ = targetY_ = targetHeight_ = baseThrottle_ = 0;
    targetYawDeg_ = yawRate_ = 0;
    rollCorrection_ = pitchCorrection_ = throttleCorrection_ = 0;
    ++transitionCount_;
  }

  // Use this on a fault, throttle-cut, spin entry, or any explicit pilot abort.
  void abort() {
    const bool changed = state_ != VisionHoverState::Disabled ||
        armingTime_ != 0 || validTime_ != 0 || yawRate_ != 0 ||
        rollCorrection_ != 0 || pitchCorrection_ != 0 || throttleCorrection_ != 0;
    state_ = VisionHoverState::Disabled;
    armingTime_ = validTime_ = 0;
    rollCorrection_ = pitchCorrection_ = throttleCorrection_ = 0;
    yawRate_ = 0;
    if (changed) ++transitionCount_;
  }

  VisionHoverOutput update(const OpenMVVisionPose &pose, bool poseFresh,
                           uint32_t nowUs, bool buttonHigh, bool armed,
                           bool normalMode, bool cut, bool fault,
                           bool spinRequested, float pilotThrottle,
                           float pilotRoll, float pilotPitch, float pilotYaw,
                           float dt, const VisionHoverConfig &cfg) {
    (void)nowUs;
    VisionHoverOutput out{};
    out.state = state_;
    out.transitionCount = transitionCount_;
    out.poseFresh = poseFresh;
    const float step = std::isfinite(dt) && dt > 0 && dt <= .01f ? dt : .0005f;
    const bool rising = buttonHigh && !lastButtonHigh_;
    lastButtonHigh_ = buttonHigh;

    const bool context = cfg.enabled && cfg.valid() && armed && normalMode && !cut &&
                         !fault && !spinRequested && std::isfinite(pilotThrottle) &&
                         std::isfinite(pilotYaw) && pilotThrottle >= .06f;
    if (!context) {
      abort();
      out.state = state_;
      out.transitionCount = transitionCount_;
      return out;
    }

    if (rising) {
      if (state_ == VisionHoverState::Active) {
        state_ = VisionHoverState::Cancelled;
        clearCorrections();
        ++transitionCount_;
      } else if (poseFresh) {
        state_ = VisionHoverState::Arming;
        armingTime_ = validTime_ = 0;
        ++transitionCount_;
      } else {
        state_ = VisionHoverState::Lost;
        clearCorrections();
        ++transitionCount_;
      }
    }

    if (state_ == VisionHoverState::Cancelled || state_ == VisionHoverState::Lost)
      clearCorrections();

    if (state_ == VisionHoverState::Arming) {
      armingTime_ += step;
      if (poseFresh && usablePose(pose, cfg)) {
        validTime_ += step;
        if (validTime_ >= cfg.validDwellSeconds) {
          targetX_ = pose.x;
          targetY_ = pose.y;
          targetHeight_ = pose.height;
          targetYawDeg_ = pose.imageYawDeg;
          baseThrottle_ = pilotThrottle;
          state_ = VisionHoverState::Active;
          clearCorrections();
          ++transitionCount_;
          out.justCaptured = true;
        }
      } else {
        validTime_ = 0;
      }
      if (armingTime_ > cfg.validDwellSeconds * 4.0f + .5f) {
        state_ = VisionHoverState::Lost;
        clearCorrections();
        ++transitionCount_;
      }
    }

    if (state_ == VisionHoverState::Active) {
      if (!poseFresh || !usablePose(pose, cfg)) {
        state_ = VisionHoverState::Lost;
        clearCorrections();
        ++transitionCount_;
      } else if (std::fabs(pilotRoll) > .25f || std::fabs(pilotPitch) > .25f ||
                 std::fabs(pilotYaw) > .25f ||
                 std::fabs(pilotThrottle - baseThrottle_) > .20f ||
                 std::fabs(pose.x - targetX_) > cfg.maxPositionErrorM ||
                 std::fabs(pose.y - targetY_) > cfg.maxPositionErrorM ||
                 std::fabs(pose.height - targetHeight_) > cfg.maxPositionErrorM) {
        state_ = VisionHoverState::Cancelled;
        clearCorrections();
        ++transitionCount_;
      } else {
        const float errorX = pose.x - targetX_;
        const float errorY = pose.y - targetY_;
        const float errorHeight = targetHeight_ - pose.height;
        // imageYawDeg is the projected image-right angle in the tag plane.
        // Positive imageYaw is CCW/left, so target-current is the correction
        // direction expected by the flight controller's positive-yaw loop.
        const float errorYaw = wrapDegrees(targetYawDeg_ - pose.imageYawDeg);
        const float requestedYawRate = clamp(
            clamp(errorYaw, -cfg.maxYawErrorDeg, cfg.maxYawErrorDeg) *
                cfg.yawGainPerSecond,
            -cfg.maxYawRateDps, cfg.maxYawRateDps);
        const float requestedRoll = clamp(errorX * cfg.rollGainPerM,
                                          -cfg.maxXYCorrection, cfg.maxXYCorrection);
        // The OpenMV frame is image-right/image-down. With the documented
        // forward-facing top of the image, image-down is body-backward, so a
        // positive y error requires a negative pitch command.
        const float requestedPitch = clamp(-errorY * cfg.pitchGainPerM,
                                           -cfg.maxXYCorrection, cfg.maxXYCorrection);
        const float requestedThrottle = clamp(errorHeight * cfg.heightGainPerM,
                                              -cfg.maxHeightCorrection,
                                              cfg.maxHeightCorrection);
        rollCorrection_ = approach(rollCorrection_, requestedRoll,
                                    cfg.commandSlewPerSecond * step);
        pitchCorrection_ = approach(pitchCorrection_, requestedPitch,
                                     cfg.commandSlewPerSecond * step);
        throttleCorrection_ = approach(throttleCorrection_, requestedThrottle,
                                       cfg.commandSlewPerSecond * step);
        yawRate_ = approach(yawRate_, requestedYawRate, cfg.yawSlewDps2 * step);
        out.errorX = errorX;
        out.errorY = errorY;
        out.errorHeight = errorHeight;
        out.errorYawDeg = errorYaw;
      }
    }

    out.state = state_;
    out.active = state_ == VisionHoverState::Active;
    out.transitionCount = transitionCount_;
    out.targetX = targetX_;
    out.targetY = targetY_;
    out.targetHeight = targetHeight_;
    out.rollCorrection = rollCorrection_;
    out.pitchCorrection = pitchCorrection_;
    out.throttleCorrection = throttleCorrection_;
    out.targetYawDeg = targetYawDeg_;
    out.yawRateDps = yawRate_;
    out.yawActive = out.active;
    return out;
  }

  VisionHoverState state() const { return state_; }
  bool active() const { return state_ == VisionHoverState::Active; }
  float targetX() const { return targetX_; }
  float targetY() const { return targetY_; }
  float targetHeight() const { return targetHeight_; }
  float targetYawDeg() const { return targetYawDeg_; }

 private:
  static float clamp(float value, float low, float high) {
    return value < low ? low : (value > high ? high : value);
  }
  static float approach(float value, float target, float maxStep) {
    if (target > value + maxStep) return value + maxStep;
    if (target < value - maxStep) return value - maxStep;
    return target;
  }
  static bool usablePose(const OpenMVVisionPose &pose, const VisionHoverConfig &cfg) {
    return pose.frameValid && pose.valid && std::isfinite(pose.tiltDeg) &&
           std::fabs(pose.tiltDeg) <= cfg.maxTiltDeg &&
           pose.confidence >= cfg.minConfidence && pose.height > .05f;
  }
  void clearCorrections() {
    rollCorrection_ = pitchCorrection_ = throttleCorrection_ = yawRate_ = 0;
  }

  VisionHoverState state_ = VisionHoverState::Disabled;
  bool lastButtonHigh_ = false;
  float armingTime_ = 0, validTime_ = 0;
  float targetX_ = 0, targetY_ = 0, targetHeight_ = 0, baseThrottle_ = 0;
  float targetYawDeg_ = 0, yawRate_ = 0;
  float rollCorrection_ = 0, pitchCorrection_ = 0, throttleCorrection_ = 0;
  uint32_t transitionCount_ = 0;
};

}  // namespace tricopter
