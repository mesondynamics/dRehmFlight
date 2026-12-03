#pragma once

#include "OpenMVVision.h"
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
  // In vision lock the pilot sticks trim the captured tag-relative target
  // instead of directly commanding attitude/collective.
  float targetAdjustDeadband = .05f;
  float targetAdjustXYMps = .20f;
  float targetAdjustHeightMps = .12f;
  float maxTargetOffsetM = 1.0f;
  float maxTargetHeightOffsetM = .8f;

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
           std::isfinite(targetAdjustDeadband) && targetAdjustDeadband >= 0 &&
           targetAdjustDeadband <= .3f && std::isfinite(targetAdjustXYMps) &&
           targetAdjustXYMps >= 0 && targetAdjustXYMps <= 1 &&
           std::isfinite(targetAdjustHeightMps) && targetAdjustHeightMps >= 0 &&
           targetAdjustHeightMps <= 1 && std::isfinite(maxTargetOffsetM) &&
           maxTargetOffsetM >= 0 && maxTargetOffsetM <= 2 &&
           std::isfinite(maxTargetHeightOffsetM) &&
           maxTargetHeightOffsetM >= 0 && maxTargetHeightOffsetM <= 2;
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
  float baseThrottle = 0;
  float errorX = 0, errorY = 0, errorHeight = 0;
  uint32_t transitionCount = 0;
};

class VisionHoverController {
 public:
  void reset() {
    state_ = VisionHoverState::Disabled;
    lastSwitchHigh_ = lastContext_ = false;
    armingTime_ = validTime_ = recoverTime_ = 0;
    targetX_ = targetY_ = targetHeight_ = baseThrottle_ = 0;
    originX_ = originY_ = originHeight_ = 0;
    rollCorrection_ = pitchCorrection_ = throttleCorrection_ = 0;
    ++transitionCount_;
  }

  // Use this on a fault, throttle-cut, spin entry, or any explicit pilot abort.
  void abort() {
    const bool changed = state_ != VisionHoverState::Disabled ||
        armingTime_ != 0 || validTime_ != 0 ||
        rollCorrection_ != 0 || pitchCorrection_ != 0 || throttleCorrection_ != 0;
    state_ = VisionHoverState::Disabled;
    armingTime_ = validTime_ = recoverTime_ = 0;
    targetX_ = targetY_ = targetHeight_ = baseThrottle_ = 0;
    originX_ = originY_ = originHeight_ = 0;
    rollCorrection_ = pitchCorrection_ = throttleCorrection_ = 0;
    if (changed) ++transitionCount_;
  }

  // switchHigh is the CH7 three-position switch: high (up) selects QR vision
  // lock; middle/down abort the visual layer. It is a level, not a momentary
  // button, so releasing the switch immediately returns to self-stabilize.
  VisionHoverOutput update(const OpenMVVisionPose &rawPose, bool poseFresh,
                           uint32_t nowUs, bool switchHigh, bool armed,
                           bool normalMode, bool cut, bool fault,
                           bool spinRequested, float pilotThrottle,
                           float pilotRoll, float pilotPitch, float rollDeg,
                           float pitchDeg, float dt,
                           const VisionHoverConfig &cfg) {
    (void)nowUs;
    // The camera is body-mounted, so pitching/rolling moves the tag in the
    // image even when the aircraft has not translated. Project the measured
    // camera vector through the current attitude before using it as a
    // horizontal position error.
    const OpenMVVisionPose pose = leveledPose(rawPose, rollDeg, pitchDeg);
    VisionHoverOutput out{};
    out.state = state_;
    out.transitionCount = transitionCount_;
    out.poseFresh = poseFresh;
    const float step = std::isfinite(dt) && dt > 0 && dt <= .01f ? dt : .0005f;

    const bool context = cfg.enabled && cfg.valid() && armed && normalMode && !cut &&
                         !fault && !spinRequested && std::isfinite(pilotThrottle) &&
                         pilotThrottle >= .06f;
    const bool contextRising = context && !lastContext_;
    lastContext_ = context;
    if (!context) {
      lastSwitchHigh_ = switchHigh;
      abort();
      out.state = state_;
      out.transitionCount = transitionCount_;
      return out;
    }
    if (!switchHigh) {
      lastSwitchHigh_ = false;
      abort();
      out.state = state_;
      out.transitionCount = transitionCount_;
      return out;
    }
    const bool rising = (switchHigh && !lastSwitchHigh_) ||
                        (contextRising && switchHigh);
    lastSwitchHigh_ = switchHigh;

    if (rising) {
      recoverTime_ = 0;
      if (poseFresh) {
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

    // A brief tag dropout must not latch Lost until the pilot cycles CH7.
    // Re-enter Arming after a stable fresh pose, then capture the new
    // tag-relative position. Cancelled still requires an explicit switch cycle.
    if (state_ == VisionHoverState::Lost) {
      if (poseFresh && usablePose(pose, cfg)) {
        recoverTime_ += step;
        if (recoverTime_ >= cfg.validDwellSeconds) {
          state_ = VisionHoverState::Arming;
          armingTime_ = validTime_ = recoverTime_ = 0;
          ++transitionCount_;
        }
      } else {
        recoverTime_ = 0;
      }
    }

    if (state_ == VisionHoverState::Arming) {
      armingTime_ += step;
      if (poseFresh && usablePose(pose, cfg)) {
        validTime_ += step;
        if (validTime_ >= cfg.validDwellSeconds) {
          targetX_ = originX_ = pose.x;
          targetY_ = originY_ = pose.y;
          targetHeight_ = originHeight_ = pose.height;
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
        recoverTime_ = 0;
        clearCorrections();
        ++transitionCount_;
      }
    }

    if (state_ == VisionHoverState::Active) {
      if (!poseFresh || !usablePose(pose, cfg)) {
        state_ = VisionHoverState::Lost;
        recoverTime_ = 0;
        clearCorrections();
        ++transitionCount_;
      } else if (std::fabs(pose.x - targetX_) > cfg.maxPositionErrorM ||
                 std::fabs(pose.y - targetY_) > cfg.maxPositionErrorM ||
                 std::fabs(pose.height - targetHeight_) > cfg.maxPositionErrorM) {
        state_ = VisionHoverState::Cancelled;
        clearCorrections();
        ++transitionCount_;
      } else {
        // Tag-relative target trim. Body +roll (right) increases OpenMV X;
        // body +pitch (forward) decreases OpenMV Y. Throttle above the
        // captured hover throttle raises the target height.
        const float adjustRoll = deadband(pilotRoll, cfg.targetAdjustDeadband);
        const float adjustPitch = deadband(pilotPitch, cfg.targetAdjustDeadband);
        const float adjustHeight =
            deadband(pilotThrottle - baseThrottle_, cfg.targetAdjustDeadband);
        targetX_ = clamp(targetX_ + adjustRoll * cfg.targetAdjustXYMps * step,
                          originX_ - cfg.maxTargetOffsetM,
                          originX_ + cfg.maxTargetOffsetM);
        targetY_ = clamp(targetY_ - adjustPitch * cfg.targetAdjustXYMps * step,
                          originY_ - cfg.maxTargetOffsetM,
                          originY_ + cfg.maxTargetOffsetM);
        const float lowHeight =
            std::fmax(.10f, originHeight_ - cfg.maxTargetHeightOffsetM);
        targetHeight_ = clamp(
            targetHeight_ + adjustHeight * cfg.targetAdjustHeightMps * step,
            lowHeight, originHeight_ + cfg.maxTargetHeightOffsetM);

        const float errorX = pose.x - targetX_;
        const float errorY = pose.y - targetY_;
        const float errorHeight = targetHeight_ - pose.height;
        // Measured mounting at imageYaw=0:
        //   body +X (forward) -> OpenMV Y decreases
        //   body +Y (left)    -> OpenMV X decreases
        // Therefore +X error means the aircraft is right of target (correct
        // with left/negative roll), and +Y error means it is behind target
        // (correct with forward/positive pitch).
        const float requestedRoll = clamp(-errorX * cfg.rollGainPerM,
                                          -cfg.maxXYCorrection, cfg.maxXYCorrection);
        const float requestedPitch = clamp(errorY * cfg.pitchGainPerM,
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
        out.errorX = errorX;
        out.errorY = errorY;
        out.errorHeight = errorHeight;
      }
    }

    out.state = state_;
    out.active = state_ == VisionHoverState::Active;
    out.transitionCount = transitionCount_;
    out.targetX = targetX_;
    out.targetY = targetY_;
    out.targetHeight = targetHeight_;
    out.baseThrottle = baseThrottle_;
    out.rollCorrection = rollCorrection_;
    out.pitchCorrection = pitchCorrection_;
    out.throttleCorrection = throttleCorrection_;
    return out;
  }

  VisionHoverState state() const { return state_; }
  bool active() const { return state_ == VisionHoverState::Active; }
  float targetX() const { return targetX_; }
  float targetY() const { return targetY_; }
  float targetHeight() const { return targetHeight_; }

 private:
  static float clamp(float value, float low, float high) {
    return value < low ? low : (value > high ? high : value);
  }
  static float approach(float value, float target, float maxStep) {
    if (target > value + maxStep) return value + maxStep;
    if (target < value - maxStep) return value - maxStep;
    return target;
  }
  static OpenMVVisionPose leveledPose(const OpenMVVisionPose &pose,
                                      float rollDeg, float pitchDeg) {
    OpenMVVisionPose out = pose;
    if (!pose.valid || !std::isfinite(rollDeg) || !std::isfinite(pitchDeg))
      return out;
    constexpr float degToRad = .017453292519943295f;
    const float roll = rollDeg * degToRad;
    const float pitch = -pitchDeg * degToRad; // logged pitch positive is nose-up
    const float z = std::isfinite(pose.z) && pose.z > .01f ? pose.z : pose.height;
    const float cr = std::cos(roll), sr = std::sin(roll);
    const float cp = std::cos(pitch), sp = std::sin(pitch);
    out.x = pose.x * cr + z * sr;
    out.y = pose.y * cp + pose.x * sr * sp - z * cr * sp;
    return out;
  }
  static float deadband(float value, float width) {
    if (value > width) return (value - width) / (1 - width);
    if (value < -width) return (value + width) / (1 - width);
    return 0;
  }
  static bool usablePose(const OpenMVVisionPose &pose, const VisionHoverConfig &cfg) {
    return pose.frameValid && pose.valid && std::isfinite(pose.tiltDeg) &&
           std::fabs(pose.tiltDeg) <= cfg.maxTiltDeg &&
           pose.confidence >= cfg.minConfidence && pose.height > .05f;
  }
  void clearCorrections() {
    rollCorrection_ = pitchCorrection_ = throttleCorrection_ = 0;
  }

  VisionHoverState state_ = VisionHoverState::Disabled;
  bool lastSwitchHigh_ = false;
  bool lastContext_ = false;
  float armingTime_ = 0, validTime_ = 0, recoverTime_ = 0;
  float targetX_ = 0, targetY_ = 0, targetHeight_ = 0, baseThrottle_ = 0;
  float originX_ = 0, originY_ = 0, originHeight_ = 0;
  float rollCorrection_ = 0, pitchCorrection_ = 0, throttleCorrection_ = 0;
  uint32_t transitionCount_ = 0;
};

}  // namespace tricopter
