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
  // Cascaded position -> velocity controller, following the same structure
  // as mature flight stacks: position error creates a velocity target, and
  // the filtered vision velocity forms the inner velocity loop.
  float maxVelocityMps = .35f;
  float velocityGain = 1.5f;
  float velocityFilterHz = 3.0f;
  // Height H is camera-to-tag distance: climbing decreases H. Use a
  // climb-rate inner loop instead of a bare height P term.
  float maxClimbRateMps = .20f;
  float climbRateGain = .6f;
  float heightVelocityFilterHz = 2.0f;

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
           maxTargetHeightOffsetM >= 0 && maxTargetHeightOffsetM <= 2 &&
           std::isfinite(maxVelocityMps) && maxVelocityMps > 0 &&
           maxVelocityMps <= 1 && std::isfinite(velocityGain) &&
           velocityGain >= 0 && velocityGain <= 10 &&
           std::isfinite(velocityFilterHz) && velocityFilterHz >= .5f &&
           velocityFilterHz <= 20 && std::isfinite(maxClimbRateMps) &&
           maxClimbRateMps > 0 && maxClimbRateMps <= 1 &&
           std::isfinite(climbRateGain) && climbRateGain >= 0 &&
           climbRateGain <= 10 && std::isfinite(heightVelocityFilterHz) &&
           heightVelocityFilterHz >= .5f && heightVelocityFilterHz <= 20;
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
  float velocityX = 0, velocityY = 0;
  float heightVelocity = 0;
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
    velocityX_ = velocityY_ = 0;
    heightVelocity_ = 0;
    haveVelocity_ = false;
    captureOnArm_ = true;
    targetYaw_ = 0;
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
    velocityX_ = velocityY_ = 0;
    heightVelocity_ = 0;
    haveVelocity_ = false;
    captureOnArm_ = true;
    targetYaw_ = 0;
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
                           float pitchDeg, float yawDeg, float dt,
                           const VisionHoverConfig &cfg) {
    (void)nowUs;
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
    // Only touch the camera pose after normal-mode/CH7/armed checks pass, so
    // S1 spin and manual modes cannot even consume QR data for the visual
    // layer.
    const OpenMVVisionPose pose = leveledPose(rawPose, rollDeg, pitchDeg);
    const bool rising = (switchHigh && !lastSwitchHigh_) ||
                        (contextRising && switchHigh);
    lastSwitchHigh_ = switchHigh;

    if (rising) {
      recoverTime_ = 0;
      captureOnArm_ = true;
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
          captureOnArm_ = false; // resume the original target, do not chase a new one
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
          if (captureOnArm_) {
            targetX_ = originX_ = pose.x;
            targetY_ = originY_ = pose.y;
            targetHeight_ = originHeight_ = pose.height;
            targetYaw_ = yawDeg;
            out.justCaptured = true;
          }
          baseThrottle_ = pilotThrottle;
          resetVelocity(pose, nowUs);
          state_ = VisionHoverState::Active;
          clearCorrections();
          ++transitionCount_;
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

    float displayTargetX = targetX_, displayTargetY = targetY_;
    if (state_ == VisionHoverState::Active) {
      // The target is stored in the capture-frame. Rotate it into the current
      // heading before forming the error, so yaw motion does not rotate a
      // fixed tag-relative position into a circular orbit.
      float dyawDeg = yawDeg - targetYaw_;
      if (dyawDeg > 180) dyawDeg -= 360;
      if (dyawDeg < -180) dyawDeg += 360;
      const float dyaw = dyawDeg * .017453292519943295f;
      const float cy = std::cos(dyaw), sy = std::sin(dyaw);
      float targetX = targetX_ * cy - targetY_ * sy;
      float targetY = targetX_ * sy + targetY_ * cy;

      if (!poseFresh || !usablePose(pose, cfg)) {
        state_ = VisionHoverState::Lost;
        recoverTime_ = 0;
        clearCorrections();
        ++transitionCount_;
      } else if (std::fabs(pose.x - targetX) > cfg.maxPositionErrorM ||
                 std::fabs(pose.y - targetY) > cfg.maxPositionErrorM ||
                 std::fabs(pose.height - targetHeight_) > cfg.maxPositionErrorM) {
        state_ = VisionHoverState::Cancelled;
        clearCorrections();
        ++transitionCount_;
      } else {
        updateVelocity(pose, nowUs, cfg);
        // Tag-relative target trim. Body +roll (right) increases OpenMV X;
        // body +pitch (forward) decreases OpenMV Y. Throttle above the
        // captured hover throttle raises the target height.
        const float adjustRoll = deadband(pilotRoll, cfg.targetAdjustDeadband);
        const float adjustPitch = deadband(pilotPitch, cfg.targetAdjustDeadband);
        const float adjustHeight =
            deadband(pilotThrottle - baseThrottle_, cfg.targetAdjustDeadband);
        targetX += adjustRoll * cfg.targetAdjustXYMps * step;
        targetY -= adjustPitch * cfg.targetAdjustXYMps * step;
        // Convert the trimmed current-frame target back to the capture frame
        // and apply the offset limits there.
        const float captureX = targetX * cy + targetY * sy;
        const float captureY = -targetX * sy + targetY * cy;
        targetX_ = clamp(captureX, originX_ - cfg.maxTargetOffsetM,
                         originX_ + cfg.maxTargetOffsetM);
        targetY_ = clamp(captureY, originY_ - cfg.maxTargetOffsetM,
                         originY_ + cfg.maxTargetOffsetM);
        targetX = targetX_ * cy - targetY_ * sy;
        targetY = targetX_ * sy + targetY_ * cy;
        const float lowHeight =
            std::fmax(.10f, originHeight_ - cfg.maxTargetHeightOffsetM);
        targetHeight_ = clamp(
            targetHeight_ - adjustHeight * cfg.targetAdjustHeightMps * step,
            lowHeight, originHeight_ + cfg.maxTargetHeightOffsetM);
        displayTargetX = targetX;
        displayTargetY = targetY;

        const float errorX = pose.x - targetX;
        const float errorY = pose.y - targetY;
        // H is distance to the tag plane: positive error means the aircraft is
        // below the target and needs to climb.
        const float errorHeight = pose.height - targetHeight_;
        // Measured mounting at imageYaw=0:
        //   body +X (forward) -> OpenMV Y decreases
        //   body +Y (left)    -> OpenMV X decreases
        // Therefore +X error means the aircraft is right of target (correct
        // with left/negative roll), and +Y error means it is behind target
        // (correct with forward/positive pitch).
        // Position P creates a velocity target; the filtered vision velocity
        // closes the inner loop. The existing per-metre gains are scaled by
        // .2 so their tuned 4.0 default maps to a 0.8/s position gain.
        const float targetVelX = clamp(
            -errorX * (cfg.rollGainPerM * .2f),
            -cfg.maxVelocityMps, cfg.maxVelocityMps);
        const float targetVelY = clamp(
            -errorY * (cfg.pitchGainPerM * .2f),
            -cfg.maxVelocityMps, cfg.maxVelocityMps);
        const float requestedRoll = clamp(
            (targetVelX - velocityX_) * cfg.velocityGain,
            -cfg.maxXYCorrection, cfg.maxXYCorrection);
        const float requestedPitch = clamp(
            -(targetVelY - velocityY_) * cfg.velocityGain,
            -cfg.maxXYCorrection, cfg.maxXYCorrection);
        const float targetClimb = clamp(
            errorHeight * cfg.heightGainPerM,
            -cfg.maxClimbRateMps, cfg.maxClimbRateMps);
        const float measuredClimb = -heightVelocity_;
        const float requestedThrottle = clamp(
            (targetClimb - measuredClimb) * cfg.climbRateGain,
            -cfg.maxHeightCorrection, cfg.maxHeightCorrection);
        rollCorrection_ = approach(rollCorrection_, requestedRoll,
                                    cfg.commandSlewPerSecond * step);
        pitchCorrection_ = approach(pitchCorrection_, requestedPitch,
                                     cfg.commandSlewPerSecond * step);
        throttleCorrection_ = approach(throttleCorrection_, requestedThrottle,
                                       cfg.commandSlewPerSecond * step);
        out.errorX = errorX;
        out.errorY = errorY;
        out.errorHeight = errorHeight;
        out.velocityX = velocityX_;
        out.velocityY = velocityY_;
        out.heightVelocity = heightVelocity_;
      }
    }

    out.state = state_;
    out.active = state_ == VisionHoverState::Active;
    out.transitionCount = transitionCount_;
    out.targetX = displayTargetX;
    out.targetY = displayTargetY;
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
  void resetVelocity(const OpenMVVisionPose &pose, uint32_t nowUs) {
    velocityX_ = velocityY_ = 0;
    heightVelocity_ = 0;
    lastVisionX_ = pose.x;
    lastVisionY_ = pose.y;
    lastVisionHeight_ = pose.height;
    lastVisionUs_ = pose.receivedUs ? pose.receivedUs : nowUs;
    haveVelocity_ = true;
  }
  void updateVelocity(const OpenMVVisionPose &pose, uint32_t nowUs,
                      const VisionHoverConfig &cfg) {
    const uint32_t stamp = pose.receivedUs ? pose.receivedUs : nowUs;
    if (!haveVelocity_) {
      resetVelocity(pose, nowUs);
      return;
    }
    if (stamp == lastVisionUs_) return;
    const float dt = (stamp - lastVisionUs_) * .000001f;
    if (!(dt > .005f && dt < .2f)) {
      resetVelocity(pose, nowUs);
      return;
    }
    const float rawX = (pose.x - lastVisionX_) / dt;
    const float rawY = (pose.y - lastVisionY_) / dt;
    const float rawH = (pose.height - lastVisionHeight_) / dt;
    const float alpha = clamp(6.283185307f * cfg.velocityFilterHz * dt, 0, 1);
    const float alphaH =
        clamp(6.283185307f * cfg.heightVelocityFilterHz * dt, 0, 1);
    velocityX_ += alpha * (rawX - velocityX_);
    velocityY_ += alpha * (rawY - velocityY_);
    heightVelocity_ += alphaH * (rawH - heightVelocity_);
    lastVisionX_ = pose.x;
    lastVisionY_ = pose.y;
    lastVisionHeight_ = pose.height;
    lastVisionUs_ = stamp;
  }
  static OpenMVVisionPose leveledPose(const OpenMVVisionPose &pose,
                                      float rollDeg, float pitchDeg) {
    OpenMVVisionPose out = pose;
    if (!pose.valid || !std::isfinite(rollDeg) || !std::isfinite(pitchDeg))
      return out;
    constexpr float degToRad = .017453292519943295f;
    const float roll = rollDeg * degToRad;
    const float pitch = pitchDeg * degToRad; // logged pitch positive is nose-down/forward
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
  float targetYaw_ = 0;
  float velocityX_ = 0, velocityY_ = 0;
  float lastVisionX_ = 0, lastVisionY_ = 0, lastVisionHeight_ = 0;
  float heightVelocity_ = 0;
  uint32_t lastVisionUs_ = 0;
  bool haveVelocity_ = false;
  bool captureOnArm_ = true;
  float rollCorrection_ = 0, pitchCorrection_ = 0, throttleCorrection_ = 0;
  uint32_t transitionCount_ = 0;
};

}  // namespace tricopter
