#pragma once
#include "TricopterDynamics.h"
#include "LaserSync.h"
#include "YawServoControl.h"
#include "SpinSupervisor.h"
#include "LevelAlignment.h"
#include "DShotProtocol.h"
#include "VisionHover.h"

namespace tricopter {
struct NormalYawConfig {
  DynamicsModel model{};
  SpinDynamicsModel spin{};
  LaserSyncConfig laser{};
  AttitudeReferenceConfig reference{};
  SpinSafetyConfig safety{};
  LevelAlignment level{};
  float rollKp=.2f, rollKi=.3f, rollKd=.05f;
  float pitchKp=.2f, pitchKi=.3f, pitchKd=.05f;
  float spinRateKp=1.5f, spinRateKi=.4f, gyroFeedforwardScale=1;
  bool laserEnabled=false;
  bool flightEnabled=false, spinEnabled=false, ready=false, spinReady=false;
  bool initialModelEnabled=false; // Same dynamics path, explicitly provisional physical parameters.
  bool tiltMappingReady[3]{}; // Cached on parameter changes; independent of thrust/inertia readiness.
  float headingKp=1.5f, rateKp=4, rateKi=1.5f;
  float maxRateDps=30, maxAccelDps2=60, rateFilterHz=12, maxHeadingError=45;
  float antiWindupGain=2, servoSlew=60, servoLag=.08f, integralLimit=2, damping=0;
  float motorLag=.04f;
  float cyclicLeadScale=0; // Spin-only transverse motor-lag inverse; ordinary path unchanged.
  // Spin-only scale for the x/y gyroscopic coupling. Keeping it separate from
  // yaw coupling makes the transverse A/B experiment physically interpretable.
  float transverseGyroFeedforwardScale=1;
  // Separately scale the phase lead applied to the attitude-loop transverse
  // demand. 1 preserves the tested path; 0 removes only this lead, while the
  // gyroscopic compensation path remains independently controlled above.
  float transverseFeedbackLeadScale=1;
  float transverseGyroDynamicLeadBlend=0; // Blend from cyclic to measured-vector phase lead.
  // Vision position hold is a separate ordinary-mode layer. It never feeds
  // the spin/braking/aligning path. Disabled by default until the camera
  // extrinsics and the CH7 SG switch are verified on the bench.
  VisionHoverConfig vision{};
};
struct NormalYawOutput {
  MotorMix motors{};
  float servoDeg=90, headingTarget=0, rateTarget=0, rateFiltered=0;
  float torqueRequested=0, torqueEstimated=0, residual=0, integral=0;
  float thrust[3]{}, tilt[3]{}, lift=0, liftScale=1, attitudeScale=1;
  float servoEstimated=servoCenterDeg;
  float torqueFeedforward=0, rateAcceleration=0;
  Vec3 torqueTarget{}, torqueAchieved{}, couplingTorque{};
  // Exposed for waveform diagnostics: the attitude-loop transverse demand
  // before spin gyro coupling or cyclic phase lead is applied.
  Vec3 nominalTransverse{}, transverseGyro{};
  bool active=false, limited=false, yawAuthorityLimited=false, fault=false;
};

struct YawControlRequest {
  bool rateMode=false; // Spin / Braking / Aligning. Never reset on mode change.
  float rateTargetDps=0;
  Quaternion attitude{1,0,0,0};
  Vec3 gyroDps{0,0,0}; // FLU rates, same signs as public pilotGyro.
};

class NormalYawControl {
 public:
  void reset(float heading=0) {
    active_=hadStick_=wasRateMode_=fault_=false; headingTarget_=heading;
    targetRate_=rate_=integral_=allocationTime_=blockedYawResidual_=0;
    servo_=estimatedServo_=servoCenterDeg; allocation_={};
    gyroLeadInitialized_=false;
    for (float &t : estimatedThrust_) t=0;
  }
  bool faulted() const { return fault_; }
  NormalYawOutput step(const NormalYawConfig &c,MotorMix nominal,float heading,
                       float headingRate,float stick,float dt,bool active) {
    return step(c,nominal,heading,headingRate,stick,dt,active,YawControlRequest{});
  }
  NormalYawOutput step(const NormalYawConfig &c,MotorMix nominal,float heading,
                       float headingRate,float stick,float dt,bool active,
                       YawControlRequest request) {
    NormalYawOutput out{}; out.motors=nominal; out.headingTarget=heading;
    // The bench midpoint is not the measured vertical thrust direction. Use
    // the inverse calibrated rear-rotor map; do not hardcode a logical trim.
    if (!active) {
      reset(heading);
      if (c.tiltMappingReady[2]) servo_=estimatedServo_=servoForTilt(c.model.rotor[2],0);
      out.servoDeg=servo_; out.servoEstimated=estimatedServo_;
      return out;
    }
    if (!c.ready || !std::isfinite(dt) || dt<=0 || dt>.01f ||
        !std::isfinite(heading) || !std::isfinite(headingRate) || !std::isfinite(stick) ||
        !std::isfinite(nominal.m2) || !std::isfinite(nominal.m4) || !std::isfinite(nominal.m3) ||
        (request.rateMode && (!std::isfinite(request.rateTargetDps) ||
         !request.gyroDps.finite() || !request.attitude.normalize()))) {
      fault_=true; out.fault=true; return out;
    }
    const bool justActivated=!active_;
    if (justActivated) {
      reset(heading); rate_=headingRate; active_=true; allocationTime_=.005f;
      servo_=estimatedServo_=servoForTilt(c.model.rotor[2],0);
      // The first allocation below may remap normalized mixer commands through
      // a calibrated common reference curve. Do not seed the yaw residual from
      // the pre-allocation per-rotor interpretation; the first output is the
      // authoritative model-consistent command.
      for (float &t : estimatedThrust_) t=0;
    }
    if (fault_) { out.fault=true; return out; }
    rate_+=lowpassAlpha(c.rateFilterHz,dt)*(headingRate-rate_);
    const bool moving=std::fabs(stick)>0;
    if (request.rateMode) {
      headingTarget_=heading; // heading hold cannot oppose continuous self-spin
    } else if (wasRateMode_) {
      headingTarget_=wrapDegrees(heading+clamp(rate_*std::fabs(rate_)/(2*c.maxAccelDps2),
                                              -c.maxHeadingError,c.maxHeadingError));
    } else if (moving) {
      headingTarget_=wrapDegrees(headingTarget_+stick*c.maxRateDps*dt);
      headingTarget_=wrapDegrees(heading+clamp(wrapDegrees(headingTarget_-heading),
                                              -c.maxHeadingError,c.maxHeadingError));
    } else if (hadStick_) {
      // Capture an attainable stopping heading once at stick release.
      const float stop=clamp(rate_*std::fabs(rate_)/(2*c.maxAccelDps2),
                             -c.maxHeadingError,c.maxHeadingError);
      headingTarget_=wrapDegrees(heading+stop);
    }
    hadStick_=moving && !request.rateMode;
    wasRateMode_=request.rateMode;
    const float errorHeading=clamp(wrapDegrees(headingTarget_-heading),
                                    -c.maxHeadingError,c.maxHeadingError);
    const float desiredRate=request.rateMode ?
        clamp(request.rateTargetDps,-c.spin.maxRateDps,c.spin.maxRateDps) :
        clamp(stick*c.maxRateDps+c.headingKp*errorHeading,-c.maxRateDps,c.maxRateDps);
    const float previousTargetRate=targetRate_;
    targetRate_=approach(targetRate_,desiredRate,
                        (request.rateMode ? c.spin.maxAccelDps2 : c.maxAccelDps2)*dt);
    const float targetAcceleration=(targetRate_-previousTargetRate)*radians/dt;
    const float rateError=(targetRate_-rate_)*radians;
    const float rateKp=request.rateMode ? c.spinRateKp : c.rateKp;
    const float rateKi=request.rateMode ? c.spinRateKi : c.rateKi;
    const float integralBeforeStep=integral_;
    const float proposed=clamp(integral_+rateKi*rateError*dt,-c.integralLimit,c.integralLimit);
    // CycloneControl's legacy collective/roll/pitch mix is expressed in
    // normalized command space. With independently calibrated rotor curves,
    // interpreting each command directly through its own curve would turn a
    // pure collective request into a persistent attitude torque. Convert the
    // abstract command through the mean calibrated thrust curve first; the
    // physical allocator below then realizes that target with the individual
    // rotor curves. Keep the uniform-curve branch in the exact original
    // operation order so an uncalibrated/provisional model has no numerical
    // change from this calibration-aware path.
    const float abstractCommands[3]={nominal.m2,nominal.m4,nominal.m3};
    bool uniformCurves=true;
    for (unsigned r=1;r<3 && uniformCurves;++r)
      for (unsigned j=0;j<thrustPoints;++j)
        if (c.model.rotor[r].thrustN[j]!=c.model.rotor[0].thrustN[j]) {
          uniformCurves=false;
          break;
        }
    float t[3]{};
    if (uniformCurves) {
      // Preserve the legacy per-command conversion exactly for the common
      // model; only calibrated asymmetry takes the reference-curve path.
      t[0]=motorThrust(c.model.rotor[0],abstractCommands[0]);
      t[1]=motorThrust(c.model.rotor[1],abstractCommands[1]);
      t[2]=motorThrust(c.model.rotor[2],abstractCommands[2]);
    } else {
      for (unsigned i=0;i<3;++i) {
        float referenceThrust=0;
        for (unsigned r=0;r<3;++r)
          referenceThrust+=motorThrust(c.model.rotor[r],abstractCommands[i]);
        t[i]=referenceThrust/3;
      }
    }
    Vec3 target{};
    for (unsigned i=0;i<3;++i) {
      target.x+=t[i]; target.y+=c.model.rotor[i].position.y*t[i];
      target.z-=c.model.rotor[i].position.x*t[i];
    }
    const Vec3 nominalTransverse{target.y,target.z,0};
    float effectiveInertia=c.model.izz;
    float feedforward=0;
    Vec3 coupling{0,0,0};
    float torque=c.model.izz*(rateKp*rateError+proposed)+c.damping*rate_*radians;
    if (request.rateMode) {
      const Vec3 inertia=c.model.inertia(), omega=request.gyroDps*radians;
      const Vec3 gyro=gyroscopicTorque(inertia,omega);
      // The z component participates in heading-rate feedforward. The x/y
      // components act on the fast transverse attitude loop and must be
      // independently sweepable; otherwise a single A/B change also changes
      // the yaw model and cannot identify the source of spin growth.
      coupling={gyro.x*c.gyroFeedforwardScale*c.transverseGyroFeedforwardScale,
                gyro.y*c.gyroFeedforwardScale*c.transverseGyroFeedforwardScale,
                gyro.z*c.gyroFeedforwardScale};
      target.y+=coupling.x; target.z+=coupling.y;
      const HeadingDynamics k=headingDynamics(Rotation(request.attitude),omega);
      if (!k.valid) { fault_=true; out.fault=true; return out; }
      effectiveInertia=c.model.izz/k.a.z;
      feedforward=c.spin.feedforwardScale*(effectiveInertia*targetAcceleration+
          c.spin.sustainingTorque(targetRate_*radians));
      // Full Euler/heading coupling is blended by the explicit model scale;
      // roll/pitch demand retains the proven feedback law and physical units.
      const float headingCoupling=effectiveInertia*
          (-k.drift-k.a.y*(target.z-coupling.y)/inertia.y)*c.gyroFeedforwardScale;
      torque=effectiveInertia*(rateKp*rateError+proposed)+feedforward+
             coupling.z+headingCoupling;
      coupling.z+=headingCoupling;
      // The nominal roll/pitch request is the attitude loop's world-fixed
      // correction expressed in body axes. Its phase lead is a separate
      // experiment from the body-frame gyroscopic compensation; applying one
      // knob to both would not identify which path injects the oscillation.
      const Vec3 feedbackCommand=cyclicMotorLead(nominalTransverse,omega.z,
          c.motorLag,c.cyclicLeadScale*c.transverseFeedbackLeadScale);
      const Vec3 gyroCommand=transverseGyroCommand(c,{coupling.x,coupling.y,0},
                                                   omega.z,headingRate,dt);
      target.y=feedbackCommand.x+gyroCommand.x;
      target.z=feedbackCommand.y+gyroCommand.y;
    } else {
      gyroLeadInitialized_=false;
    }
    allocationTime_+=dt;
    if (allocationTime_>=.005f) { // allocation 200 Hz; estimation/rate feedback 2 kHz
      allocation_=allocateYaw(c.model,target,torque,servo_,c.servoSlew*allocationTime_);
      allocationTime_=0;
      servo_=allocation_.servoDeg;
      blockedYawResidual_=allocation_.yawAuthorityLimited ? allocation_.yawResidual : 0;
    } else {
      // Preserve the 2 kHz collective/roll/pitch response between yaw solves.
      // Only the servo position is held; motor targets are never held for 5 ms.
      allocation_=allocateFeasibleAt(c.model,target,torque,servo_);
      allocation_.limited=allocation_.limited || std::fabs(allocation_.yawResidual)>yawAllocationTolerance;
      // Preserve the direction of a confirmed constraint between servo solves.
      // A reversed or newly reachable demand may unwind immediately.
      allocation_.yawAuthorityLimited=std::fabs(allocation_.yawResidual)>yawAllocationTolerance &&
          allocation_.yawResidual*blockedYawResidual_>0;
    }
    if (!allocation_.valid) { fault_=true; out.fault=true; return out; }
    const float lagAlpha=dt/(c.servoLag+dt);
    const float pwmTarget=quantizedServoLogical(servo_);
    estimatedServo_+=lagAlpha*(pwmTarget-estimatedServo_);
    // Use the same wire quantization as the normalized DShot flight output.
    // These are predictions, never measured thrust.
    float commands[3];
    for (unsigned i=0;i<3;++i) {
      commands[i]=motorCommand(c.model.rotor[i],allocation_.thrust[i]);
#if DREHM_REMOTE_MCU && DREHM_ESC_DSHOT_RATE
      const float quantized=dshot::normalizedFromThrottle(dshot::fromNormalized(commands[i],true));
#else
      const float quantized=std::floor(commands[i]*125)/125;
#endif
      const float targetThrust=motorThrust(c.model.rotor[i],quantized);
      if (justActivated) estimatedThrust_[i]=targetThrust;
      else estimatedThrust_[i]+=dt/(c.motorLag+dt)*(targetThrust-estimatedThrust_[i]);
    }
    const Wrench estimated=wrench(c.model,estimatedThrust_,estimatedServo_);
    const float residual=torque-estimated.torque.z;
    // Conditional integration plus bounded back calculation in rad/s^2.
    integral_=proposed;
    // In rate mode, a held or still-travelling servo cannot report an
    // amplitude limit. Keep integrating sustained rate error as it moves.
    const bool windingLimited=request.rateMode ? allocation_.yawAuthorityLimited : allocation_.limited;
    const float limitingResidual=request.rateMode ? allocation_.yawResidual : residual;
    if (windingLimited) {
      if (rateError*limitingResidual>0)
        integral_=request.rateMode ? integralBeforeStep : integral_-rateKi*rateError*dt;
      integral_-=c.antiWindupGain*allocation_.yawResidual/effectiveInertia*dt;
    }
    integral_=clamp(integral_,-c.integralLimit,c.integralLimit);
    out.motors={commands[0],commands[1],commands[2]};
    out.servoDeg=servo_; out.headingTarget=headingTarget_; out.rateTarget=targetRate_;
    out.rateFiltered=rate_; out.torqueRequested=torque; out.torqueEstimated=estimated.torque.z;
    out.residual=residual; out.integral=integral_; out.lift=estimated.force.z;
    out.liftScale=allocation_.liftScale; out.limited=allocation_.limited;
    out.attitudeScale=allocation_.attitudeScale;
    out.yawAuthorityLimited=allocation_.yawAuthorityLimited;
    out.active=true; out.servoEstimated=estimatedServo_;
    out.torqueFeedforward=feedforward; out.rateAcceleration=targetAcceleration*degrees;
    out.torqueTarget={target.y,target.z,torque};
    out.torqueAchieved=estimated.torque; out.couplingTorque=coupling;
    out.nominalTransverse=nominalTransverse;
    out.transverseGyro={coupling.x,coupling.y,0};
    for (unsigned i=0;i<3;++i) {
      out.thrust[i]=allocation_.thrust[i];
      out.tilt[i]=physicalTilt(c.model.rotor[i],estimatedServo_);
    }
    return out;
  }
 private:
  Vec3 transverseGyroCommand(const NormalYawConfig &c,Vec3 torque,float bodyYawRadS,
                             float headingRateDps,float dt) {
    const Vec3 cyclic=cyclicMotorLead(torque,bodyYawRadS,c.motorLag,c.cyclicLeadScale);
    if (c.transverseGyroDynamicLeadBlend<=0 || c.cyclicLeadScale<=0) {
      gyroLeadInitialized_=false;
      return cyclic;
    }
    // The gyro torque follows the measured XY rates, whose oscillation can
    // be much faster than heading rotation. Approximate the motor inverse
    // with a 12 Hz filtered derivative of that vector in body coordinates.
    if (!gyroLeadInitialized_) {
      filteredGyroTorque_=torque;
      gyroLeadInitialized_=true;
    }
    constexpr float filterHz=12;
    constexpr float filterRadS=6.28318530718f*filterHz;
    filteredGyroTorque_=filteredGyroTorque_+(torque-filteredGyroTorque_)*lowpassAlpha(filterHz,dt);
    const float speedBlend=clamp((std::fabs(headingRateDps)-90.f)/60.f,0.f,1.f);
    if (speedBlend<=0) return cyclic;
    const float leadTime=std::fmin(c.motorLag,.05f)*c.cyclicLeadScale;
    Vec3 lead=(torque-filteredGyroTorque_)*(filterRadS*leadTime);
    // The lead contribution can be at most the magnitude of the coupling
    // vector (or its recent value near a zero crossing).
    const float limitSquared=std::fmax(torque.dot(torque),filteredGyroTorque_.dot(filteredGyroTorque_));
    const float leadSquared=lead.dot(lead);
    if (leadSquared>limitSquared) lead=lead*std::sqrt(limitSquared/leadSquared);
    const float blend=c.transverseGyroDynamicLeadBlend*speedBlend*speedBlend*(3-2*speedBlend);
    return cyclic+(torque+lead-cyclic)*blend;
  }
  Vec3 filteredGyroTorque_{};
  bool gyroLeadInitialized_=false;
  bool active_=false,hadStick_=false,wasRateMode_=false,fault_=false;
  float headingTarget_=0,targetRate_=0,rate_=0,integral_=0,allocationTime_=0;
  float servo_=90,estimatedServo_=90,blockedYawResidual_=0;
  float estimatedThrust_[3]{};
  Allocation allocation_{};
};
} // namespace tricopter
