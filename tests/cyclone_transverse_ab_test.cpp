#include "../Versions/dRehmFlight_Teensy_BETA_1.3/FlightParameters.h"
#include "../Versions/dRehmFlight_Teensy_BETA_1.3/CycloneControl.h"
#include "../Versions/dRehmFlight_Teensy_BETA_1.3/NormalYawControl.h"
#include "../Versions/dRehmFlight_Teensy_BETA_1.3/DShotProtocol.h"
#include "../Versions/dRehmFlight_Teensy_BETA_1.3/src/RemoteMcu/rmp.c"
#include "../Versions/dRehmFlight_Teensy_BETA_1.3/src/RemoteMcu/parameters.c"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

using namespace tricopter;

struct AbResult {
  float transverseRateRms=0;
  float peakTransverseRate=0;
  float peakTilt=0;
  float minAttitudeScale=1;
  float minLiftScale=1;
  float maxRingdownGrowth=0;
  float maxRingdownPeakRms=0;
  float maxRingdownTailRms=0;
  uint32_t abortReasons=0;
  bool fault=false, reachedHold=false, returnedNormal=false;
};

static AbResult runCase(float scale,float requestedRate,float motorLag,float sign,
                        float feedbackLeadScale=1, float inertiaScale=1,
                        float thrustScale=1, float collective=0) {
  FlightParameters parameters; parameters.begin();
  NormalYawConfig c=parameters.config();
  c.ready=true; c.spinReady=true; c.flightEnabled=true; c.spinEnabled=true;
  c.spin.maxRateDps=std::fabs(requestedRate);
  c.spin.maxAccelDps2=collective>0 ? 10 : 30;
  // Use a deliberately conservative 10-degree stress envelope; A0 itself
  // starts at 5 degrees (parameter 97), so this is not being presented as a
  // claim that the actual cold-start envelope is 10 degrees.
  c.reference.spinTilt=10;
  c.transverseGyroFeedforwardScale=scale;
  c.transverseFeedbackLeadScale=feedbackLeadScale;
  // A0 startup explicitly enables the legacy cyclic lead (parameter 115=1).
  // Keep the offline plant aligned with that flight baseline so parameter 119
  // actually exercises the feedback-lead path instead of multiplying zero.
  c.cyclicLeadScale=1;
  c.motorLag=motorLag;
  c.model.ixx=.03125f; c.model.iyy=.03125f;
  DynamicsModel physical=c.model;
  physical.ixx*=inertiaScale; physical.iyy*=inertiaScale; physical.izz*=inertiaScale;
  for (auto &rotor : physical.rotor)
    for (float &thrust : rotor.thrustN) thrust*=thrustScale;
  const Vec3 inertia=physical.inertia();
  const ControlGains gains{{.002f,.003f,.0005f},{.002f,.003f,.0005f},defaultYawGains()};
  CycloneControl reference; NormalYawControl yawControl;
  Quaternion q{1,0,0,0}; Vec3 omega{0,0,0};
  const float throttle=collective>0 ? collective :
      motorCommand(c.model.rotor[0],c.model.massKg*9.81f/3);
  float thrust[3]{};
  for (unsigned r=0;r<3;++r) thrust[r]=motorThrust(physical.rotor[r],throttle);
  float servo=servoForTilt(physical.rotor[2],0), servoHold=servo;
  float lastServo=servo;
  AbResult result;
  double rateSquared=0; unsigned rateSamples=0;
  double ringFirstSquared[2]{}; unsigned ringFirstSamples[2]{};
  double ringTailSquared[2]{}; unsigned ringTailSamples[2]{};
  constexpr float dt=.0005f;
  const float release=collective>0 ? 18 : 10;
  const float duration=collective>0 ? 38 : 16;
  for (unsigned i=0;i<static_cast<unsigned>(duration/dt);++i) {
    const float t=i*dt;
    PilotInput pilot{throttle,0,0,0,0,false};
    if (t>=2 && t<release) { pilot.spin=sign; pilot.spinRequested=true; }
    // Two repeatable transverse disturbances during the constant-rate segment.
    if (t>=5 && t<5.15f) pilot.roll=.12f;
    if (t>=7 && t<7.15f) pilot.pitch=-.12f;
    const Vec3 gyro=omega*degrees;
    const ControlOutput refs=reference.step(pilot,q,gyro,dt,true,false,true,gains,
        &c.spin,&c.reference,&c.safety);
    if (refs.fault) { result.fault=true; break; }
    result.abortReasons=reference.supervisor().reasons();
    if (refs.mode==FlightMode::Spin && t>10 && std::fabs(refs.yawRate-sign*requestedRate)<8)
      result.reachedHold=true;
    if (t>release && refs.mode==FlightMode::Normal) result.returnedNormal=true;
    YawControlRequest request;
    request.rateMode=refs.mode!=FlightMode::Normal;
    request.rateTargetDps=refs.yawTarget;
    request.attitude=q; request.gyroDps=gyro;
    const NormalYawOutput out=yawControl.step(c,refs.motors,refs.heading,refs.yawRate,
        pilot.yaw,dt,true,request);
    if (out.fault) { result.fault=true; break; }
    reference.applyAllocationFeedback(out.liftScale,refs.mixScale*out.attitudeScale,out.yawAuthorityLimited,out.rateTarget,out.rateFiltered);
    result.minAttitudeScale=std::fmin(result.minAttitudeScale,refs.mixScale*out.attitudeScale);
    result.minLiftScale=std::fmin(result.minLiftScale,out.liftScale);
    assert(std::fabs(out.servoDeg-lastServo)<=c.servoSlew*.0056f+.0001f);
    lastServo=out.servoDeg;
    if (i%40==0) servoHold=quantizedServoLogical(out.servoDeg);
    servo+=dt/(.08f+dt)*(servoHold-servo);
    float command[3]={out.motors.m2,out.motors.m4,out.motors.m3};
    for (unsigned r=0;r<3;++r) {
      assert(command[r]>=0 && command[r]<=1);
      const float target=motorThrust(physical.rotor[r],
          dshot::normalizedFromThrottle(dshot::fromNormalized(command[r],true)));
      thrust[r]+=dt/(motorLag+dt)*(target-thrust[r]);
    }
    Wrench w=wrench(physical,thrust,servo);
    w.torque.z-=.003f*omega.z;
    const Vec3 alpha=angularAcceleration(inertia,omega,w.torque);
    omega=omega+alpha*dt;
    assert(updateImu(q,{omega.x*degrees,-omega.y*degrees,-omega.z*degrees},
        Rotation(q).body({0,0,1}),dt,0));
    const float transverse=std::sqrt(omega.x*omega.x+omega.y*omega.y)*degrees;
    result.peakTransverseRate=std::fmax(result.peakTransverseRate,transverse);
    result.peakTilt=std::fmax(result.peakTilt,
        std::acos(clamp(Rotation(q).bz.z,-1,1))*degrees);
    if (t>=2 && t<release) { rateSquared+=transverse*transverse; ++rateSamples; }
    // Treat each injected disturbance as a bounded ringdown experiment. The
    // first and second half-windows are intentionally separate from the
    // whole-spin RMS so a stable average cannot hide a growing oscillation.
    const float ringStarts[2]={5.15f,7.15f};
    for (unsigned j=0;j<2;++j) {
      if (t>=ringStarts[j] && t<ringStarts[j]+.5f) {
        ringFirstSquared[j]+=transverse*transverse; ++ringFirstSamples[j];
      } else if (t>=ringStarts[j]+.5f && t<ringStarts[j]+1.f) {
        ringTailSquared[j]+=transverse*transverse; ++ringTailSamples[j];
      }
    }
  }
  result.transverseRateRms=rateSamples ? std::sqrt(rateSquared/rateSamples) : 0;
  for (unsigned j=0;j<2;++j) {
    if (!ringFirstSamples[j] || !ringTailSamples[j]) continue;
    const float first=std::sqrt(ringFirstSquared[j]/ringFirstSamples[j]);
    const float tail=std::sqrt(ringTailSquared[j]/ringTailSamples[j]);
    result.maxRingdownPeakRms=std::fmax(result.maxRingdownPeakRms,first);
    result.maxRingdownTailRms=std::fmax(result.maxRingdownTailRms,tail);
    result.maxRingdownGrowth=std::fmax(result.maxRingdownGrowth,
        (tail-first)/std::fmax(first,.05f));
  }
  return result;
}

int main() {
  std::setvbuf(stdout,nullptr,_IONBF,0);
  bool gyroSensitivityObserved=false, feedbackSensitivityObserved=false;
  for (float rate : {90.f,168.f,180.f,360.f}) {
    for (float sign : {-1.f,1.f}) {
      for (float lag : {.04f,.06f,.08f}) {
        for (float feedbackLead : {1.f,.5f,0.f}) {
          AbResult baseline=runCase(1,rate,lag,sign,feedbackLead);
          assert(!baseline.fault);
          static AbResult leadReference{};
          static bool haveLeadReference=false;
          if (feedbackLead==1) {
            leadReference=baseline;
            haveLeadReference=true;
          } else if (feedbackLead==0 && haveLeadReference &&
                     (std::fabs(baseline.transverseRateRms-leadReference.transverseRateRms)>.001f ||
                      std::fabs(baseline.peakTransverseRate-leadReference.peakTransverseRate)>.001f ||
                      std::fabs(baseline.peakTilt-leadReference.peakTilt)>.001f)) {
            feedbackSensitivityObserved=true;
          }
          assert(baseline.peakTilt<15);
          assert(baseline.minLiftScale>0);
          assert(std::isfinite(baseline.maxRingdownGrowth));
          assert(baseline.maxRingdownGrowth<1.5f);
          for (float scale : {.5f,0.f}) {
            const AbResult candidate=runCase(scale,rate,lag,sign,feedbackLead);
            assert(!candidate.fault);
            if (std::fabs(candidate.transverseRateRms-baseline.transverseRateRms)>.001f ||
                std::fabs(candidate.peakTransverseRate-baseline.peakTransverseRate)>.001f ||
                std::fabs(candidate.peakTilt-baseline.peakTilt)>.001f)
              gyroSensitivityObserved=true;
            assert(candidate.peakTilt<15);
            assert(candidate.minLiftScale>0);
            assert(std::isfinite(candidate.maxRingdownGrowth));
            assert(candidate.maxRingdownGrowth<1.5f);
            std::printf("A/B rate=%+.0f lag=%.0fms gyro=%.1f feedback=%.1f transverse_rms=%.2f peak=%.2f tilt=%.2f ring_growth=%.2f attitude=%.3f lift=%.3f abort=%u\n",
                sign*rate,lag*1000,scale,feedbackLead,candidate.transverseRateRms,candidate.peakTransverseRate,
                candidate.peakTilt,candidate.maxRingdownGrowth,candidate.minAttitudeScale,candidate.minLiftScale,candidate.abortReasons);
          }
          std::printf("A/B rate=%+.0f lag=%.0fms gyro=1.0 feedback=%.1f transverse_rms=%.2f peak=%.2f tilt=%.2f ring_growth=%.2f attitude=%.3f lift=%.3f abort=%u\n",
              sign*rate,lag*1000,feedbackLead,baseline.transverseRateRms,baseline.peakTransverseRate,
              baseline.peakTilt,baseline.maxRingdownGrowth,baseline.minAttitudeScale,baseline.minLiftScale,baseline.abortReasons);
        }
      }
    }
  }
  // These assertions guard the experiment itself: if a future refactor leaves
  // parameter 118 or 119 multiplied by zero, the sweep must fail instead of
  // reporting a meaningless collection of identical traces.
  assert(gyroSensitivityObserved);
  assert(feedbackSensitivityObserved);
  // Robustness envelope: the nominal A/B sweep above assumes the identified
  // plant. These additional cases deliberately perturb inertia and thrust
  // scale at the two release speeds, because an apparently stable nominal
  // model is not enough to approve a real airframe with uncertain mass,
  // battery voltage, or motor/propeller authority.
  for (float rate : {180.f,360.f}) {
    for (float sign : {-1.f,1.f}) {
      for (float inertia : {.5f,2.f}) {
        for (float thrust : {.8f,1.2f}) {
          const AbResult stress=runCase(1,rate,.08f,sign,1,inertia,thrust);
          assert(!stress.fault);
          assert(stress.peakTilt<10);
          assert(stress.peakTransverseRate<60);
          assert(stress.minLiftScale>0);
          assert(stress.maxRingdownGrowth<.75f);
          std::printf("Stress rate=%+.0f I%.1f thrust x%.1f rms=%.2f peak=%.2f tilt=%.2f ring=%.2f lift=%.3f\n",
              sign*rate,inertia,thrust,stress.transverseRateRms,stress.peakTransverseRate,
              stress.peakTilt,stress.maxRingdownGrowth,stress.minLiftScale);
        }
      }
    }
  }
  // Exercise the actual command range seen in the flight data. Rescale the
  // synthetic plant to hover at this low command, but leave the controller's
  // provisional thrust tables untouched. This is a sensitivity test, not a fit.
  for (float throttle : {.228f,.275f}) {
    FlightParameters parameters; parameters.begin();
    const auto &model=parameters.config().model;
    const float slopeScale=(model.massKg*9.81f/3)/motorThrust(model.rotor[0],throttle);
    for (float sign : {-1.f,1.f}) {
      for (float feedbackLead : {0.f,1.f}) {
        const AbResult low=runCase(1,90,.08f,sign,feedbackLead,2,slopeScale,throttle);
        std::printf("Low collective=%.3f rate=%+.0f lead=%.0f rms=%.2f peak=%.2f tilt=%.2f ring=%.2f attitude=%.3f abort=%u\n",
            throttle,90*sign,feedbackLead,low.transverseRateRms,low.peakTransverseRate,
            low.peakTilt,low.maxRingdownGrowth,low.minAttitudeScale,low.abortReasons);
        assert(!low.fault && low.peakTilt<10 && low.peakTransverseRate<60);
        if (feedbackLead==1) assert(low.abortReasons==0 && low.reachedHold && low.returnedNormal);
      }
    }
  }
  std::puts("Transverse gyro A/B sweep completed without fault, invalid output or excessive tilt");
}
