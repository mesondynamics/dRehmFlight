#include "yaw_model_fixture.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <cstdlib>

int main() {
  std::setvbuf(stdout,nullptr,_IONBF,0);
  using namespace tricopter;
  for (float lag : {.04f,.08f,.12f}) for (float direction : {-1.f,1.f}) {
    auto c=syntheticYawConfig(); c.servoLag=lag;
    NormalYawControl control;
    float heading=178,rate=0,servo=90,servoTarget=90;
    float thrust[]={0,0,0};
    const float nominal=motorCommand(c.model.rotor[0],c.model.massKg*9.81f/3);
    NormalYawOutput out;
    float beforeTurn=0,afterTurn=0,maxRate=0;
    constexpr float dt=.0005f;
    for (unsigned tick=0;tick<36000;++tick) {
      const float t=tick*dt;
      const float stick=t>=3 && t<5 ? direction*.5f : 0;
      out=control.step(c,{nominal,nominal,nominal},heading,rate,stick,dt,true);
      assert(!out.fault && out.servoDeg>=50 && out.servoDeg<=130);
      assert(std::fabs(out.integral)<=c.integralLimit+.0001f);
      if (tick%40==0) servoTarget=quantizedServoLogical(out.servoDeg);
      servo+=dt/(lag+dt)*(servoTarget-servo);
      const float commands[]={out.motors.m2,out.motors.m4,out.motors.m3};
      for (unsigned i=0;i<3;++i) {
        assert(commands[i]>=0 && commands[i]<=1);
        const float quantized=dshot::normalizedFromThrottle(dshot::fromNormalized(commands[i],true));
        thrust[i]+=dt/(.04f+dt)*(motorThrust(c.model.rotor[i],quantized)-thrust[i]);
      }
      const float disturbance=t>=8 && t<9 ? .025f : 0;
      const Wrench w=wrench(c.model,thrust,servo);
      rate+=(w.torque.z+disturbance-.003f*rate*radians)/c.model.izz*degrees*dt;
      heading=wrapDegrees(heading+rate*dt);
      if (std::getenv("DREHM_YAW_TEST_TRACE") && tick%3000==0)
        std::printf("t %.1f heading %.2f target %.2f rate %.2f servo %.2f I %.3f req %.4f est %.4f residual %.4f\n",
          t,heading,out.headingTarget,rate,out.servoDeg,out.integral,out.torqueRequested,out.torqueEstimated,out.residual);
      maxRate=std::fmax(maxRate,std::fabs(rate));
      if (tick==5999) beforeTurn=heading;
      if (tick==9999) afterTurn=heading;
    }
    const float finalError=std::fabs(wrapDegrees(out.headingTarget-heading));
    std::printf("Synthetic yaw lag %.0f ms: signed turn %.2f deg, final hold error %.2f deg, rate %.2f deg/s\n",
        lag*1000,wrapDegrees(afterTurn-beforeTurn),finalError,rate);
    assert(direction*wrapDegrees(afterTurn-beforeTurn)>15);
    assert(finalError<5 && std::fabs(rate)<5 && maxRate<80);
    const auto stopped=control.step(c,{0,0,0},heading,rate,0,dt,false);
    assert(stopped.servoDeg==90 && stopped.motors.m2==0);
  }
  auto c=syntheticYawConfig(); c.ready=false;
  NormalYawControl control;
  assert(control.step(c,{.4f,.4f,.4f},0,0,0,.0005f,true).fault);
  c=syntheticYawConfig();
  assert(control.step(c,{.4f,.4f,.4f},0,0,0,.02f,true).fault);
  // A collective/attitude step between 200 Hz yaw solves must reach the motors
  // on the next 500 us tick, with the requested lift/roll/pitch still satisfied.
  control.reset();
  const auto first=control.step(c,{.4f,.4f,.4f},0,0,0,.0005f,true);
  const MotorMix changed{.55f,.5f,.45f};
  const auto next=control.step(c,changed,0,0,0,.0005f,true);
  assert(!next.fault && first.servoDeg==next.servoDeg);
  assert(next.motors.m2>first.motors.m2+.05f);
  const float nominal[]={motorThrust(c.model.rotor[0],changed.m2),
    motorThrust(c.model.rotor[1],changed.m4),motorThrust(c.model.rotor[2],changed.m3)};
  const Wrench achieved=wrench(c.model,next.thrust,next.servoDeg);
  Vec3 expected{};
  for (unsigned i=0;i<3;++i) {
    expected.x+=nominal[i]; expected.y+=c.model.rotor[i].position.y*nominal[i];
    expected.z-=c.model.rotor[i].position.x*nominal[i];
  }
  // Uniform thrust curves must retain the legacy target calculation exactly.
  assert(next.torqueTarget.x==expected.y);
  assert(next.torqueTarget.y==expected.z);
  assert(std::fabs(achieved.force.z-expected.x)<1e-4f);
  assert(std::fabs(achieved.torque.x-expected.y)<1e-5f);
  assert(std::fabs(achieved.torque.y-expected.z)<1e-5f);

  // A known per-rotor thrust mismatch must not turn equal normalized
  // collective commands into a persistent roll/pitch request. The controller
  // should use the mean calibrated curve as the abstract reference and let
  // the physical allocator invert each rotor's own curve.
  for (const auto &scales : {std::array<float,3>{.9f,1.f,1.1f},
                             std::array<float,3>{1.1f,.9f,1.f}}) {
    auto asym=syntheticYawConfig();
    for (unsigned r=0;r<3;++r)
      for (float &value : asym.model.rotor[r].thrustN) value*=scales[r];
    NormalYawControl asymControl;
    const auto asymOut=asymControl.step(asym,{.5f,.5f,.5f},0,0,0,.0005f,true);
    assert(!asymOut.fault);
    assert(std::fabs(asymOut.torqueTarget.x)<1e-6f);
    assert(std::fabs(asymOut.torqueTarget.y)<1e-6f);
    // DShot quantization leaves a sub-mN·m residual; it must stay far below
    // the persistent mismatch that motivated this path.
    assert(std::fabs(asymOut.torqueAchieved.x)<.002f);
    assert(std::fabs(asymOut.torqueAchieved.y)<.002f);
  }

  // The spin A/B knob must isolate transverse gyro coupling without changing
  // yaw coupling or the ordinary-mode path. This is the software gate before
  // any reduced-compensation flight trial.
  auto fullGyro=syntheticYawConfig();
  fullGyro.spin.maxRateDps=360;
  fullGyro.transverseGyroFeedforwardScale=1;
  auto noTransverse=fullGyro;
  noTransverse.transverseGyroFeedforwardScale=0;
  YawControlRequest spinRequest;
  spinRequest.rateMode=true; spinRequest.rateTargetDps=90;
  spinRequest.attitude={1,0,0,0}; spinRequest.gyroDps={40,-30,360};
  NormalYawControl fullControl, reducedControl;
  const auto full=fullControl.step(fullGyro,{.45f,.45f,.45f},0,0,0,.0005f,true,spinRequest);
  const auto reduced=reducedControl.step(noTransverse,{.45f,.45f,.45f},0,0,0,.0005f,true,spinRequest);
  assert(!full.fault && !reduced.fault);
  assert(std::fabs(full.couplingTorque.x)>1e-5f && std::fabs(full.couplingTorque.y)>1e-5f);
  assert(std::fabs(reduced.couplingTorque.x)<1e-7f && std::fabs(reduced.couplingTorque.y)<1e-7f);
  assert(std::fabs(full.couplingTorque.z-reduced.couplingTorque.z)<1e-7f);
  NormalYawControl normalFullControl, normalReducedControl;
  const auto normalFull=normalFullControl.step(fullGyro,{.45f,.45f,.45f},0,0,0,.0005f,true);
  const auto normalReduced=normalReducedControl.step(noTransverse,{.45f,.45f,.45f},0,0,0,.0005f,true);
  assert(std::fabs(normalFull.torqueRequested-normalReduced.torqueRequested)<1e-7f);

  // The second A/B knob removes only the phase lead on the nominal
  // attitude-loop transverse demand. The gyroscopic z/yaw path must remain
  // unchanged, and normal mode must remain identical.
  auto fullLead=fullGyro;
  fullLead.cyclicLeadScale=1;
  fullLead.transverseFeedbackLeadScale=1;
  auto noFeedbackLead=fullLead;
  noFeedbackLead.transverseFeedbackLeadScale=0;
  YawControlRequest leadRequest=spinRequest;
  leadRequest.gyroDps={0,0,360};
  NormalYawControl leadControl, noLeadControl;
  const auto lead=leadControl.step(fullLead,{.55f,.45f,.5f},0,0,0,.0005f,true,leadRequest);
  const auto noLead=noLeadControl.step(noFeedbackLead,{.55f,.45f,.5f},0,0,0,.0005f,true,leadRequest);
  assert(!lead.fault && !noLead.fault);
  assert(std::fabs(lead.couplingTorque.z-noLead.couplingTorque.z)<1e-7f);
  assert(std::fabs(lead.torqueTarget.x-noLead.torqueTarget.x)>1e-5f ||
         std::fabs(lead.torqueTarget.y-noLead.torqueTarget.y)>1e-5f);
  NormalYawControl normalLeadControl, normalNoLeadControl;
  const auto normalLead=normalLeadControl.step(fullLead,{.55f,.45f,.5f},0,0,0,.0005f,true);
  const auto normalNoLead=normalNoLeadControl.step(noFeedbackLead,{.55f,.45f,.5f},0,0,0,.0005f,true);
  assert(std::fabs(normalLead.torqueRequested-normalNoLead.torqueRequested)<1e-7f);

  // Ordinary-mode OpenMV yaw: the tag rate is applied by the normal yaw loop,
  // while the internal heading target follows the current heading instead of
  // building an opposing error.
  YawControlRequest visionYaw;
  visionYaw.visionYawActive=true; visionYaw.visionYawRateDps=8;
  NormalYawControl visionControl;
  const auto visionOut=visionControl.step(c,{.5f,.5f,.5f},42,0,0,.0005f,true,visionYaw);
  assert(!visionOut.fault && visionOut.headingTarget==42);
  assert(visionOut.rateTarget>0 && visionOut.rateTarget<=8.01f);
  YawControlRequest badVision=visionYaw; badVision.visionYawRateDps=NAN;
  NormalYawControl badVisionControl;
  assert(badVisionControl.step(c,{.5f,.5f,.5f},42,0,0,.0005f,true,badVision).fault);
  std::puts("Normal heading hold, CCW stick, wrap, servo/motor lag, quantization, disturbance recovery, transverse A/B lead isolation and OpenMV yaw rate request passed");
}
