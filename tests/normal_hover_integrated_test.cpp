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

static Quaternion multiply(Quaternion a, Quaternion b) {
  return {a.w*b.w-a.x*b.x-a.y*b.z-a.z*b.w,
          a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
          a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
          a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static Quaternion attitude(float roll, float pitch, float heading=0) {
  const float r=roll*radians/2, p=-pitch*radians/2, h=-heading*radians/2;
  return multiply(multiply({std::cos(h),0,0,std::sin(h)},
                           {std::cos(p),0,std::sin(p),0}),
                  {std::cos(r),std::sin(r),0,0});
}

struct Result {
  float maxTilt=0, maxRate=0, tailRms=0;
  float minAttitudeScale=1, minLiftScale=1;
};

static Result runCase(float initialRoll, float initialPitch, float inertiaScale,
                      float thrustScale, float physicalServoLag,
                      float physicalMotorLag, float m2Scale=1,
                      float m4Scale=1, float m3Scale=1,
                      bool calibrated=false) {
  FlightParameters parameters; parameters.begin();
  NormalYawConfig c=parameters.config();
  c.ready=true; c.initialModelEnabled=true; c.flightEnabled=true;
  c.spinEnabled=true; c.spinReady=true;
  const float rotorScales[]={m2Scale,m4Scale,m3Scale};
  if (calibrated)
    for (unsigned i=0;i<3;++i)
      for (float &thrust : c.model.rotor[i].thrustN) thrust*=rotorScales[i];
  const DynamicsModel controller=c.model;
  DynamicsModel physical=controller;
  physical.ixx*=inertiaScale; physical.iyy*=inertiaScale; physical.izz*=inertiaScale;
  if (!calibrated)
    for (auto &rotor : physical.rotor)
      for (float &thrust : rotor.thrustN) thrust*=thrustScale;
  else
    for (auto &rotor : physical.rotor)
      for (float &thrust : rotor.thrustN) thrust*=thrustScale;
  const Vec3 inertia=physical.inertia();
  const ControlGains gains{{.002f,.003f,.0005f},
                           {.002f,.003f,.0005f},defaultYawGains()};
  CycloneControl reference;
  NormalYawControl yawControl;
  Quaternion q=attitude(initialRoll,initialPitch);
  Vec3 omega{0,0,0};
  const float hover=controller.massKg*9.81f/3;
  const float throttle=motorCommand(controller.rotor[0],hover);
  float thrust[3]{};
  for (unsigned i=0;i<3;++i)
    thrust[i]=motorThrust(physical.rotor[i],
        dshot::normalizedFromThrottle(dshot::fromNormalized(throttle,true)));
  float servo=servoForTilt(physical.rotor[2],0), servoHold=servo;
  float lastServo=servo;
  Result result;
  double tailSquared=0; unsigned tailSamples=0;
  constexpr float dt=.0005f;
  constexpr float duration=30;
  for (unsigned i=0;i<static_cast<unsigned>(duration/dt);++i) {
    const float t=i*dt;
    PilotInput pilot{throttle,0,0,0,0,false};
    if (t>=3 && t<3.25f) pilot.roll=.1f;
    if (t>=7 && t<7.25f) pilot.pitch=-.1f;
    const Vec3 gyro=omega*degrees;
    const ControlOutput refs=reference.step(pilot,q,gyro,dt,true,false,true,gains,
        &c.spin,&c.reference,&c.safety);
    assert(!refs.fault && refs.mode==FlightMode::Normal);
    YawControlRequest request;
    request.rateMode=false; request.attitude=q; request.gyroDps=gyro;
    const NormalYawOutput out=yawControl.step(c,refs.motors,refs.heading,refs.yawRate,
        pilot.yaw,dt,true,request);
    assert(!out.fault && out.active);
    reference.applyAllocationFeedback(out.liftScale,out.attitudeScale,out.yawAuthorityLimited,out.rateTarget,out.rateFiltered);
    result.minAttitudeScale=std::fmin(result.minAttitudeScale,out.attitudeScale);
    result.minLiftScale=std::fmin(result.minLiftScale,out.liftScale);
    assert(std::fabs(out.servoDeg-lastServo)<=c.servoSlew*.0056f+.0001f);
    lastServo=out.servoDeg;
    if (i%40==0) servoHold=quantizedServoLogical(out.servoDeg);
    servo+=dt/(physicalServoLag+dt)*(servoHold-servo);
    const float commands[]={out.motors.m2,out.motors.m4,out.motors.m3};
    for (unsigned k=0;k<3;++k) {
      assert(commands[k]>=0 && commands[k]<=1);
      const float target=motorThrust(physical.rotor[k],
          dshot::normalizedFromThrottle(dshot::fromNormalized(commands[k],true)));
      thrust[k]+=dt/(physicalMotorLag+dt)*(target-thrust[k]);
    }
    Wrench wrenchNow=wrench(physical,thrust,servo);
    wrenchNow.torque.z-=.003f*omega.z;
    if (t>=10 && t<10.15f) wrenchNow.torque.x+=.004f;
    if (t>=14 && t<14.15f) wrenchNow.torque.y-=.004f;
    omega=omega+angularAcceleration(inertia,omega,wrenchNow.torque)*dt;
    assert(updateImu(q,{omega.x*degrees,-omega.y*degrees,-omega.z*degrees},
        Rotation(q).body({0,0,1}),dt,0));
    const float tilt=std::acos(clamp(Rotation(q).bz.z,-1,1))*degrees;
    const float transverseRate=std::sqrt(omega.x*omega.x+omega.y*omega.y)*degrees;
    result.maxTilt=std::fmax(result.maxTilt,tilt);
    result.maxRate=std::fmax(result.maxRate,transverseRate);
    if (t>=18) { tailSquared+=tilt*tilt; ++tailSamples; }
  }
  result.tailRms=std::sqrt(tailSquared/tailSamples);
  assert(result.maxTilt<12);
  assert(result.maxRate<60);
  assert(result.tailRms<1);
  assert(result.minAttitudeScale>.95f && result.minLiftScale>.95f);
  return result;
}

int main() {
  unsigned cases=0;
  for (float thrustScale : {.8f,1.f,1.2f})
    for (float initialRoll : {5.f,-5.f})
      for (float initialPitch : {-4.f,4.f})
        for (float inertia : {.5f,1.f,2.f}) {
          const Result result=runCase(initialRoll,initialPitch,inertia,thrustScale,.12f,.08f);
          std::printf("Normal hover thrust x%.1f initial %.0f/%.0f deg I%.1f: max tilt %.2f deg, max transverse rate %.2f deg/s, tail RMS %.3f deg\n",
              thrustScale,initialRoll,initialPitch,inertia,result.maxTilt,result.maxRate,result.tailRms);
          ++cases;
        }
  assert(cases==36);
  // Calibrated per-motor thrust curves must be exercised separately from
  // the uniform-prior uncertainty sweep above. The physical allocator uses
  // the mean curve as the abstract collective reference and the individual
  // curves to realize it, so a pure collective request does not create a
  // persistent roll/pitch torque when the curves are known.
  const float calibratedAsym[2][3]={{.9f,1.f,1.1f},{1.1f,.9f,1.f}};
  for (float inertia : {.5f,1.f,2.f}) {
    for (unsigned pattern=0;pattern<2;++pattern) {
      const Result result=runCase(5.f,-4.f,inertia,1,.12f,.08f,
          calibratedAsym[pattern][0],calibratedAsym[pattern][1],
          calibratedAsym[pattern][2],true);
      std::printf("Normal hover calibrated asymmetric M2/M4/M3 x%.1f/%.1f/%.1f I%.1f: max tilt %.2f deg, max transverse rate %.2f deg/s, tail RMS %.3f deg\n",
          calibratedAsym[pattern][0],calibratedAsym[pattern][1],
          calibratedAsym[pattern][2],inertia,result.maxTilt,result.maxRate,result.tailRms);
      ++cases;
    }
  }
  assert(cases==42);
  std::puts("Integrated normal-hover attitude, thrust mismatch, motor/servo lag and disturbance recovery passed");
}
