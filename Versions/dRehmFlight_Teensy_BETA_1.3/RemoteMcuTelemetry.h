#pragma once
#include "src/RemoteMcu/rmp.h"
#include "CrsfFlightReceiver.h"
#include "OpenMVVision.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace remote_mcu {
constexpr unsigned channelCount = 32; // RemoteMCU v0.3 hard limit (agent + web). v22/v23 reserve 28..31 for OpenMV pose.
// v26 keeps 59 states. State 43 is the CH7 SG mode (0 down, 1 middle,
// 2 vision lock); state 44 is the captured vision target height. States 52/53
// remain confidence/tilt in normal mode. Channel 31 is raw OpenMV imageYaw.
constexpr unsigned stateCount = 59;
static_assert(8+stateCount*8+RMP_HEADER_SIZE+4<=512,"STATE must fit one nonblocking USB buffer");
constexpr const char *buildId = "drehm-cyclone-rotor-v33-gyro-phase-20261203";

struct Snapshot {
  float values[channelCount];
  bool safeToFlash;
  bool safeToConfigure=false;
  uint32_t state[stateCount]{};
};

// Cooperative RMP transport. No direct actuator or EEPROM/reset commands.
// One transmit attempt and <=32 received bytes per
// call; slow/disconnected hosts cannot stall the flight loop.
class Telemetry {
 public:
  using RequestHandler=size_t (*)(const rmp_frame_t *,uint8_t *,bool,void *);
  void setParameters(RequestHandler handler,void *context,unsigned count) {
    handler_=handler; context_=context; parameterCount_=count;
  }
  uint32_t session() const { return session_; }
  // Called after each DShot send. Capture edges even between waveform samples.
  // Words describe the local driver; on a driver fault it reports zero.
  void observeMotorOutput(uint32_t now, uint16_t sa, uint16_t throttle, bool receiverReady,
                          bool armed, bool driverFault, unsigned padMask, const uint16_t (&words)[3]) {
    const unsigned motorMask=(words[0]!=0) | ((words[1]!=0)<<1) | ((words[2]!=0)<<2);
    const bool armPosition=sa<=tricopter::CrsfArmSwitch::armMaxUs;
    const bool cutPosition=sa>=tricopter::CrsfArmSwitch::cutMinUs;
    // During flight the waveforms carry individual motor levels. While cut, also
    // preserve changes of individual motor on/off state at control-loop rate.
    const bool unexpectedIdleOutput=motorMask && throttle<=tricopter::CrsfArmSwitch::idleMaxUs;
    const bool driving=armed && armPosition && receiverReady && !driverFault && !unexpectedIdleOutput;
    const unsigned activeOutputs=driving ? unsigned(motorMask!=0) : motorMask;
    const unsigned flags=armPosition | (cutPosition<<1) | (receiverReady<<2) | (armed<<3) | (driverFault<<4);
    const unsigned signature=flags | (activeOutputs<<5) | (padMask<<8) | (unexpectedIdleOutput<<11);
    if (motorObserved_ && signature==lastMotorSignature_) return;
    motorObserved_=true;
    lastMotorSignature_=signature;
    if (motorCount_==motorCapacity) {
      motorHead_=(motorHead_+1)%motorCapacity;
      --motorCount_;
      ++motorOverwritten_;
    }
    MotorEvent &event=motorEvents_[(motorHead_+motorCount_)%motorCapacity];
    event={++motorSequence_,now,sa,throttle,{words[0],words[1],words[2]},
           receiverReady,armed,driverFault,uint8_t(padMask)};
    ++motorCount_;
  }
  // Record the last accepted pose and the first accepted pose after the pulse.
  // Copy only on an edge or when a pending pulse is resolved. UART receipt
  // times and camera board times are both preserved in the log.
  void observeLaserPulse(uint32_t count, uint32_t pulseUs, uint32_t now,
                         const tricopter::OpenMVVisionPose &latest,
                         const tricopter::OpenMVVisionPose &lastValid,
                         float correctionDeg=0, float correctionRateDps=0, uint32_t visionUpdates=0) {
    if (laserWaiting_) {
      const uint32_t afterUs=lastValid.receivedUs-laserPulseUs_;
      if (lastValid.valid && afterUs>0 && afterUs<=laserAfterWindowUs) {
        queueLaserPose(true,latest.valid,lastValid);
        laserWaiting_=false;
      } else if (static_cast<uint32_t>(now-laserPulseUs_)>=laserAfterWindowUs || count!=laserPulseCount_) {
        queueLaserPose(true,latest.valid,{});
        laserWaiting_=false;
      }
    }
    if (count==laserPulseCount_) return;
    laserPulseCount_=count;
    laserPulseUs_=pulseUs;
    laserCorrectionDeg_=correctionDeg;
    laserCorrectionRateDps_=correctionRateDps;
    laserVisionUpdates_=visionUpdates;
    queueLaserPose(false,latest.valid,lastValid);
    laserWaiting_=true;
  }
  // Seed once from a hardware-random nonzero boot nonce during setup. Boot time
  // in micros() can repeat after power cycling, which makes the Agent reject a
  // reused retired session. All subsequent stream/USB sessions share this one
  // counter so reconnect cannot reuse an already allocated stream session.
  bool setBootNonce(uint32_t nonce) {
    if (!nonce || sessionSeedReady_) return false;
    sessionSerial_=nonce-1u;
    sessionSeedReady_=true;
    return true;
  }
  void setDeviceId(uint32_t suffix) {
    std::snprintf(deviceId_, sizeof(deviceId_), "teensy40-%06lx",
                  static_cast<unsigned long>(suffix & 0xffffffu));
  }

  template<class SerialPort>
  void poll(SerialPort &port, const Snapshot &snapshot, uint32_t now) {
    // No deterministic fallback if startup entropy was unavailable. Flight
    // parameters stay at their disabled defaults; no RNG work enters this loop.
    if (!sessionSeedReady_) return;
    clock_ += static_cast<uint32_t>(now-previousMicros_);
    previousMicros_=now;
    const bool connected=static_cast<bool>(port);
    if (!connected) { wasConnected_=false; return; }
    if (!wasConnected_) {
      session_=nextSession();
      frameSequence_=sampleSequence_=droppedSamples_=0;
      lastSample_=now;
      management_=1;
      replySize_=0;
      pendingSession_=0;
      resetDecoder();
    }
    wasConnected_=true;
    if (snapshot.safeToFlash!=lastSafe_) management_=1;
    lastSafe_=snapshot.safeToFlash;
    safeToConfigure_=snapshot.safeToConfigure;
    if (!management_ && static_cast<uint32_t>(now-lastManagement_)>=1000000u)
      management_=1;

    // Identity changes (especially safe_to_flash) take priority over telemetry.
    if (management_) {
      sendManagement(port,snapshot);
      if (!management_) lastManagement_=now;
    } else if (replySize_) {
      if (send(port,replyType_,reply_,replySize_)) {
        replySize_=0;
        if (pendingSession_) {
          session_=pendingSession_; pendingSession_=0;
          sampleRate_=pendingRate_; streamEnabled_=pendingEnabled_;
          frameSequence_=sampleSequence_=droppedSamples_=0;
          lastSample_=now; management_=1;
          resetDecoder();
        }
      }
    } else if (streamEnabled_ && static_cast<uint32_t>(now-lastSample_)>=1000000u/sampleRate_) {
      const uint32_t period=1000000u/sampleRate_;
      const uint32_t elapsed=static_cast<uint32_t>(now-lastSample_)/period;
      lastSample_+=elapsed*period;
      sampleSequence_+=elapsed-1u;
      droppedSamples_+=elapsed-1u;
      uint8_t payload[12+channelCount*4];
      rmp_put_u32(payload,1); // RemoteMCU v0.3's fixed float-vector wire schema
      rmp_put_u32(payload+4,sampleSequence_++);
      rmp_put_u16(payload+8,period);
      payload[10]=1; payload[11]=channelCount;
      for (unsigned i=0;i<channelCount;++i)
        rmp_put_f32(payload+12+4*i,std::isfinite(snapshot.values[i]) ? snapshot.values[i] : 0);
      if (!send(port,RMP_TELEMETRY,payload,sizeof(payload))) ++droppedSamples_;
    } else if (motorCount_ && static_cast<uint32_t>(now-lastMotorLog_)>=50000u) {
      lastMotorLog_=now;
      sendMotorLog(port);
    } else if (laserCount_ && static_cast<uint32_t>(now-lastLaserLog_)>=20000u) {
      lastLaserLog_=now;
      sendLaserLog(port);
    }

    uint8_t input[32];
    unsigned count=0;
    while (count<sizeof(input) && port.available()>0) {
      const int byte=port.read();
      if (byte<0) break;
      input[count++]=static_cast<uint8_t>(byte);
    }
    if (count) rmp_decoder_feed(&decoder_,input,count,receive,this);
  }

 private:
  struct MotorEvent {
    uint32_t sequence, timeUs;
    uint16_t sa, throttle, words[3];
    bool receiverReady, armed, driverFault;
    uint8_t padMask;
  };
  template<class SerialPort>
  void sendMotorLog(SerialPort &port) {
    uint8_t body[196]={};
    if (port.availableForWrite()<static_cast<int>(sizeof(body)+RMP_HEADER_SIZE+4)) return;
    const MotorEvent &e=motorEvents_[motorHead_];
    const bool unexpected=(!e.armed || e.sa>tricopter::CrsfArmSwitch::armMaxUs || !e.receiverReady ||
                           e.throttle<=tricopter::CrsfArmSwitch::idleMaxUs) &&
                          (e.words[0] || e.words[1] || e.words[2]);
    body[0]=e.driverFault || unexpected ? 4 : 2;
    // Frame time is dispatch time. Keep the observation's original boot clock
    // in the text, also when USB was unavailable at the time of the edge.
    const int n=std::snprintf(reinterpret_cast<char *>(body+4),sizeof(body)-4,
        "motor seq=%lu us32=%lu sa=%u thr=%u rc_ok=%u arm=%u fault=%u pads=%u "
        "M2=%u M3=%u M4=%u lost=%lu",
        static_cast<unsigned long>(e.sequence),static_cast<unsigned long>(e.timeUs),
        unsigned(e.sa),unsigned(e.throttle),unsigned(e.receiverReady),unsigned(e.armed),
        unsigned(e.driverFault),unsigned(e.padMask),unsigned(e.words[0]),unsigned(e.words[1]),
        unsigned(e.words[2]),static_cast<unsigned long>(motorOverwritten_));
    if (n<=0 || n>=static_cast<int>(sizeof(body)-4)) return;
    rmp_put_u16(body+2,n);
    if (send(port,RMP_LOG,body,4+n)) {
      motorHead_=(motorHead_+1)%motorCapacity;
      --motorCount_;
    }
  }
  struct LaserPoseEvent {
    uint32_t count, pulseUs;
    bool after, latestValid;
    tricopter::OpenMVVisionPose pose;
    float correctionDeg, correctionRateDps;
    uint32_t visionUpdates;
  };
  void queueLaserPose(bool after, bool latestValid, const tricopter::OpenMVVisionPose &pose) {
    if (laserCount_==laserCapacity) {
      laserHead_=(laserHead_+1)%laserCapacity;
      --laserCount_;
      ++laserOverwritten_;
    }
    laserEvents_[(laserHead_+laserCount_)%laserCapacity]={laserPulseCount_,laserPulseUs_,after,latestValid,pose,
        laserCorrectionDeg_,laserCorrectionRateDps_,laserVisionUpdates_};
    ++laserCount_;
  }

  template<class SerialPort>
  void sendLaserLog(SerialPort &port) {
    // Fixed little-endian fields rendered as hex to keep the RMP LOG UTF-8
    // compatible without floating-point formatting in the control loop.
    constexpr char prefix[]="laser_pose_v2 ";
    constexpr char hex[]="0123456789abcdef";
    uint8_t fields[88];
    uint8_t body[4+sizeof(prefix)-1+2*sizeof(fields)]={};
    static_assert(sizeof(body)-4<=240,"Laser pose exceeds the RMP LOG text limit");
    if (port.availableForWrite()<static_cast<int>(sizeof(body)+RMP_HEADER_SIZE+4)) return;
    const LaserPoseEvent &event=laserEvents_[laserHead_];
    const auto &p=event.pose;
    rmp_put_u32(fields,event.count);
    rmp_put_u32(fields+4,event.pulseUs);
    rmp_put_u32(fields+8,p.receivedUs);
    rmp_put_u32(fields+12,p.boardTimeMs);
    rmp_put_u32(fields+16,laserOverwritten_);
    rmp_put_u16(fields+20,p.sequence);
    fields[22]=p.tagId;
    fields[23]=unsigned(event.after) | (unsigned(event.latestValid)<<1) |
        (unsigned(p.frameValid)<<2) | (unsigned(p.valid)<<3) | (unsigned(p.filtered)<<4);
    const float pose[]={p.x,p.y,p.z,p.qw,p.qx,p.qy,p.qz,p.imageYawDeg,p.tiltDeg,
                        p.tiltDirectionDeg,p.confidence,p.fps,p.height};
    static_assert(24+sizeof(pose)+12==sizeof(fields),"Laser pose wire layout");
    for (unsigned i=0;i<sizeof(pose)/sizeof(*pose);++i) rmp_put_f32(fields+24+4*i,pose[i]);
    rmp_put_f32(fields+76,event.correctionDeg);
    rmp_put_f32(fields+80,event.correctionRateDps);
    rmp_put_u32(fields+84,event.visionUpdates);
    body[0]=2;
    rmp_put_u16(body+2,sizeof(body)-4);
    std::memcpy(body+4,prefix,sizeof(prefix)-1);
    for (unsigned i=0;i<sizeof(fields);++i) {
      const unsigned offset=4+sizeof(prefix)-1+2*i;
      body[offset]=hex[fields[i]>>4];
      body[offset+1]=hex[fields[i]&0x0f];
    }
    if (send(port,RMP_LOG,body,sizeof(body))) {
      laserHead_=(laserHead_+1)%laserCapacity;
      --laserCount_;
    }
  }
  uint32_t nextSession() {
    ++sessionSerial_;
    if (!sessionSerial_) ++sessionSerial_;
    return sessionSerial_;
  }
  void resetDecoder() {
    rmp_decoder_init(&decoder_);
    // Largest supported request: SET header + 16 value entries. Reject larger
    // lengths at the header, so corrupt traffic cannot trigger a 1 KiB CRC / scan.
    decoder_.max_payload=16+16*8;
  }
  template<class SerialPort>
  bool send(SerialPort &port, uint8_t type, const uint8_t *payload, uint16_t size) {
    const unsigned length=RMP_HEADER_SIZE+size+4;
    if (port.availableForWrite()<static_cast<int>(length)) return false;
    uint8_t wire[RMP_MAX_FRAME];
    const rmp_frame_t frame{type,session_,frameSequence_,clock_,payload,size};
    const size_t encoded=rmp_encode(&frame,wire,sizeof(wire));
    if (!encoded || port.write(wire,encoded)!=encoded) return false;
    ++frameSequence_;
    return true;
  }

  template<class SerialPort>
  void sendManagement(SerialPort &port, const Snapshot &s) {
    if (management_==1) {
      char hello[640];
      const int n=std::snprintf(hello,sizeof(hello),
        "{\"target\":\"teensy40\",\"build_id\":\"%s\",\"schema_id\":1,"
        "\"channels\":32,\"sample_rate_hz\":%lu,\"samples_per_frame\":1,"
        "\"stream_enabled\":%s,\"source\":\"drehmflight-control\","
        "\"safe_to_flash\":%s,\"device_id\":\"%s\","
        "\"capabilities\":[\"telemetry\",\"state\",\"parameters\",\"stream-control\",\"logs\"],"
        "\"parameter_count\":%u,\"parameter_paging\":true}",
        buildId,static_cast<unsigned long>(sampleRate_),streamEnabled_ ? "true" : "false",
        s.safeToFlash ? "true" : "false",deviceId_,parameterCount_);
      if (n>0 && n<static_cast<int>(sizeof(hello)) &&
          send(port,RMP_HELLO,reinterpret_cast<const uint8_t *>(hello),n)) ++management_;
    } else if (management_==2) {
      uint8_t heartbeat[12];
      rmp_put_u32(heartbeat,sampleSequence_);
      rmp_put_u32(heartbeat+4,droppedSamples_);
      rmp_put_u32(heartbeat+8,sampleSequence_);
      if (send(port,RMP_HEARTBEAT,heartbeat,sizeof(heartbeat))) ++management_;
    } else {
      // State IDs match this firmware's supplied application profile only.
      uint8_t state[8+stateCount*8]={0};
      rmp_put_u32(state,1); state[4]=stateCount;
      for (unsigned i=0;i<stateCount;++i) {
        uint8_t *entry=state+8+8*i;
        rmp_put_u16(entry,i+1);
        entry[2]=((i>=41 && i<=43) || i==45 || (i>=48 && i<=55) || i==57) ? 1 :
          ((i<6 || i==8 || i==9 || i==12 || i==13 || (i>=18 && i<=21) ||
            i==34 || (i>=36 && i<=38) || i==47) ? 3 : 2);
        uint32_t bits=s.state[i];
        if (i==2) bits=streamEnabled_; // Current RemoteMCU web expects STATE ID 3.
        if (i==4) bits=s.safeToFlash;
        if (i==6) bits=droppedSamples_;
        if (i==7) bits=sampleRate_;
        rmp_put_u32(entry+4,bits);
      }
      if (send(port,17,state,sizeof(state))) management_=0;
    }
  }

  static void receive(const rmp_frame_t *frame,const uint8_t *,size_t,void *context) {
    Telemetry &self=*static_cast<Telemetry *>(context);
    if (frame->boot_id!=self.session_ || self.replySize_) return;
    if (frame->type==68) { self.deviceCommand(*frame); return; }
    if (self.handler_ && (frame->type==64 || frame->type==65 || frame->type==66 ||
                         frame->type==70 || frame->type==72)) {
      self.replySize_=self.handler_(frame,self.reply_,self.safeToConfigure_,self.context_);
      self.replyType_=frame->type==70 ? 71 : frame->type==72 ? 73 : 67;
      return;
    }
    if (frame->type!=RMP_PING || frame->payload_length>64) return;
    rmp_put_u32(self.reply_,frame->sequence);
    if (frame->payload_length) std::memcpy(self.reply_+4,frame->payload,frame->payload_length);
    self.replySize_=frame->payload_length+4; self.replyType_=RMP_PONG;
  }

  void deviceCommand(const rmp_frame_t &f) {
    if (f.payload_length!=16) return;
    const uint8_t *q=f.payload; const uint8_t op=q[8];
    const uint32_t arg=rmp_get_u32(q+12);
    uint8_t status=0; uint32_t rate=sampleRate_; bool enabled=streamEnabled_;
    if (q[9] || q[10] || q[11] || op>3 || ((op==0 || op==3) && arg)) status=10;
    else if ((op==1 || op==2) && !safeToConfigure_) status=6;
    else if (op==1) { if (arg>1) status=4; else enabled=arg!=0; }
    else if (op==2) { if (arg!=100 && arg!=200 && arg!=500 && arg!=1000) status=4; else rate=arg; }
    else if (op==3) status=6; // No log producer is advertised by this application.
    std::memset(reply_,0,24); std::memcpy(reply_,q,8);
    reply_[8]=status; reply_[9]=op; reply_[10]=enabled;
    if (!status && (enabled!=streamEnabled_ || rate!=sampleRate_)) {
      pendingSession_=nextSession();
      pendingRate_=rate; pendingEnabled_=enabled;
    }
    rmp_put_u32(reply_+12,rate);
    rmp_put_u32(reply_+16,pendingSession_ ? pendingSession_ : session_);
    replySize_=24; replyType_=69;
  }

  rmp_decoder_t decoder_{};
  uint64_t clock_=0;
  uint32_t previousMicros_=0,session_=0,sessionSerial_=0,frameSequence_=0;
  bool sessionSeedReady_=false;
  static constexpr unsigned motorCapacity=16;
  MotorEvent motorEvents_[motorCapacity]{};
  unsigned motorHead_=0,motorCount_=0,lastMotorSignature_=0;
  bool motorObserved_=false;
  uint32_t motorSequence_=0,motorOverwritten_=0,lastMotorLog_=0;
  static constexpr unsigned laserCapacity=8;
  static constexpr uint32_t laserAfterWindowUs=200000;
  LaserPoseEvent laserEvents_[laserCapacity]{};
  unsigned laserHead_=0,laserCount_=0;
  uint32_t laserPulseCount_=0,laserPulseUs_=0,laserOverwritten_=0,lastLaserLog_=0;
  bool laserWaiting_=false;
  float laserCorrectionDeg_=0,laserCorrectionRateDps_=0;
  uint32_t laserVisionUpdates_=0;
  uint32_t sampleSequence_=0,droppedSamples_=0,lastSample_=0,lastManagement_=0;
  bool wasConnected_=false,lastSafe_=false;
  unsigned management_=0;
  char deviceId_[32]="teensy40-unknown";
  uint8_t reply_[568]{};
  uint16_t replySize_=0;
  uint8_t replyType_=0;
  RequestHandler handler_=nullptr;
  void *context_=nullptr;
  unsigned parameterCount_=0;
  bool safeToConfigure_=false,streamEnabled_=true,pendingEnabled_=true;
  uint32_t sampleRate_=100,pendingRate_=100,pendingSession_=0;
};
} // namespace remote_mcu
