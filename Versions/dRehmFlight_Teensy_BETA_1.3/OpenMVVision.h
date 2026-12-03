#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>

namespace tricopter {

// OpenMV N6 UART7 pose frame. The protocol is defined by the OpenMV project
// at /Users/caixc/Documents/OpenCode/openmv_apriltag_n6/PROTOCOL.md.
struct OpenMVVisionPose {
  bool frameValid = false;      // CRC/header/version/type accepted.
  bool valid = false;           // A usable pose for the configured tag.
  bool filtered = false;
  uint16_t sequence = 0;
  uint8_t tagId = 255;
  uint32_t boardTimeMs = 0;
  uint32_t receivedUs = 0;
  float x = 0, y = 0, z = 0;
  float qw = 1, qx = 0, qy = 0, qz = 0;
  float imageYawDeg = 0, tiltDeg = 0, tiltDirectionDeg = 0;
  float confidence = 0, fps = 0, height = 0;
};

class OpenMVVisionReceiver {
 public:
  static constexpr uint8_t header0 = 0xaa;
  static constexpr uint8_t header1 = 0x55;
  static constexpr uint8_t tail0 = 0x5a;
  static constexpr uint8_t tail1 = 0xa5;
  static constexpr uint8_t protocolVersion = 1;
  static constexpr uint8_t poseType = 1;
  static constexpr unsigned frameSize = 68;

  enum class Event : uint8_t { None, Pose, Heartbeat, BadFrame };

  void reset() {
    used_ = 0;
    latest_ = OpenMVVisionPose{};
    latest_.tagId = 255;
    lastValid_ = OpenMVVisionPose{};
    lastValid_.tagId = 255;
    lastFrameUs_ = 0;
    lastValidPoseUs_ = 0;
    haveSequence_ = false;
    frameCount_ = crcErrors_ = badFrames_ = invalidPoses_ = lostFrames_ = 0;
  }

  void setAcceptedTag(uint8_t tagId) { acceptedTagId_ = tagId; }
  uint8_t acceptedTag() const { return acceptedTagId_; }

  template <class Port>
  unsigned poll(Port &port, uint32_t nowUs, unsigned maxBytes = 48) {
    unsigned consumed = 0;
    while (consumed < maxBytes && port.available() > 0) {
      consume(static_cast<uint8_t>(port.read()), nowUs);
      ++consumed;
    }
    return consumed;
  }

  Event consume(uint8_t byte, uint32_t nowUs) {
    if (used_ == 0) {
      if (byte == header0) {
        frame_[0] = byte;
        used_ = 1;
      }
      return Event::None;
    }
    if (used_ == 1) {
      if (byte == header1) {
        frame_[1] = byte;
        used_ = 2;
      } else {
        used_ = byte == header0 ? 1 : 0;
        if (used_) frame_[0] = header0;
      }
      return Event::None;
    }

    frame_[used_++] = byte;
    if (used_ < frameSize) return Event::None;

    const Event event = decodeFrame(nowUs);
    if (event == Event::BadFrame) resyncAfterBadFrame();
    else used_ = 0;
    return event;
  }

  const OpenMVVisionPose &latest() const { return latest_; }
  const OpenMVVisionPose &lastValid() const { return lastValid_; }
  // Brief invalid heartbeats must not erase an otherwise fresh pose. The
  // controller may use the last accepted pose until maxAge expires, while
  // telemetry still shows latest() and its explicit invalid/zero values.
  const OpenMVVisionPose &controlPose() const {
    return latest_.valid ? latest_ : lastValid_;
  }

  bool online(uint32_t nowUs, uint32_t timeoutUs = 120000) const {
    return lastFrameUs_ != 0 && static_cast<uint32_t>(nowUs - lastFrameUs_) <= timeoutUs;
  }

  bool poseFresh(uint32_t nowUs, uint32_t timeoutUs = 120000,
                 float minConfidence = 0.05f) const {
    const OpenMVVisionPose &pose = controlPose();
    return pose.frameValid && pose.valid && lastValidPoseUs_ != 0 &&
           static_cast<uint32_t>(nowUs - lastValidPoseUs_) <= timeoutUs &&
           std::isfinite(minConfidence) && pose.confidence >= minConfidence;
  }

  uint32_t frameCount() const { return frameCount_; }
  uint32_t crcErrors() const { return crcErrors_; }
  uint32_t badFrames() const { return badFrames_; }
  uint32_t invalidPoses() const { return invalidPoses_; }
  uint32_t lostFrames() const { return lostFrames_; }
  uint32_t lastFrameUs() const { return lastFrameUs_; }
  uint32_t lastValidPoseUs() const { return lastValidPoseUs_; }

  static uint16_t crc16Ccitt(const uint8_t *data, unsigned length) {
    uint16_t crc = 0xffff;
    for (unsigned index = 0; index < length; ++index) {
      crc ^= static_cast<uint16_t>(data[index]) << 8;
      for (unsigned bit = 0; bit < 8; ++bit)
        crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                             : static_cast<uint16_t>(crc << 1);
    }
    return crc;
  }

 private:
  static uint16_t u16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | static_cast<uint16_t>(p[1]) << 8;
  }
  static uint32_t u32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           static_cast<uint32_t>(p[1]) << 8 |
           static_cast<uint32_t>(p[2]) << 16 |
           static_cast<uint32_t>(p[3]) << 24;
  }
  static float f32(const uint8_t *p) {
    float value;
    std::memcpy(&value, p, sizeof(value));
    return value;
  }
  static bool finitePose(const OpenMVVisionPose &p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
           std::isfinite(p.qw) && std::isfinite(p.qx) && std::isfinite(p.qy) &&
           std::isfinite(p.qz) && std::isfinite(p.imageYawDeg) &&
           std::isfinite(p.tiltDeg) && std::isfinite(p.tiltDirectionDeg) &&
           std::isfinite(p.confidence) && std::isfinite(p.fps) &&
           std::isfinite(p.height);
  }

  Event decodeFrame(uint32_t nowUs) {
    if (frame_[0] != header0 || frame_[1] != header1 ||
        frame_[2] != protocolVersion || frame_[3] != poseType ||
        frame_[66] != tail0 || frame_[67] != tail1) {
      ++badFrames_;
      return Event::BadFrame;
    }
    const uint16_t receivedCrc = u16(frame_ + 64);
    if (receivedCrc != crc16Ccitt(frame_, 64)) {
      ++crcErrors_;
      ++badFrames_;
      return Event::BadFrame;
    }

    OpenMVVisionPose decoded{};
    decoded.frameValid = true;
    decoded.sequence = u16(frame_ + 4);
    decoded.filtered = (frame_[6] & 0x02) != 0;
    decoded.valid = (frame_[6] & 0x01) != 0;
    decoded.tagId = frame_[7];
    decoded.boardTimeMs = u32(frame_ + 8);
    decoded.x = f32(frame_ + 12);
    decoded.y = f32(frame_ + 16);
    decoded.z = f32(frame_ + 20);
    decoded.qw = f32(frame_ + 24);
    decoded.qx = f32(frame_ + 28);
    decoded.qy = f32(frame_ + 32);
    decoded.qz = f32(frame_ + 36);
    decoded.imageYawDeg = f32(frame_ + 40);
    decoded.tiltDeg = f32(frame_ + 44);
    decoded.tiltDirectionDeg = f32(frame_ + 48);
    decoded.confidence = f32(frame_ + 52);
    decoded.fps = f32(frame_ + 56);
    decoded.height = f32(frame_ + 60);
    decoded.receivedUs = nowUs;

    if (haveSequence_) {
      const uint16_t delta = static_cast<uint16_t>(decoded.sequence - lastSequence_);
      if (delta > 1 && delta < 0x8000)
        lostFrames_ += static_cast<uint32_t>(delta - 1);
    }
    haveSequence_ = true;
    lastSequence_ = decoded.sequence;
    ++frameCount_;
    lastFrameUs_ = nowUs;

    if (decoded.valid) {
      const float qn = decoded.qw * decoded.qw + decoded.qx * decoded.qx +
                       decoded.qy * decoded.qy + decoded.qz * decoded.qz;
      const bool valid = decoded.tagId == acceptedTagId_ && finitePose(decoded) &&
          decoded.confidence >= 0 && decoded.confidence <= 1 &&
          decoded.height > 0.05f && decoded.height < 10.0f &&
          std::fabs(decoded.x) < 10.0f && std::fabs(decoded.y) < 10.0f &&
          std::fabs(decoded.z) < 10.0f && qn >= 0.25f && qn <= 4.0f;
      if (valid) {
        const float inv = 1.0f / std::sqrt(qn);
        decoded.qw *= inv;
        decoded.qx *= inv;
        decoded.qy *= inv;
        decoded.qz *= inv;
        latest_ = decoded;
        lastValid_ = decoded;
        lastValidPoseUs_ = nowUs;
        return Event::Pose;
      }
      ++invalidPoses_;
      decoded.valid = false;
    }

    // An invalid heartbeat is still useful for proving that the camera/UART is
    // alive, but it can never keep a position-hold controller active.
    latest_ = decoded;
    return Event::Heartbeat;
  }

  void resyncAfterBadFrame() {
    unsigned start = frameSize;
    for (unsigned i = 1; i + 1 < frameSize; ++i) {
      if (frame_[i] == header0 && frame_[i + 1] == header1) {
        start = i;
        break;
      }
    }
    if (start < frameSize) {
      const unsigned remaining = frameSize - start;
      std::memmove(frame_, frame_ + start, remaining);
      used_ = remaining;
    } else if (frame_[frameSize - 1] == header0) {
      frame_[0] = header0;
      used_ = 1;
    } else {
      used_ = 0;
    }
  }

  uint8_t frame_[frameSize]{};
  unsigned used_ = 0;
  uint8_t acceptedTagId_ = 0;
  OpenMVVisionPose latest_{};
  OpenMVVisionPose lastValid_{};
  uint16_t lastSequence_ = 0;
  bool haveSequence_ = false;
  uint32_t lastFrameUs_ = 0, lastValidPoseUs_ = 0;
  uint32_t frameCount_ = 0, crcErrors_ = 0, badFrames_ = 0;
  uint32_t invalidPoses_ = 0, lostFrames_ = 0;
};

}  // namespace tricopter
