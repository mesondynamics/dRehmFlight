#include "../Versions/dRehmFlight_Teensy_BETA_1.3/OpenMVVision.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

using tricopter::OpenMVVisionReceiver;

static void put16(uint8_t *p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
}
static void put32(uint8_t *p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
  p[2] = static_cast<uint8_t>(v >> 16);
  p[3] = static_cast<uint8_t>(v >> 24);
}
static void putf(uint8_t *p, float v) { std::memcpy(p, &v, sizeof(v)); }

static std::array<uint8_t, OpenMVVisionReceiver::frameSize> makeFrame(
    uint16_t seq, bool valid = true, float x = .02f, float y = -.01f,
    float h = .75f, float confidence = .8f) {
  std::array<uint8_t, OpenMVVisionReceiver::frameSize> f{};
  f[0] = 0xaa; f[1] = 0x55; f[2] = 1; f[3] = 1;
  put16(f.data() + 4, seq);
  f[6] = valid ? 3 : 0;
  f[7] = valid ? 0 : 255;
  put32(f.data() + 8, 1000 + seq * 20u);
  putf(f.data() + 12, valid ? x : 0);
  putf(f.data() + 16, valid ? y : 0);
  putf(f.data() + 20, valid ? h : 0);
  putf(f.data() + 24, 1); putf(f.data() + 28, 0);
  putf(f.data() + 32, 0); putf(f.data() + 36, 0);
  putf(f.data() + 40, 0); putf(f.data() + 44, 1); putf(f.data() + 48, 0);
  putf(f.data() + 52, valid ? confidence : 0);
  putf(f.data() + 56, 50); putf(f.data() + 60, valid ? h : 0);
  put16(f.data() + 64, OpenMVVisionReceiver::crc16Ccitt(f.data(), 64));
  f[66] = 0x5a; f[67] = 0xa5;
  return f;
}

template <size_t N>
static OpenMVVisionReceiver::Event feed(OpenMVVisionReceiver &r,
                                         const std::array<uint8_t, N> &f,
                                         uint32_t now) {
  OpenMVVisionReceiver::Event event = OpenMVVisionReceiver::Event::None;
  for (uint8_t byte : f) event = r.consume(byte, now);
  return event;
}

int main() {
  OpenMVVisionReceiver r;
  auto first = makeFrame(10);
  assert(feed(r, first, 100000) == OpenMVVisionReceiver::Event::Pose);
  assert(r.latest().valid && std::fabs(r.latest().x - .02f) < 1e-6f);
  assert(r.poseFresh(100001, 120000, .1f));

  auto second = makeFrame(12, true, .03f, .01f, .76f);
  assert(feed(r, second, 120000) == OpenMVVisionReceiver::Event::Pose);
  assert(r.lostFrames() == 1);

  auto bad = makeFrame(13);
  bad[20] ^= 0x01; // CRC must reject modified payload.
  assert(feed(r, bad, 140000) == OpenMVVisionReceiver::Event::BadFrame);
  assert(r.crcErrors() == 1 && r.badFrames() == 1);
  assert(r.latest().sequence == 12);

  auto heartbeat = makeFrame(14, false);
  assert(feed(r, heartbeat, 160000) == OpenMVVisionReceiver::Event::Heartbeat);
  assert(!r.latest().valid && r.poseFresh(160001, 120000, .1f));
  assert(r.controlPose().valid && std::fabs(r.controlPose().x - .03f) < 1e-6f &&
         std::fabs(r.controlPose().height - .76f) < 1e-6f);

  // A dropped byte must not permanently lose framing; the following clean
  // frame is recovered by the bounded parser resynchronizer.
  auto dropped = makeFrame(15);
  for (size_t i = 0; i < dropped.size(); ++i) {
    if (i == 17) continue;
    r.consume(dropped[i], 180000);
  }
  auto recovered = makeFrame(16, true, -.04f, .02f, .74f);
  assert(feed(r, recovered, 200000) == OpenMVVisionReceiver::Event::Pose);
  assert(r.latest().sequence == 16 && r.lostFrames() >= 2);

  auto nanPose = makeFrame(17);
  putf(nanPose.data() + 52, std::numeric_limits<float>::quiet_NaN());
  put16(nanPose.data() + 64, OpenMVVisionReceiver::crc16Ccitt(nanPose.data(), 64));
  assert(feed(r, nanPose, 220000) == OpenMVVisionReceiver::Event::Heartbeat);
  assert(r.invalidPoses() == 1 && !r.latest().valid);
  assert(r.poseFresh(220001, 120000, .1f));
  assert(r.controlPose().valid && std::fabs(r.controlPose().x + .04f) < 1e-6f);
  assert(!r.poseFresh(400000, 120000, .1f));

  std::puts("OpenMV 68-byte CRC parser, last-valid hold, loss accounting, invalid-pose handling and resync passed");
}
