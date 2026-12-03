// Standalone unit tests for the pure wire codec and throttle.
//
// Intentionally dependency-free: no ROS, no Zenoh, no gtest. Build/run with:
//   g++ -std=c++17 -Isrc tests/wire_test.cpp -o /tmp/wire_test && /tmp/wire_test
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "qos.hpp"
#include "wire.hpp"

namespace {

int g_failures = 0;

void check(bool condition, const char *expression, int line) {
  if (!condition) {
    std::fprintf(stderr, "FAIL line %d: %s\n", line, expression);
    ++g_failures;
  }
}

#define CHECK(expr) check((expr), #expr, __LINE__)

using r2r::wire::DecodeError;

// A representative CDR body: 4-byte encapsulation header + some bytes.
std::vector<std::uint8_t> sampleCdr() {
  return {0x00, 0x01, 0x00, 0x00, 'h', 'i', '!', '\0'};
}

void expectDecodeError(const std::vector<std::uint8_t> &data,
                       const std::string &expected_type, DecodeError expected) {
  const std::uint8_t *cdr = reinterpret_cast<const std::uint8_t *>(0x1);
  std::size_t cdr_size = 999;
  DecodeError error = DecodeError::None;
  const bool ok = r2r::wire::decode(data, expected_type, &cdr, &cdr_size, &error);
  CHECK(!ok);
  CHECK(error == expected);
  CHECK(cdr == nullptr);
  CHECK(cdr_size == 0);
}

void testRoundTrip() {
  const std::string type = "std_msgs/msg/String";
  const auto cdr = sampleCdr();
  const auto encoded = r2r::wire::encode(type, cdr.data(), cdr.size());
  CHECK(encoded.size() == r2r::wire::kFixedHeaderSize + type.size() + cdr.size());

  const std::uint8_t *decoded_cdr = nullptr;
  std::size_t decoded_size = 0;
  DecodeError error = DecodeError::BadMagic;
  CHECK(r2r::wire::decode(encoded, type, &decoded_cdr, &decoded_size, &error));
  CHECK(error == DecodeError::None);
  CHECK(decoded_size == cdr.size());
  CHECK(decoded_cdr == encoded.data() + r2r::wire::kFixedHeaderSize + type.size());
  CHECK(std::equal(cdr.begin(), cdr.end(), decoded_cdr));
}

// The byte layout is a cross-language contract: lock it down explicitly.
void testLayout() {
  const std::string type = "std_msgs/msg/String";
  const auto cdr = sampleCdr();
  const auto encoded = r2r::wire::encode(type, cdr.data(), cdr.size());

  CHECK(encoded[0] == 'R');
  CHECK(encoded[1] == '2');
  CHECK(encoded[2] == 'R');
  CHECK(encoded[3] == r2r::wire::kVersion);
  CHECK(encoded[3] == 1);

  const std::uint32_t n = static_cast<std::uint32_t>(encoded[4]) |
                          (static_cast<std::uint32_t>(encoded[5]) << 8) |
                          (static_cast<std::uint32_t>(encoded[6]) << 16) |
                          (static_cast<std::uint32_t>(encoded[7]) << 24);
  CHECK(n == type.size());
  CHECK(std::string(encoded.begin() + 8, encoded.begin() + 8 + n) == type);
  CHECK(std::equal(cdr.begin(), cdr.end(), encoded.begin() + 8 + n));
}

void testEncodeRejects() {
  const auto cdr = sampleCdr();
  bool threw = false;
  try {
    r2r::wire::encode("", cdr.data(), cdr.size());
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  CHECK(threw);

  threw = false;
  try {
    const std::string too_long(r2r::wire::kMaxTypeNameLength + 1, 'x');
    r2r::wire::encode(too_long, cdr.data(), cdr.size());
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  CHECK(threw);

  threw = false;
  try {
    r2r::wire::encode("std_msgs/msg/String", nullptr, cdr.size());
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  CHECK(threw);

  threw = false;
  try {
    r2r::wire::encode("std_msgs/msg/String", cdr.data(), 3);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  CHECK(threw);
}

void testDecodeRejects() {
  const std::string type = "std_msgs/msg/String";
  const auto cdr = sampleCdr();
  const auto good = r2r::wire::encode(type, cdr.data(), cdr.size());

  // Too short / null.
  expectDecodeError({}, type, DecodeError::TooShort);
  expectDecodeError({'R', '2', 'R'}, type, DecodeError::TooShort);

  // Bad magic (bytes 0..2).
  {
    auto bad = good;
    bad[0] = 'X';
    expectDecodeError(bad, type, DecodeError::BadMagic);
  }

  // Bad version (byte 3).
  {
    auto bad = good;
    bad[3] = 2;
    expectDecodeError(bad, type, DecodeError::BadVersion);
  }

  // Type-name length N == 0.
  {
    std::vector<std::uint8_t> bad = {'R', '2', 'R', 1, 0, 0, 0, 0};
    expectDecodeError(bad, type, DecodeError::TypeNameLengthOutOfRange);
  }

  // Type-name length N > kMaxTypeNameLength (and <= available buffer).
  {
    std::vector<std::uint8_t> bad(r2r::wire::kFixedHeaderSize + 5000 + 4, 0);
    bad[0] = 'R';
    bad[1] = '2';
    bad[2] = 'R';
    bad[3] = 1;
    const std::uint32_t n = 5000;
    bad[4] = static_cast<std::uint8_t>(n & 0xFF);
    bad[5] = static_cast<std::uint8_t>((n >> 8) & 0xFF);
    bad[6] = 0;
    bad[7] = 0;
    expectDecodeError(bad, type, DecodeError::TypeNameLengthOutOfRange);
  }

  // Type-name length claims more bytes than the payload holds (truncation).
  {
    std::vector<std::uint8_t> bad = {'R', '2', 'R', 1, 100, 0, 0, 0, 'a', 'b'};
    expectDecodeError(bad, type, DecodeError::TypeNameLengthOutOfRange);
  }

  // Type name present but different from the subscribed type.
  expectDecodeError(good, "std_msgs/msg/Int32", DecodeError::TypeMismatch);
  {
    auto other_type = r2r::wire::encode("std_msgs/msg/Int32", cdr.data(), cdr.size());
    expectDecodeError(other_type, type, DecodeError::TypeMismatch);
  }

  // CDR body shorter than 4 bytes (header + type + only 3 payload bytes).
  {
    const std::vector<std::uint8_t> bad(good.begin(),
                                        good.begin() + 8 + type.size() + 3);
    expectDecodeError(bad, type, DecodeError::CdrTooShort);
  }

  // Exactly 4 CDR bytes is the minimum accepted body.
  {
    const std::vector<std::uint8_t> minimal_cdr = {0, 0, 0, 0};
    const auto minimal = r2r::wire::encode(type, minimal_cdr.data(), minimal_cdr.size());
    const std::uint8_t *out = nullptr;
    std::size_t out_size = 0;
    DecodeError error = DecodeError::BadMagic;
    CHECK(r2r::wire::decode(minimal, type, &out, &out_size, &error));
    CHECK(error == DecodeError::None);
    CHECK(out_size == 4);
  }
}

void testLargePayload() {
  const std::string type = "sensor_msgs/msg/Image";
  std::vector<std::uint8_t> cdr(1024 * 1024, 0xA5);
  cdr[0] = 0x00;
  cdr[1] = 0x01;
  cdr[2] = 0x00;
  cdr[3] = 0x00;

  const auto encoded = r2r::wire::encode(type, cdr.data(), cdr.size());
  const std::uint8_t *decoded = nullptr;
  std::size_t decoded_size = 0;
  DecodeError error = DecodeError::BadMagic;
  CHECK(r2r::wire::decode(encoded, type, &decoded, &decoded_size, &error));
  CHECK(error == DecodeError::None);
  CHECK(decoded_size == cdr.size());
  CHECK(std::equal(cdr.begin(), cdr.end(), decoded));
}

void testThrottle() {
  using Clock = r2r::Throttle::Clock;
  using std::chrono::milliseconds;
  using std::chrono::seconds;

  // Unlimited: every sample is admitted.
  {
    r2r::Throttle throttle(std::nullopt);
    CHECK(throttle.unlimited());
    const auto start = throttle.startTime();
    CHECK(throttle.allow(start));
    CHECK(throttle.allow(start + seconds(10)));
  }

  // Mirrors the reference average-frequency expectations (10 Hz).
  {
    r2r::Throttle throttle(10.0);
    const auto start = throttle.startTime();
    CHECK(!throttle.allow(start));
    CHECK(!throttle.allow(start + milliseconds(99)));
    CHECK(throttle.allow(start + milliseconds(100)));
    CHECK(!throttle.allow(start + milliseconds(199)));
    CHECK(throttle.allow(start + milliseconds(200)));
    CHECK(throttle.allow(start + milliseconds(1001)));
    CHECK(!throttle.allow(start + milliseconds(1002)));
    CHECK(throttle.allow(start + milliseconds(1101)));
  }

  // Sub-hertz limit with continuous 100 ms input admits four samples.
  {
    r2r::Throttle throttle(0.5);
    const auto start = throttle.startTime();
    int admitted = 0;
    for (int i = 0; i <= 100; ++i) {
      if (throttle.allow(start + milliseconds(i * 100))) ++admitted;
    }
    CHECK(admitted == 4);
  }

  // A non-positive limit is treated as unlimited instead of dividing by zero.
  {
    r2r::Throttle throttle(0.0);
    CHECK(throttle.unlimited());
    CHECK(throttle.allow(Clock::now()));
  }
}

}  // namespace

int main() {
  testRoundTrip();
  testLayout();
  testEncodeRejects();
  testDecodeRejects();
  testLargePayload();
  testThrottle();

  if (g_failures == 0) {
    std::printf("wire_test: all checks passed\n");
    return 0;
  }
  std::fprintf(stderr, "wire_test: %d check(s) failed\n", g_failures);
  return 1;
}
