// R2R wire format codec.
//
// This module is intentionally *pure*: it depends only on the C++17 standard
// library (no ROS, no Zenoh). That keeps it independently testable and makes
// the byte layout the single source of truth for egress/ingress.
//
// Layout (all integers little-endian):
//   offset 0      3   magic "R2R"
//   offset 3      1   version (1)
//   offset 4      4   type-name length N (u32)
//   offset 8      N   UTF-8 ROS type name, e.g. "std_msgs/msg/String"
//   offset 8+N    ..  ROS CDR payload
#ifndef R2R_WIRE_HPP
#define R2R_WIRE_HPP

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace r2r {
namespace wire {

inline constexpr std::uint8_t kMagic0 = 'R';
inline constexpr std::uint8_t kMagic1 = '2';
inline constexpr std::uint8_t kMagic2 = 'R';
inline constexpr std::uint8_t kVersion = 1;

// magic(3) + version(1) + type-name length(4)
inline constexpr std::size_t kFixedHeaderSize = 8;
// A valid CDR payload always has the 4-byte encapsulation header.
inline constexpr std::size_t kMinCdrSize = 4;
// Defensive upper bound. Real ROS type names are tens of bytes; this stops a
// corrupt length field from triggering huge allocations or reads.
inline constexpr std::uint32_t kMaxTypeNameLength = 4096;

enum class DecodeError : std::uint8_t {
  None = 0,
  TooShort,                 // fewer than 4 bytes (or 8 for the length field)
  BadMagic,                 // bytes 0..2 are not "R2R"
  BadVersion,               // byte 3 is not kVersion
  TypeNameLengthOutOfRange, // N == 0, N > kMaxTypeNameLength, or N > available
  TypeMismatch,             // type name differs from the subscribed ros_type
  CdrTooShort,              // CDR body is shorter than 4 bytes
};

// Human-readable name, for logs. Defined in wire.cpp.
const char *toString(DecodeError error);

// Prepend the R2R header to a raw CDR payload.
//
// Throws std::invalid_argument when the type name is empty/oversized or the
// CDR payload is too short to be valid.
inline std::vector<std::uint8_t> encode(const std::string &type_name,
                                        const std::uint8_t *cdr,
                                        std::size_t cdr_size) {
  if (type_name.empty()) {
    throw std::invalid_argument("wire::encode: empty type name");
  }
  if (type_name.size() > kMaxTypeNameLength) {
    throw std::invalid_argument("wire::encode: type name exceeds " +
                                std::to_string(kMaxTypeNameLength) + " bytes");
  }
  if (cdr == nullptr || cdr_size < kMinCdrSize) {
    throw std::invalid_argument("wire::encode: CDR payload shorter than 4 bytes");
  }

  const auto n = static_cast<std::uint32_t>(type_name.size());
  std::vector<std::uint8_t> out;
  out.reserve(kFixedHeaderSize + type_name.size() + cdr_size);

  out.push_back(kMagic0);
  out.push_back(kMagic1);
  out.push_back(kMagic2);
  out.push_back(kVersion);
  out.push_back(static_cast<std::uint8_t>(n & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((n >> 8) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((n >> 16) & 0xFFu));
  out.push_back(static_cast<std::uint8_t>((n >> 24) & 0xFFu));
  out.insert(out.end(), type_name.begin(), type_name.end());
  out.insert(out.end(), cdr, cdr + cdr_size);
  return out;
}

// Validate a received payload and locate the CDR body.
//
// On success returns true, sets *cdr_out/*cdr_size_out to the payload after
// the header, sets *error to DecodeError::None. On failure returns false and
// leaves the outputs null/zero. The returned pointer aliases `data`, which
// must outlive its use.
inline bool decode(const std::uint8_t *data,
                   std::size_t size,
                   const std::string &expected_type,
                   const std::uint8_t **cdr_out,
                   std::size_t *cdr_size_out,
                   DecodeError *error) {
  const auto fail = [&](DecodeError reason) {
    if (error != nullptr) *error = reason;
    if (cdr_out != nullptr) *cdr_out = nullptr;
    if (cdr_size_out != nullptr) *cdr_size_out = 0;
    return false;
  };

  if (data == nullptr || size < 4) {
    return fail(DecodeError::TooShort);
  }
  if (data[0] != kMagic0 || data[1] != kMagic1 || data[2] != kMagic2) {
    return fail(DecodeError::BadMagic);
  }
  if (data[3] != kVersion) {
    return fail(DecodeError::BadVersion);
  }
  if (size < kFixedHeaderSize) {
    return fail(DecodeError::TooShort);
  }

  const std::uint32_t n = static_cast<std::uint32_t>(data[4]) |
                          (static_cast<std::uint32_t>(data[5]) << 8) |
                          (static_cast<std::uint32_t>(data[6]) << 16) |
                          (static_cast<std::uint32_t>(data[7]) << 24);

  const std::size_t available = size - kFixedHeaderSize;
  if (n == 0 || n > kMaxTypeNameLength || n > available) {
    return fail(DecodeError::TypeNameLengthOutOfRange);
  }

  const std::string_view actual(reinterpret_cast<const char *>(data + kFixedHeaderSize), n);
  if (actual != expected_type) {
    return fail(DecodeError::TypeMismatch);
  }

  const std::size_t cdr_offset = kFixedHeaderSize + n;
  const std::size_t cdr_length = size - cdr_offset;
  if (cdr_length < kMinCdrSize) {
    return fail(DecodeError::CdrTooShort);
  }

  if (cdr_out != nullptr) *cdr_out = data + cdr_offset;
  if (cdr_size_out != nullptr) *cdr_size_out = cdr_length;
  if (error != nullptr) *error = DecodeError::None;
  return true;
}

// Convenience overload for callers holding a std::vector.
inline bool decode(const std::vector<std::uint8_t> &data,
                   const std::string &expected_type,
                   const std::uint8_t **cdr_out,
                   std::size_t *cdr_size_out,
                   DecodeError *error) {
  return decode(data.data(), data.size(), expected_type, cdr_out, cdr_size_out, error);
}

}  // namespace wire
}  // namespace r2r

#endif  // R2R_WIRE_HPP
