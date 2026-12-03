// Out-of-line helpers for the pure R2R wire codec.
//
// The codec itself lives inline in wire.hpp so it can be exercised by a test
// compiled with a single translation unit (`g++ -Isrc tests/wire_test.cpp`).
// This file only owns the logging string table, which keeps the error enum the
// single source of truth for diagnostics.
#include "wire.hpp"

namespace r2r {
namespace wire {

const char *toString(DecodeError error) {
  switch (error) {
    case DecodeError::None:
      return "ok";
    case DecodeError::TooShort:
      return "payload too short";
    case DecodeError::BadMagic:
      return "bad magic (expected R2R)";
    case DecodeError::BadVersion:
      return "unsupported wire version";
    case DecodeError::TypeNameLengthOutOfRange:
      return "type-name length out of range";
    case DecodeError::TypeMismatch:
      return "type-name mismatch";
    case DecodeError::CdrTooShort:
      return "CDR payload shorter than 4 bytes";
  }
  return "unknown decode error";
}

}  // namespace wire
}  // namespace r2r
