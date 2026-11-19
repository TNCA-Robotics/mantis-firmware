#pragma once
#include <stddef.h>

namespace mantis {
constexpr size_t MaxFrame = 768; // Bytes excluding LF; CR in CRLF counts towards this limit.
enum class FrameResult { None, Ready, TooLong, InvalidByte };
struct LineReceiver {
  char data[MaxFrame + 1] = {};
  size_t size = 0;
  bool dropping = false, invalid = false;
  FrameResult push(char c) {
    if (c == '\n') {
      FrameResult result = dropping ? (invalid ? FrameResult::InvalidByte : FrameResult::TooLong) : FrameResult::Ready;
      if (size && data[size - 1] == '\r') --size;
      data[size] = 0;
      if (!dropping && size == 0) result = FrameResult::None;
      size = 0; dropping = invalid = false;
      return result;
    }
    if (dropping) return FrameResult::None;
    if (c == 0 || (static_cast<unsigned char>(c) < 32 && c != '\r' && c != '\t')) {
      dropping = invalid = true;
    } else if (size == MaxFrame) dropping = true;
    else data[size++] = c;
    return FrameResult::None;
  }
};
}
