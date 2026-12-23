#pragma once
#include <algorithm>
#include <cstring>
#include <string>
struct LittleFSState {
  std::string contents;
  bool present = true, readable = true;
  int mounts = 0, unmounts = 0, closes = 0;
};
extern LittleFSState fsState;
class File {
  size_t offset = 0;

public:
  explicit operator bool() const { return fsState.readable; }
  int read() {
    return offset < fsState.contents.size()
               ? static_cast<unsigned char>(fsState.contents[offset++])
               : -1;
  }
  size_t readBytes(char *dst, size_t count) {
    count = std::min(count, fsState.contents.size() - offset);
    memcpy(dst, fsState.contents.data() + offset, count);
    offset += count;
    return count;
  }
  void close() { ++fsState.closes; }
};
struct LittleFSClass {
  bool begin() {
    ++fsState.mounts;
    return true;
  }
  void end() { ++fsState.unmounts; }
  bool exists(const char *) { return fsState.present; }
  File open(const char *, const char *) { return File(); }
};
extern LittleFSClass LittleFS;
