#pragma once
#include <cstring>
#include <string>
class String {
  std::string value;

public:
  String(const char *s = "") : value(s) {}
  String(std::string s) : value(s) {}
  const char *c_str() const { return value.c_str(); }
  size_t length() const { return value.length(); }
  void trim() {
    auto first = value.find_first_not_of(" \r\n\t");
    value = first == std::string::npos
                ? ""
                : value.substr(first,
                               value.find_last_not_of(" \r\n\t") - first + 1);
  }
  bool startsWith(const char *s) const { return value.rfind(s, 0) == 0; }
  void remove(size_t offset, size_t count) { value.erase(offset, count); }
  friend String operator+(const String &a, const String &b) {
    return a.value + b.value;
  }
};
void delay(unsigned long);
void yield();
