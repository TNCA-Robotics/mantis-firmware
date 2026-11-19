#pragma once
#include "firmware.h"
#include <math.h>
#include <string.h>

namespace mantis {
inline Error numberField(JsonObjectConst c, const char *key, double &out) {
  if (!c.containsKey(key)) return Error::Missing;
  JsonVariantConst v = c[key];
  if (!v.is<double>() || v.is<bool>()) return Error::Type;
  out = v.as<double>();
  return isfinite(out) ? Error::Ok : Error::Range;
}
inline Error integerField(JsonObjectConst c, const char *key, int low, int high, int &out) {
  double value; Error e = numberField(c, key, value); if (e != Error::Ok) return e;
  if (value < low || value > high || floor(value) != value) return Error::Range;
  out = int(value); return Error::Ok;
}
inline Error stringField(JsonObjectConst c, const char *key, const char *&out, size_t maximum) {
  if (!c.containsKey(key)) return Error::Missing;
  if (!c[key].is<const char *>()) return Error::Type;
  out = c[key].as<const char *>();
  return strlen(out) <= maximum ? Error::Ok : Error::Range;
}
inline Error boolField(JsonObjectConst c, const char *key, bool &out) {
  if (!c.containsKey(key)) return Error::Missing;
  if (!c[key].is<bool>()) return Error::Type;
  out = c[key].as<bool>(); return Error::Ok;
}
// ArduinoJson accepts trailing input. Require exactly one complete JSON object per frame.
inline bool singleObjectFrame(const char *p) {
  bool quoted = false, escaped = false, began = false, ended = false;
  int depth = 0;
  for (; *p; ++p) {
    char c = *p;
    if (ended) { if (c != ' ' && c != '\t' && c != '\r' && c != '\n') return false; continue; }
    if (!began) { if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue; if (c != '{') return false; began = true; }
    if (quoted) { if (escaped) escaped = false; else if (c == '\\') escaped = true; else if (c == '"') quoted = false; continue; }
    if (c == '"') quoted = true;
    else if (c == '{' || c == '[') { if (++depth > 6) return false; }
    else if (c == '}' || c == ']') { if (--depth < 0) return false; if (depth == 0) ended = true; }
  }
  return began && ended && !quoted;
}
}
