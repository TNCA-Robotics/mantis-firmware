#pragma once
#include "Preferences.h"
#include <map>

using esp_err_t = int;
using nvs_handle_t = int;
constexpr int ESP_OK = 0, ESP_FAIL = -1, ESP_ERR_NVS_NOT_FOUND = 1, NVS_READWRITE = 2;
namespace fakenvs {
inline std::map<std::string, std::string> strings;
inline std::map<std::string, uint32_t> counters;
inline bool failRead = false;
}
inline int nvs_open(const char*, int, nvs_handle_t *handle) { *handle = 1; return ESP_OK; }
inline void nvs_close(nvs_handle_t) {}
inline int nvs_commit(nvs_handle_t) { return fakeprefs::failWrite ? ESP_FAIL : ESP_OK; }
inline int nvs_get_str(nvs_handle_t, const char *key, char *out, size_t *size) {
  if (fakenvs::failRead || fakenvs::counters.count(key)) return ESP_FAIL;
  auto found = fakenvs::strings.find(key);
  if (found == fakenvs::strings.end()) return ESP_ERR_NVS_NOT_FOUND;
  size_t length = found->second.size() + 1;
  if (*size < length) return ESP_FAIL;
  memcpy(out, found->second.c_str(), length); *size = length; return ESP_OK;
}
inline int nvs_get_u32(nvs_handle_t, const char *key, uint32_t *out) {
  if (fakenvs::failRead || fakenvs::strings.count(key)) return ESP_FAIL;
  auto found = fakenvs::counters.find(key);
  if (found == fakenvs::counters.end()) return ESP_ERR_NVS_NOT_FOUND;
  *out = found->second; return ESP_OK;
}
inline int nvs_set_str(nvs_handle_t, const char *key, const char *value) {
  if (fakeprefs::failWrite) return ESP_FAIL;
  fakenvs::strings[key] = value; fakenvs::counters.erase(key); return ESP_OK;
}
inline int nvs_set_u32(nvs_handle_t, const char *key, uint32_t value) {
  if (fakeprefs::failWrite) return ESP_FAIL;
  fakenvs::counters[key] = value; fakenvs::strings.erase(key); return ESP_OK;
}
inline int nvs_erase_key(nvs_handle_t, const char *key) {
  if (fakeprefs::failWrite) return ESP_FAIL;
  if (!strcmp(key, "network")) { fakeprefs::bytes.clear(); return ESP_OK; }
  return fakenvs::strings.erase(key) || fakenvs::counters.erase(key) ? ESP_OK : ESP_ERR_NVS_NOT_FOUND;
}
