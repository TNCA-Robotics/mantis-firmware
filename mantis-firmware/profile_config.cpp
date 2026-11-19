#include "firmware.h"
#include <nvs.h>

namespace mantis {
static constexpr const char *ProfileKey = "gripper_profile";
static constexpr const char *EpochKey = "task_generation";
static constexpr const char *SelectKey = "select_gripper";

// 使用原生 NVS 返回码区分首次上电、内容损坏和存储读取失败。
static esp_err_t readCounter(nvs_handle_t handle, const char *key, uint32_t &value) {
  value = 0;
  esp_err_t error = nvs_get_u32(handle, key, &value);
  return error == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : error;
}
bool loadProfile() {
  mapping::active = state.storedProfile = nullptr;
  nvs_handle_t handle;
  if (nvs_open("mantis", NVS_READWRITE, &handle) != ESP_OK) return false;
  uint32_t select = 0;
  char name[24] = {};
  size_t length = sizeof(name);
  esp_err_t field = nvs_get_str(handle, ProfileKey, name, &length);
  const bool missing = field == ESP_ERR_NVS_NOT_FOUND;
  if (field == ESP_OK) state.storedProfile = mapping::findProfile(name);
  bool ok = readCounter(handle, EpochKey, state.taskGeneration) == ESP_OK &&
            readCounter(handle, SelectKey, select) == ESP_OK && select == 0 &&
            (missing || state.storedProfile);
  nvs_close(handle);
  if (ok) mapping::active = missing ? &mapping::GripperA : state.storedProfile;
  state.profileRestart = false;
  return ok;
}
// 先持久化任务代次，再修改机械型号。两次写入之间掉电也不会重新启用旧动作。
static esp_err_t invalidateTasks(nvs_handle_t handle) {
  uint32_t generation;
  esp_err_t error = readCounter(handle, EpochKey, generation);
  if (error != ESP_OK || generation == UINT32_MAX) return ESP_FAIL;
  error = nvs_set_u32(handle, EpochKey, generation + 1);
  if (error == ESP_OK) error = nvs_commit(handle);
  if (error == ESP_OK) state.taskGeneration = generation + 1;
  return error;
}
static esp_err_t eraseOptional(nvs_handle_t handle, const char *key) {
  esp_err_t error = nvs_erase_key(handle, key);
  return error == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : error;
}
Error storeProfile(const mapping::GripperProfile &next) {
  nvs_handle_t handle;
  if (nvs_open("mantis", NVS_READWRITE, &handle) != ESP_OK) return Error::Io;
  esp_err_t error = ESP_OK;
  const auto *previous = state.storedProfile ? state.storedProfile : mapping::active;
  if (previous != &next)
    error = invalidateTasks(handle);
  if (error == ESP_OK) error = nvs_set_str(handle, ProfileKey, next.name);
  if (error == ESP_OK) error = nvs_commit(handle);
  if (error == ESP_OK) {
    error = eraseOptional(handle, SelectKey);
    if (error == ESP_OK) error = nvs_commit(handle);
  }
  nvs_close(handle);
  if (error != ESP_OK) return Error::Io;
  state.storedProfile = &next;
  state.profileRestart = mapping::active != &next;
  return Error::Ok;
}
Error resetConfiguration(bool factory) {
  nvs_handle_t handle;
  if (nvs_open("mantis", NVS_READWRITE, &handle) != ESP_OK) return Error::Io;
  esp_err_t error = ESP_OK;
  if (factory) {
    error = invalidateTasks(handle);
    if (error == ESP_OK && (mapping::active != &mapping::GripperA || state.storedProfile == &mapping::LegacyGripper))
      error = nvs_set_u32(handle, SelectKey, 1);
    if (error == ESP_OK) error = nvs_commit(handle);
    if (error == ESP_OK) error = eraseOptional(handle, ProfileKey);
  }
  if (error == ESP_OK) error = eraseOptional(handle, "network");
  if (error == ESP_OK) error = nvs_commit(handle);
  nvs_close(handle);
  if (error != ESP_OK) return Error::Io;
  if (factory) { state.storedProfile = nullptr; state.profileRestart = true; }
  return Error::Ok;
}
}
