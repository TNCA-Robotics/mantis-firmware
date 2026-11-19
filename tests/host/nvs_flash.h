#pragma once
#include "Preferences.h"
constexpr int ESP_OK=0;
inline int nvs_flash_erase(){fakeprefs::bytes.clear();return ESP_OK;}
inline int nvs_flash_init(){return ESP_OK;}
