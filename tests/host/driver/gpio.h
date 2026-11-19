#pragma once
#include "Arduino.h"
using gpio_num_t=int;
constexpr int GPIO_MODE_OUTPUT=1;
namespace fakegpio { inline std::vector<std::string> operations; }
inline int gpio_set_level(int pin,int value){fakegpio::operations.push_back("level:"+std::to_string(pin)+":"+std::to_string(value));return 0;}
inline int gpio_set_direction(int pin,int value){fakegpio::operations.push_back("direction:"+std::to_string(pin)+":"+std::to_string(value));return 0;}
