#pragma once

#include <Arduino.h>

enum class RunMode : uint8_t {
  Normal,
  Test
};

namespace AppConfig {

// Select the active execution mode here.
constexpr RunMode RUN_MODE = RunMode::Normal;

}  // namespace AppConfig
