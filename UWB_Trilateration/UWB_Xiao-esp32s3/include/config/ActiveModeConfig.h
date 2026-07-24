#pragma once

#include <Arduino.h>
#include "Config.h"
#include "modes/NormalModeConfig.h"
#include "modes/TestModeConfig.h"

namespace ActiveModeConfig {

constexpr uint16_t SAMPLE_CAPACITY =
  AppConfig::RUN_MODE == RunMode::Normal
    ? NormalModeConfig::SAMPLE_COUNT
    : TestModeConfig::SAMPLE_COUNT;

static_assert(SAMPLE_CAPACITY > 0, "The active sample capacity must be greater than zero");

}  // namespace ActiveModeConfig
