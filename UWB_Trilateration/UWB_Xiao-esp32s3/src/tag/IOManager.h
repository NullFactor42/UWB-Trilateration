#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config/BuildConfig.h"
#include "config/Config.h"
#include "config/DisplayConfig.h"
#include "config/HardwareConfig.h"
#include "Types.h"

class IOManager {
public:
  IOManager();

  void begin();
  bool isSerialReady() const;
  bool isDisplayReady() const;

  void log(DebugLevel level, const String& msg);
  void logf(DebugLevel level, const char* fmt, ...);
  void writeDataLine(const String& data);

  void showBoot(const String& line1, const String& line2);
  void showSetupStage(
    const String& line1,
    const String& line2 = "",
    const String& line3 = ""
  );
  void showReady(
    RunMode mode,
    uint8_t anchorCount,
    uint8_t configuredAnchorCount,
    uint16_t sampleCount,
    bool uwbReady,
    bool wifiReady,
    bool websocketReady,
    bool canStart
  );
  void showAcquisition(RunMode mode);
  void showSending(RunMode mode);
  void showPosition(float x, float y, float confidence, bool converged);
  void showBlockingError(const String& msg);

private:
  bool serialReady_ = false;
  bool displayReady_ = false;

#if USE_DISPLAY
  Adafruit_SSD1306 display_;
#endif

  bool shouldPrint(DebugLevel level) const;
  const char* levelName(DebugLevel level) const;
  const char* modeName(RunMode mode) const;
};
