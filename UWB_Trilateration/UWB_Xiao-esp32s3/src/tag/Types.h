#pragma once

#include <Arduino.h>
#include "config/ActiveModeConfig.h"
#include "config/SolverConfig.h"
#include "config/SystemLimits.h"

enum class DebugLevel : uint8_t {
  Error = 0,
  Warn = 1,
  Info = 2,
  Verbose = 3
};

enum class SystemStatus : uint8_t {
  Ok = 0,
  UwbNotDetected,
  NotEnoughAnchors,
  NoAnchorsEnabled,
  LmNotConverged,
  SingularGeometry,
  NoSamples
};

struct AnchorRawData {
  bool configured = false;
  bool detected = false;
  uint16_t sampleCount = 0;

  int16_t dist[ActiveModeConfig::SAMPLE_CAPACITY] = {0};
  int16_t rssi[ActiveModeConfig::SAMPLE_CAPACITY] = {0};
};

struct AnchorProcessedData {
  bool usable = false;

  float rawDistanceMean = 0.0f;
  float distanceMean = 0.0f;
  float distanceVariance = 0.0f;
  float distanceSigma = 0.0f;

  float modeledRepeatabilityVariance = 0.0f;
  float correctionModelVariance = 0.0f;
  float effectiveVariance = 0.0f;
  float effectiveSigma = 0.0f;
  float nearFieldActivation = 0.0f;

  float rssiMean = 0.0f;
  float rssiVariance = 0.0f;
  float expectedRssi = 0.0f;
  float rssiResidual = 0.0f;
  float rssiConfidence = 1.0f;

  uint16_t validSamples = 0;

  // Inverse-variance weight before active-anchor normalization.
  float inverseVarianceWeight = 0.0f;

  // Diagonal W entry before robust residual weighting.
  float measurementWeight = 0.0f;

  // Iteratively updated Huber confidence and final diagonal W entry.
  float robustConfidence = 1.0f;
  float effectiveWeight = 0.0f;
};

struct PositionResult {
  float x = 0.0f;
  float y = 0.0f;

  bool valid = false;
  bool converged = false;

  uint8_t iterations = 0;
  uint8_t activeAnchors = 0;

  float lambda = SolverConfig::INITIAL_LAMBDA;
  float cost = 0.0f;

  float gdop = 9999.0f;
  float geometry00 = 0.0f;
  float geometry01 = 0.0f;
  float geometry11 = 0.0f;
  float geometryDet = 0.0f;
  float geometryTrace = 0.0f;
  float geometryCondition = 9999.0f;
  float geometryQuality = 0.0f;
  float weightedCondition = 9999.0f;

  float confidence = 0.0f;

  SystemStatus status = SystemStatus::Ok;
};

struct SystemState {
  bool serialReady = false;
  bool displayReady = false;
  bool wifiReady = false;
  bool websocketReady = false;
  bool uwbReady = false;

  bool configuredAnchors[SystemLimits::MAX_ANCHORS] = {false};
  bool detectedAnchors[SystemLimits::MAX_ANCHORS] = {false};

  uint8_t configuredAnchorCount = 0;
  uint8_t detectedAnchorCount = 0;
};
