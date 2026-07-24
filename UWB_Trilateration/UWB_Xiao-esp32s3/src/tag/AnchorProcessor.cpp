#include "AnchorProcessor.h"

AnchorProcessor::AnchorProcessor(IOManager& io) : io_(io) {
}

float AnchorProcessor::mean(const int16_t* data, uint16_t count) const {
  if (count == 0) return 0.0f;

  float sum = 0.0f;
  for (uint16_t i = 0; i < count; i++) {
    sum += static_cast<float>(data[i]);
  }
  return sum / static_cast<float>(count);
}

float AnchorProcessor::variance(
  const int16_t* data,
  uint16_t count,
  float meanValue
) const {
  if (count <= 1) return ProcessingConfig::MIN_VARIANCE_CM2;

  float sum = 0.0f;
  for (uint16_t i = 0; i < count; i++) {
    const float error = static_cast<float>(data[i]) - meanValue;
    sum += error * error;
  }

  return sum / static_cast<float>(count - 1);
}

float AnchorProcessor::correctDistance(float measuredDistanceCm) const {
  const float normalizedNearDistance =
    (measuredDistanceCm - ProcessingConfig::CORRECTION_NEAR_CENTER_CM) /
    ProcessingConfig::CORRECTION_NEAR_WIDTH_CM;

  const float longRangeEstimate =
    ProcessingConfig::CORRECTION_LINEAR_SLOPE * measuredDistanceCm +
    ProcessingConfig::CORRECTION_LINEAR_INTERCEPT_CM;

  const float nearFieldCorrection =
    ProcessingConfig::CORRECTION_NEAR_AMPLITUDE_CM *
    expf(-0.5f * normalizedNearDistance * normalizedNearDistance);

  return max(longRangeEstimate + nearFieldCorrection, 0.0f);
}

float AnchorProcessor::nearFieldActivation(float correctedDistanceCm) const {
  if (correctedDistanceCm <= ProcessingConfig::NEAR_FIELD_FULL_CM) {
    return 1.0f;
  }

  if (correctedDistanceCm >= ProcessingConfig::NEAR_FIELD_END_CM) {
    return 0.0f;
  }

  const float transition =
    (correctedDistanceCm - ProcessingConfig::NEAR_FIELD_FULL_CM) /
    (ProcessingConfig::NEAR_FIELD_END_CM - ProcessingConfig::NEAR_FIELD_FULL_CM);

  return 0.5f * (1.0f + cosf(PI * transition));
}

float AnchorProcessor::expectedRssi(float correctedDistanceCm) const {
  const float distanceMeters = max(correctedDistanceCm / 100.0f, 0.01f);

  return
    ProcessingConfig::RSSI_MODEL_INTERCEPT_DBM +
    ProcessingConfig::RSSI_MODEL_SLOPE_DB_PER_DECADE * log10f(distanceMeters);
}

float AnchorProcessor::rssiConfidence(
  float measuredRssi,
  float expectedRssiValue
) const {
  const float residual = fabsf(measuredRssi - expectedRssiValue);

  if (residual <= ProcessingConfig::RSSI_DEADBAND_DB) {
    return 1.0f;
  }

  return max(
    ProcessingConfig::RSSI_DEADBAND_DB / residual,
    ProcessingConfig::MIN_RSSI_CONFIDENCE
  );
}

uint8_t AnchorProcessor::process(
  const bool enabledAnchors[SystemLimits::MAX_ANCHORS],
  const AnchorRawData raw[SystemLimits::MAX_ANCHORS],
  AnchorProcessedData processed[SystemLimits::MAX_ANCHORS]
) {
  uint8_t active = 0;
  float inverseWeightSum = 0.0f;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    processed[i] = AnchorProcessedData();

    if (!enabledAnchors[i] || raw[i].sampleCount == 0) {
      continue;
    }

    const float initialMean = mean(raw[i].dist, raw[i].sampleCount);
    const float initialVariance = variance(
      raw[i].dist,
      raw[i].sampleCount,
      initialMean
    );
    const float initialSigma = sqrtf(max(
      initialVariance,
      ProcessingConfig::MIN_VARIANCE_CM2
    ));

    float rawDistanceSum = 0.0f;
    float correctedDistanceSum = 0.0f;
    float rssiSum = 0.0f;
    uint16_t valid = 0;

    for (uint16_t j = 0; j < raw[i].sampleCount; j++) {
      const float rawDistance = static_cast<float>(raw[i].dist[j]);
      if (
        fabsf(rawDistance - initialMean) <=
        ProcessingConfig::OUTLIER_SIGMA * initialSigma
      ) {
        rawDistanceSum += rawDistance;
        correctedDistanceSum += correctDistance(rawDistance);
        rssiSum += static_cast<float>(raw[i].rssi[j]);
        valid++;
      }
    }

    if (valid == 0) {
      continue;
    }

    const float rawDistanceMean = rawDistanceSum / static_cast<float>(valid);
    const float correctedDistanceMean =
      correctedDistanceSum / static_cast<float>(valid) +
      AnchorConfig::DISTANCE_OFFSET_CM[i];
    const float rssiMeanValue = rssiSum / static_cast<float>(valid);

    float correctedVarianceSum = 0.0f;
    float rssiVarianceSum = 0.0f;

    for (uint16_t j = 0; j < raw[i].sampleCount; j++) {
      const float rawDistance = static_cast<float>(raw[i].dist[j]);
      if (
        fabsf(rawDistance - initialMean) <=
        ProcessingConfig::OUTLIER_SIGMA * initialSigma
      ) {
        const float correctedDistance =
          correctDistance(rawDistance) + AnchorConfig::DISTANCE_OFFSET_CM[i];
        const float distanceError = correctedDistance - correctedDistanceMean;
        const float rssiError = static_cast<float>(raw[i].rssi[j]) - rssiMeanValue;

        correctedVarianceSum += distanceError * distanceError;
        rssiVarianceSum += rssiError * rssiError;
      }
    }

    const float divisor = valid > 1 ? static_cast<float>(valid - 1) : 1.0f;
    const float sampleDistanceVariance = valid > 1
      ? correctedVarianceSum / divisor
      : ProcessingConfig::MIN_VARIANCE_CM2;
    const float rssiVarianceValue = valid > 1
      ? rssiVarianceSum / divisor
      : ProcessingConfig::MIN_VARIANCE_CM2;

    const float nearActivation = nearFieldActivation(correctedDistanceMean);

    const float longRepeatabilityVariance =
      ProcessingConfig::LONG_RANGE_REPEATABILITY_STD_CM *
      ProcessingConfig::LONG_RANGE_REPEATABILITY_STD_CM;
    const float nearRepeatabilityVariance =
      ProcessingConfig::NEAR_RANGE_REPEATABILITY_STD_CM *
      ProcessingConfig::NEAR_RANGE_REPEATABILITY_STD_CM;
    const float moduleScale = AnchorConfig::DISTANCE_STD_SCALE[i];
    const float modeledRepeatabilityVariance =
      moduleScale * moduleScale *
      (
        longRepeatabilityVariance +
        nearActivation *
        (nearRepeatabilityVariance - longRepeatabilityVariance)
      );

    const float longModelVariance =
      ProcessingConfig::LONG_RANGE_MODEL_STD_CM *
      ProcessingConfig::LONG_RANGE_MODEL_STD_CM;
    const float nearModelVariance =
      ProcessingConfig::NEAR_RANGE_MODEL_STD_CM *
      ProcessingConfig::NEAR_RANGE_MODEL_STD_CM;
    const float correctionModelVariance =
      (1.0f - nearActivation) * longModelVariance +
      nearActivation * nearModelVariance;

    const float effectiveRepeatabilityVariance = max(
      sampleDistanceVariance,
      modeledRepeatabilityVariance
    );
    const float effectiveVariance = max(
      effectiveRepeatabilityVariance + correctionModelVariance,
      ProcessingConfig::MIN_VARIANCE_CM2
    );

    const float expectedRssiValue = expectedRssi(correctedDistanceMean);
    const float rssiConfidenceValue = rssiConfidence(
      rssiMeanValue,
      expectedRssiValue
    );
    const float inverseVarianceWeight =
      rssiConfidenceValue / effectiveVariance;

    processed[i].usable = true;
    processed[i].rawDistanceMean = rawDistanceMean;
    processed[i].distanceMean = correctedDistanceMean;
    processed[i].distanceVariance = max(
      sampleDistanceVariance,
      ProcessingConfig::MIN_VARIANCE_CM2
    );
    processed[i].distanceSigma = sqrtf(processed[i].distanceVariance);
    processed[i].modeledRepeatabilityVariance = modeledRepeatabilityVariance;
    processed[i].correctionModelVariance = correctionModelVariance;
    processed[i].effectiveVariance = effectiveVariance;
    processed[i].effectiveSigma = sqrtf(effectiveVariance);
    processed[i].nearFieldActivation = nearActivation;
    processed[i].rssiMean = rssiMeanValue;
    processed[i].rssiVariance = rssiVarianceValue;
    processed[i].expectedRssi = expectedRssiValue;
    processed[i].rssiResidual = rssiMeanValue - expectedRssiValue;
    processed[i].rssiConfidence = rssiConfidenceValue;
    processed[i].validSamples = valid;
    processed[i].inverseVarianceWeight = inverseVarianceWeight;
    processed[i].robustConfidence = 1.0f;

    inverseWeightSum += inverseVarianceWeight;
    active++;
  }

  if (active > 0 && inverseWeightSum > 0.0f) {
    const float normalization =
      static_cast<float>(active) / inverseWeightSum;

    for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
      if (!processed[i].usable) continue;

      processed[i].measurementWeight =
        processed[i].inverseVarianceWeight * normalization;
      processed[i].effectiveWeight = processed[i].measurementWeight;

      io_.logf(
        DebugLevel::Info,
        "%s raw=%.2fcm corrected=%.2fcm sampleSigma=%.2fcm effectiveSigma=%.2fcm near=%.2f RSSI=%.1f/%0.1f rssiConf=%.2f weight=%.3f samples=%u/%u",
        AnchorConfig::ADDRESS[i],
        processed[i].rawDistanceMean,
        processed[i].distanceMean,
        processed[i].distanceSigma,
        processed[i].effectiveSigma,
        processed[i].nearFieldActivation,
        processed[i].rssiMean,
        processed[i].expectedRssi,
        processed[i].rssiConfidence,
        processed[i].measurementWeight,
        processed[i].validSamples,
        raw[i].sampleCount
      );
    }
  }

  return active;
}
