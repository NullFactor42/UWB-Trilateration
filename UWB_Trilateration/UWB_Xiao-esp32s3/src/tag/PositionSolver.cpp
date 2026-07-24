#include "PositionSolver.h"

PositionSolver::PositionSolver(IOManager& io) : io_(io) {
}

float PositionSolver::clamp01(float value) const {
  if (value < 0.0f) return 0.0f;
  if (value > 1.0f) return 1.0f;
  return value;
}

float PositionSolver::planarDistance(
  float measuredDistance,
  float zOffsetCm
) const {
  const float planarSquared =
    measuredDistance * measuredDistance - zOffsetCm * zOffsetCm;

  if (planarSquared <= 0.0f) return measuredDistance;
  return sqrtf(planarSquared);
}

uint8_t PositionSolver::countActive(
  const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS]
) const {
  uint8_t count = 0;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (processed[i].usable) count++;
  }

  return count;
}

void PositionSolver::initialGuess(
  const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
  float& x,
  float& y
) const {
  x = 0.0f;
  y = 0.0f;

  float weightSum = 0.0f;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (!processed[i].usable) continue;

    const float weight = max(processed[i].measurementWeight, 1e-6f);
    x += AnchorConfig::X_CM[i] * weight;
    y += AnchorConfig::Y_CM[i] * weight;
    weightSum += weight;
  }

  if (weightSum > 0.0f) {
    x /= weightSum;
    y /= weightSum;
  }
}

void PositionSolver::updateEffectiveWeights(
  AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
  float x,
  float y,
  float zOffsetCm,
  bool robustEnabled
) const {
  const uint8_t activeAnchors = countActive(processed);
  const bool applyRobustWeights = robustEnabled && activeAnchors >= 3;

  float effectiveWeightSum = 0.0f;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (!processed[i].usable) {
      processed[i].robustConfidence = 0.0f;
      processed[i].effectiveWeight = 0.0f;
      continue;
    }

    float robustConfidence = 1.0f;

    if (applyRobustWeights) {
      const float dx = x - AnchorConfig::X_CM[i];
      const float dy = y - AnchorConfig::Y_CM[i];
      const float estimatedDistance = sqrtf(dx * dx + dy * dy);
      const float measuredPlanarDistance = planarDistance(
        processed[i].distanceMean,
        zOffsetCm
      );
      const float residual = estimatedDistance - measuredPlanarDistance;
      const float normalizedResidual =
        fabsf(residual) / max(processed[i].effectiveSigma, 1.0f);

      if (normalizedResidual > SolverConfig::HUBER_THRESHOLD_SIGMA) {
        robustConfidence = max(
          SolverConfig::HUBER_THRESHOLD_SIGMA / normalizedResidual,
          SolverConfig::MIN_ROBUST_CONFIDENCE
        );
      }
    }

    processed[i].robustConfidence = robustConfidence;
    processed[i].effectiveWeight =
      processed[i].measurementWeight * robustConfidence;
    effectiveWeightSum += processed[i].effectiveWeight;
  }

  // Keep the mean active weight equal to one. Relative confidence is retained,
  // while LM damping remains independent of the absolute weight scale.
  if (activeAnchors > 0 && effectiveWeightSum > 0.0f) {
    const float normalization =
      static_cast<float>(activeAnchors) / effectiveWeightSum;

    for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
      if (!processed[i].usable) continue;
      processed[i].effectiveWeight *= normalization;
    }
  }
}

float PositionSolver::computeCost(
  const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
  float x,
  float y,
  float zOffsetCm
) const {
  float cost = 0.0f;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (!processed[i].usable) continue;

    const float dx = x - AnchorConfig::X_CM[i];
    const float dy = y - AnchorConfig::Y_CM[i];
    const float estimatedDistance = sqrtf(dx * dx + dy * dy);
    if (estimatedDistance < 1e-6f) continue;

    const float measuredPlanarDistance = planarDistance(
      processed[i].distanceMean,
      zOffsetCm
    );
    const float residual = estimatedDistance - measuredPlanarDistance;
    const float weight = max(processed[i].effectiveWeight, 1e-8f);

    cost += 0.5f * weight * residual * residual;
  }

  return cost;
}

bool PositionSolver::buildNormalSystem(
  const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
  float x,
  float y,
  float zOffsetCm,
  float& h00,
  float& h01,
  float& h11,
  float& g0,
  float& g1
) const {
  h00 = 0.0f;
  h01 = 0.0f;
  h11 = 0.0f;
  g0 = 0.0f;
  g1 = 0.0f;

  bool any = false;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (!processed[i].usable) continue;

    const float dx = x - AnchorConfig::X_CM[i];
    const float dy = y - AnchorConfig::Y_CM[i];
    const float estimatedDistance = sqrtf(dx * dx + dy * dy);
    if (estimatedDistance < 1e-6f) continue;

    const float measuredPlanarDistance = planarDistance(
      processed[i].distanceMean,
      zOffsetCm
    );
    const float residual = estimatedDistance - measuredPlanarDistance;

    const float jacobianX = dx / estimatedDistance;
    const float jacobianY = dy / estimatedDistance;
    const float weight = max(processed[i].effectiveWeight, 1e-8f);

    h00 += weight * jacobianX * jacobianX;
    h01 += weight * jacobianX * jacobianY;
    h11 += weight * jacobianY * jacobianY;

    g0 += weight * jacobianX * residual;
    g1 += weight * jacobianY * residual;

    any = true;
  }

  return any;
}

bool PositionSolver::buildGeometryMatrix(
  const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
  float x,
  float y,
  float& geometry00,
  float& geometry01,
  float& geometry11
) const {
  geometry00 = 0.0f;
  geometry01 = 0.0f;
  geometry11 = 0.0f;

  bool any = false;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (!processed[i].usable) continue;

    const float dx = x - AnchorConfig::X_CM[i];
    const float dy = y - AnchorConfig::Y_CM[i];
    const float distance = sqrtf(dx * dx + dy * dy);
    if (distance < 1e-6f) continue;

    const float jacobianX = dx / distance;
    const float jacobianY = dy / distance;

    // Pure geometry uses JtJ without measurement weights.
    geometry00 += jacobianX * jacobianX;
    geometry01 += jacobianX * jacobianY;
    geometry11 += jacobianY * jacobianY;
    any = true;
  }

  return any;
}

void PositionSolver::matrixMetrics(
  float matrix00,
  float matrix01,
  float matrix11,
  float& determinant,
  float& trace,
  float& condition,
  float& quality
) const {
  determinant = matrix00 * matrix11 - matrix01 * matrix01;
  trace = matrix00 + matrix11;
  condition = 9999.0f;
  quality = 0.0f;

  if (trace <= SolverConfig::GEOMETRY_EPSILON) return;

  const float discriminant = sqrtf(max(
    (matrix00 - matrix11) * (matrix00 - matrix11) +
    4.0f * matrix01 * matrix01,
    0.0f
  ));
  const float eigenvalueMax = 0.5f * (trace + discriminant);
  const float eigenvalueMin = 0.5f * (trace - discriminant);

  if (eigenvalueMin > SolverConfig::GEOMETRY_EPSILON) {
    condition = eigenvalueMax / eigenvalueMin;
  }

  quality = clamp01(2.0f * max(eigenvalueMin, 0.0f) / trace);
}

float PositionSolver::geometryDampingScale(float geometryQuality) const {
  const float safeQuality = max(
    geometryQuality,
    SolverConfig::GEOMETRY_EPSILON
  );
  const float scale =
    1.0f +
    SolverConfig::GEOMETRY_DAMPING_GAIN *
    (1.0f - safeQuality) /
    (safeQuality + 0.05f);

  return min(scale, SolverConfig::MAX_GEOMETRY_DAMPING_SCALE);
}

void PositionSolver::limitStep(
  float geometryQuality,
  float& stepX,
  float& stepY
) const {
  const float qualityScale =
    SolverConfig::MIN_STEP_SCALE +
    (1.0f - SolverConfig::MIN_STEP_SCALE) * clamp01(geometryQuality);
  const float maximumStep = SolverConfig::MAX_STEP_CM * qualityScale;
  const float stepNorm = sqrtf(stepX * stepX + stepY * stepY);

  if (stepNorm > maximumStep && stepNorm > 0.0f) {
    const float scale = maximumStep / stepNorm;
    stepX *= scale;
    stepY *= scale;
  }
}

bool PositionSolver::solve2x2(
  float a00,
  float a01,
  float a11,
  float b0,
  float b1,
  float& x0,
  float& x1
) const {
  const float determinant = a00 * a11 - a01 * a01;
  if (fabsf(determinant) < 1e-12f) return false;

  x0 = (a11 * b0 - a01 * b1) / determinant;
  x1 = (-a01 * b0 + a00 * b1) / determinant;
  return true;
}

PositionResult PositionSolver::solve(
  AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
  float zOffsetCm
) {
  PositionResult result;
  result.activeAnchors = countActive(processed);

  if (result.activeAnchors < NormalModeConfig::MIN_ANCHORS) {
    result.status = SystemStatus::NotEnoughAnchors;
    return result;
  }

  float x = 0.0f;
  float y = 0.0f;
  initialGuess(processed, x, y);

  float lambda = SolverConfig::INITIAL_LAMBDA;
  bool converged = false;
  bool singular = false;
  uint8_t acceptedSteps = 0;
  uint8_t iteration = 0;

  updateEffectiveWeights(processed, x, y, zOffsetCm, false);
  float cost = computeCost(processed, x, y, zOffsetCm);

  for (iteration = 0; iteration < SolverConfig::MAX_ITERATIONS; iteration++) {
    const bool robustEnabled =
      acceptedSteps >= SolverConfig::ROBUST_START_ACCEPTED_STEPS;

    updateEffectiveWeights(processed, x, y, zOffsetCm, robustEnabled);
    cost = computeCost(processed, x, y, zOffsetCm);

    float h00 = 0.0f;
    float h01 = 0.0f;
    float h11 = 0.0f;
    float gradientX = 0.0f;
    float gradientY = 0.0f;

    if (!buildNormalSystem(
      processed,
      x,
      y,
      zOffsetCm,
      h00,
      h01,
      h11,
      gradientX,
      gradientY
    )) {
      singular = true;
      break;
    }

    float geometry00 = 0.0f;
    float geometry01 = 0.0f;
    float geometry11 = 0.0f;

    if (!buildGeometryMatrix(
      processed,
      x,
      y,
      geometry00,
      geometry01,
      geometry11
    )) {
      singular = true;
      break;
    }

    float geometryDeterminant = 0.0f;
    float geometryTrace = 0.0f;
    float geometryCondition = 9999.0f;
    float geometryQuality = 0.0f;
    matrixMetrics(
      geometry00,
      geometry01,
      geometry11,
      geometryDeterminant,
      geometryTrace,
      geometryCondition,
      geometryQuality
    );

    if (geometryQuality <= SolverConfig::SINGULAR_GEOMETRY_QUALITY) {
      singular = true;
      break;
    }

    const float effectiveLambda =
      lambda * geometryDampingScale(geometryQuality);

    const float damped00 =
      h00 + effectiveLambda * max(h00, SolverConfig::GEOMETRY_EPSILON);
    const float damped01 = h01;
    const float damped11 =
      h11 + effectiveLambda * max(h11, SolverConfig::GEOMETRY_EPSILON);

    float stepX = 0.0f;
    float stepY = 0.0f;

    if (!solve2x2(
      damped00,
      damped01,
      damped11,
      gradientX,
      gradientY,
      stepX,
      stepY
    )) {
      lambda *= SolverConfig::LAMBDA_UP_FACTOR;
      if (lambda > 1e8f) {
        singular = true;
        break;
      }
      continue;
    }

    limitStep(geometryQuality, stepX, stepY);

    const float newX = x - stepX;
    const float newY = y - stepY;
    const float newCost = computeCost(processed, newX, newY, zOffsetCm);

    if (newCost < cost) {
      x = newX;
      y = newY;
      cost = newCost;
      acceptedSteps++;
      lambda = max(lambda * SolverConfig::LAMBDA_DOWN_FACTOR, 1e-9f);

      const float stepNorm = sqrtf(stepX * stepX + stepY * stepY);
      if (stepNorm < SolverConfig::TOLERANCE) {
        converged = true;
        iteration++;
        break;
      }
    } else {
      lambda *= SolverConfig::LAMBDA_UP_FACTOR;
    }

    if (lambda > 1e8f) break;
  }

  const bool finalRobustEnabled =
    acceptedSteps >= SolverConfig::ROBUST_START_ACCEPTED_STEPS;
  updateEffectiveWeights(
    processed,
    x,
    y,
    zOffsetCm,
    finalRobustEnabled
  );

  result.x = x;
  result.y = y;
  result.valid = true;
  result.converged = converged;
  result.iterations = iteration;
  result.lambda = lambda;
  result.cost = computeCost(processed, x, y, zOffsetCm);

  computeGeometryMetrics(result, processed, x, y);
  result.confidence = computeConfidence(result, processed);

  if (
    singular ||
    result.geometryQuality <= SolverConfig::SINGULAR_GEOMETRY_QUALITY
  ) {
    result.status = SystemStatus::SingularGeometry;
    result.converged = false;
  } else if (!converged) {
    result.status = SystemStatus::LmNotConverged;
  } else {
    result.status = SystemStatus::Ok;
  }

  io_.logf(
    result.converged ? DebugLevel::Info : DebugLevel::Warn,
    "LM x=%.2f y=%.2f cost=%.4f iter=%u conf=%.2f gdop=%.2f geomQ=%.3f geomCond=%.2f weightedCond=%.2f",
    result.x,
    result.y,
    result.cost,
    result.iterations,
    result.confidence,
    result.gdop,
    result.geometryQuality,
    result.geometryCondition,
    result.weightedCondition
  );

  return result;
}

void PositionSolver::computeGeometryMetrics(
  PositionResult& result,
  const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
  float x,
  float y
) const {
  float geometry00 = 0.0f;
  float geometry01 = 0.0f;
  float geometry11 = 0.0f;
  buildGeometryMatrix(
    processed,
    x,
    y,
    geometry00,
    geometry01,
    geometry11
  );

  result.geometry00 = geometry00;
  result.geometry01 = geometry01;
  result.geometry11 = geometry11;

  matrixMetrics(
    geometry00,
    geometry01,
    geometry11,
    result.geometryDet,
    result.geometryTrace,
    result.geometryCondition,
    result.geometryQuality
  );

  if (result.geometryDet > SolverConfig::GEOMETRY_EPSILON) {
    result.gdop = sqrtf(max(
      result.geometryTrace / result.geometryDet,
      0.0f
    ));
  } else {
    result.gdop = 9999.0f;
  }

  float weighted00 = 0.0f;
  float weighted01 = 0.0f;
  float weighted11 = 0.0f;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (!processed[i].usable) continue;

    const float dx = x - AnchorConfig::X_CM[i];
    const float dy = y - AnchorConfig::Y_CM[i];
    const float distance = sqrtf(dx * dx + dy * dy);
    if (distance < 1e-6f) continue;

    const float jacobianX = dx / distance;
    const float jacobianY = dy / distance;
    const float weight = max(processed[i].effectiveWeight, 1e-8f);

    weighted00 += weight * jacobianX * jacobianX;
    weighted01 += weight * jacobianX * jacobianY;
    weighted11 += weight * jacobianY * jacobianY;
  }

  float weightedDeterminant = 0.0f;
  float weightedTrace = 0.0f;
  float weightedQuality = 0.0f;
  matrixMetrics(
    weighted00,
    weighted01,
    weighted11,
    weightedDeterminant,
    weightedTrace,
    result.weightedCondition,
    weightedQuality
  );
}

float PositionSolver::computeConfidence(
  const PositionResult& result,
  const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS]
) const {
  if (
    !result.valid ||
    result.activeAnchors < NormalModeConfig::MIN_ANCHORS
  ) {
    return 0.0f;
  }

  float anchorQuality = 1.0f;
  if (result.activeAnchors == 2) anchorQuality = 0.35f;
  else if (result.activeAnchors == 3) anchorQuality = 0.75f;

  float meanEffectiveSigma = 0.0f;
  float meanRssiConfidence = 0.0f;
  float meanRobustConfidence = 0.0f;
  uint8_t count = 0;

  for (uint8_t i = 0; i < SystemLimits::MAX_ANCHORS; i++) {
    if (!processed[i].usable) continue;

    meanEffectiveSigma += processed[i].effectiveSigma;
    meanRssiConfidence += processed[i].rssiConfidence;
    meanRobustConfidence += processed[i].robustConfidence;
    count++;
  }

  if (count > 0) {
    meanEffectiveSigma /= static_cast<float>(count);
    meanRssiConfidence /= static_cast<float>(count);
    meanRobustConfidence /= static_cast<float>(count);
  }

  const float sigmaExcess = max(meanEffectiveSigma - 2.0f, 0.0f) / 6.0f;
  const float varianceQuality = clamp01(
    1.0f / (1.0f + sigmaExcess * sigmaExcess)
  );
  const float gdopQuality = clamp01(
    1.0f /
    (1.0f + max(result.gdop - 1.0f, 0.0f) / 3.0f)
  );
  const float conditionQuality = clamp01(
    1.0f /
    (1.0f + max(result.geometryCondition - 1.0f, 0.0f) / 20.0f)
  );
  const float convergenceQuality = result.converged ? 1.0f : 0.55f;

  float confidence =
    0.18f * anchorQuality +
    0.24f * result.geometryQuality +
    0.18f * varianceQuality +
    0.10f * clamp01(meanRssiConfidence) +
    0.10f * clamp01(meanRobustConfidence) +
    0.10f * gdopQuality +
    0.05f * conditionQuality +
    0.05f * convergenceQuality;

  if (result.activeAnchors == 2) {
    confidence *= 0.70f;
  }

  return clamp01(confidence);
}
