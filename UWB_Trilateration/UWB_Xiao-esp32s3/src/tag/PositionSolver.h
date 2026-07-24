#pragma once

#include <Arduino.h>
#include "config/AnchorConfig.h"
#include "config/SolverConfig.h"
#include "config/SystemLimits.h"
#include "config/modes/NormalModeConfig.h"
#include "Types.h"
#include "IOManager.h"

class PositionSolver {
public:
  explicit PositionSolver(IOManager& io);

  PositionResult solve(
    AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
    float zOffsetCm = SolverConfig::DEFAULT_Z_OFFSET_CM
  );

private:
  IOManager& io_;

  float clamp01(float value) const;
  float planarDistance(float measuredDistance, float zOffsetCm) const;
  uint8_t countActive(
    const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS]
  ) const;

  void initialGuess(
    const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
    float& x,
    float& y
  ) const;

  void updateEffectiveWeights(
    AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
    float x,
    float y,
    float zOffsetCm,
    bool robustEnabled
  ) const;

  float computeCost(
    const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
    float x,
    float y,
    float zOffsetCm
  ) const;

  bool buildNormalSystem(
    const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
    float x,
    float y,
    float zOffsetCm,
    float& h00,
    float& h01,
    float& h11,
    float& g0,
    float& g1
  ) const;

  bool buildGeometryMatrix(
    const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
    float x,
    float y,
    float& geometry00,
    float& geometry01,
    float& geometry11
  ) const;

  void matrixMetrics(
    float matrix00,
    float matrix01,
    float matrix11,
    float& determinant,
    float& trace,
    float& condition,
    float& quality
  ) const;

  float geometryDampingScale(float geometryQuality) const;
  void limitStep(float geometryQuality, float& stepX, float& stepY) const;

  bool solve2x2(
    float a00,
    float a01,
    float a11,
    float b0,
    float b1,
    float& x0,
    float& x1
  ) const;

  void computeGeometryMetrics(
    PositionResult& result,
    const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS],
    float x,
    float y
  ) const;

  float computeConfidence(
    const PositionResult& result,
    const AnchorProcessedData processed[SystemLimits::MAX_ANCHORS]
  ) const;
};
