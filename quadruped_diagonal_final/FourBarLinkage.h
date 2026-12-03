#ifndef FOUR_BAR_LINKAGE_H
#define FOUR_BAR_LINKAGE_H

#include <math.h>
#include <stdint.h>

struct FourBarGeometry {
  float servoCrankLengthMm;         // AB: servo shaft to coupler input pin
  float couplerHoleSpacingMm;       // BC: actual pin-to-pin length
  float kneeRockerLengthMm;         // DC: knee hinge to coupler output pin
  float fixedPivotDistanceMm;       // AD: servo shaft to knee hinge
  float homeRockerAngleDegrees;     // direction D->C relative to A->D at home
  int8_t inputAssemblyBranch;       // +1 / -1, fixed circle-intersection branch
  int8_t rockerDirectionPerKneeAngle; // +1 / -1, measured orientation convention
};

inline float wrapAngleRadians(float angle) {
  return atan2f(sinf(angle), cosf(angle));
}

inline bool fourBarGeometryConfigured(const FourBarGeometry &g) {
  return isfinite(g.servoCrankLengthMm) && g.servoCrankLengthMm > 0.0f
      && isfinite(g.couplerHoleSpacingMm) && g.couplerHoleSpacingMm > 0.0f
      && isfinite(g.kneeRockerLengthMm) && g.kneeRockerLengthMm > 0.0f
      && isfinite(g.fixedPivotDistanceMm) && g.fixedPivotDistanceMm > 0.0f
      && isfinite(g.homeRockerAngleDegrees)
      && (g.inputAssemblyBranch == 1 || g.inputAssemblyBranch == -1)
      && (g.rockerDirectionPerKneeAngle == 1 || g.rockerDirectionPerKneeAngle == -1);
}

// Mechanism-local frame: A=(0,0), D=(AD,0). Angles are counterclockwise
// from A->D. C=D+DC*(cos(rocker),sin(rocker)); B=AB*(cos(input),sin(input)).
// Solve |B-C|=BC for input crank angle, retaining the configured branch.
inline bool calculateFourBarInputAngle(const FourBarGeometry &g,
                                       float rockerRadians,
                                       float &inputCrankRadians) {
  if (!fourBarGeometryConfigured(g) || !isfinite(rockerRadians)) return false;
  float outputPinX = g.fixedPivotDistanceMm + g.kneeRockerLengthMm * cosf(rockerRadians);
  float outputPinY = g.kneeRockerLengthMm * sinf(rockerRadians);
  float outputPinDistance = sqrtf(outputPinX * outputPinX + outputPinY * outputPinY);
  if (!isfinite(outputPinDistance) || outputPinDistance < 0.0001f) return false;
  float cosineIntersection = (outputPinDistance * outputPinDistance
      + g.servoCrankLengthMm * g.servoCrankLengthMm
      - g.couplerHoleSpacingMm * g.couplerHoleSpacingMm)
      / (2.0f * outputPinDistance * g.servoCrankLengthMm);
  if (!isfinite(cosineIntersection)
      || cosineIntersection < -1.00001f || cosineIntersection > 1.00001f) return false;
  if (cosineIntersection < -1.0f) cosineIntersection = -1.0f;
  if (cosineIntersection > 1.0f) cosineIntersection = 1.0f;
  // Avoid the crank/coupler collinear toggle where the inverse is ill-conditioned.
  if (1.0f - cosineIntersection * cosineIntersection < 0.0025f) return false;
  inputCrankRadians = atan2f(outputPinY, outputPinX)
      + g.inputAssemblyBranch * acosf(cosineIntersection);
  return isfinite(inputCrankRadians);
}

#endif
