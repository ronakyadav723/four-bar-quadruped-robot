#ifndef LEG_KINEMATICS_H
#define LEG_KINEMATICS_H

#include <math.h>
#include <stdint.h>

// Side view: forward is +x, downward is +z. Hip zero = thigh vertically down.
// Knee zero = straight leg; shin absolute angle = hip angle + knee angle.
struct FootPosition {
  float forwardMm;
  float downMm;
};

struct JointAngles {
  float hipRadians;
  float kneeRadians;
};

const float THIGH_LENGTH_MM = 132.0f;
const float SHIN_LENGTH_MM = 120.0f;
const float RADIANS_TO_DEGREES = 57.2957795131f;

inline bool calculateInverseKinematics(const FootPosition &foot,
                                      int8_t kneeBendBranch,
                                      JointAngles &jointAngles) {
  if (!isfinite(foot.forwardMm) || !isfinite(foot.downMm)) return false;
  if (kneeBendBranch != 1 && kneeBendBranch != -1) return false;
  float cosineKnee = (foot.forwardMm * foot.forwardMm + foot.downMm * foot.downMm
                    - THIGH_LENGTH_MM * THIGH_LENGTH_MM
                    - SHIN_LENGTH_MM * SHIN_LENGTH_MM)
                    / (2.0f * THIGH_LENGTH_MM * SHIN_LENGTH_MM);
  if (cosineKnee < -1.00001f || cosineKnee > 1.00001f) return false;
  if (cosineKnee < -1.0f) cosineKnee = -1.0f;
  if (cosineKnee > 1.0f) cosineKnee = 1.0f;
  jointAngles.kneeRadians = kneeBendBranch * acosf(cosineKnee);
  // Reject nearly straight/folded singularities even if geometrically reachable.
  if (fabsf(sinf(jointAngles.kneeRadians)) < 0.05f) return false;
  jointAngles.hipRadians = atan2f(foot.forwardMm, foot.downMm)
      - atan2f(SHIN_LENGTH_MM * sinf(jointAngles.kneeRadians),
               THIGH_LENGTH_MM + SHIN_LENGTH_MM * cosf(jointAngles.kneeRadians));
  return isfinite(jointAngles.hipRadians) && isfinite(jointAngles.kneeRadians);
}

inline FootPosition calculateForwardKinematics(const JointAngles &jointAngles) {
  FootPosition foot;
  foot.forwardMm = THIGH_LENGTH_MM * sinf(jointAngles.hipRadians)
      + SHIN_LENGTH_MM * sinf(jointAngles.hipRadians + jointAngles.kneeRadians);
  foot.downMm = THIGH_LENGTH_MM * cosf(jointAngles.hipRadians)
      + SHIN_LENGTH_MM * cosf(jointAngles.hipRadians + jointAngles.kneeRadians);
  return foot;
}

inline float smoothProgress(float fraction) {
  if (fraction <= 0.0f) return 0.0f;
  if (fraction >= 1.0f) return 1.0f;
  return fraction * fraction * fraction
      * (10.0f + fraction * (-15.0f + 6.0f * fraction));
}

inline float swingClearance(float fraction) {
  // Zero height, velocity and acceleration at both ends; maximum 1 at halfway.
  if (fraction <= 0.0f || fraction >= 1.0f) return 0.0f;
  float product = fraction * (1.0f - fraction);
  return 64.0f * product * product * product;
}

#endif
