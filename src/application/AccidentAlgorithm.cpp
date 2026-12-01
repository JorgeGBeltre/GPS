#include "application/AccidentAlgorithm.h"

#include <cmath>

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kStaLtaRatio = 3.0f;  // STA/LTA anomaly threshold
constexpr float kHighSpeedKmph = 50.0f;
constexpr float kAccelLsbPerG = 16384.0f; // MPU6050 default (+/-2g)
} // namespace

AccidentAlgorithm::AccidentAlgorithm() {
  oldx = 0;
  oldy = 0;
  oldz = 0;
  vibration = 2;
  devibrate = 75;
  acc_idx = 0;
  for (int i = 0; i < FILTER_SIZE; i++)
    acc_history[i] = 0.0f;
}

AccidentSample AccidentAlgorithm::evaluate(int16_t ax, int16_t ay, int16_t az,
                                           int sensitivity, int rolloverAngleDeg,
                                           float speedKmph) {
  AccidentSample sample;

  const int deltx = ax - oldx;
  const int delty = ay - oldy;
  const int deltz = az - oldz;

  oldx = ax;
  oldy = ay;
  oldz = az;

  // Vibration damping: swallow the first samples after a burst.
  vibration--;
  if (vibration < 0)
    vibration = 0;
  if (vibration > 0)
    return sample; // evaluated stays false

  sample.evaluated = true;

  const float rawMag = std::sqrt(static_cast<float>(deltx) * deltx +
                                 static_cast<float>(delty) * delty +
                                 static_cast<float>(deltz) * deltz);

  // Moving average (LTA) over the existing baseline BEFORE updating history,
  // excluding high-G spikes so rough-road impacts at high speed never pollute LTA.
  const int baselineCount = (acc_idx < FILTER_SIZE) ? acc_idx : FILTER_SIZE;
  float avgMag = 0.0f;
  if (baselineCount > 0) {
    for (int i = 0; i < baselineCount; i++)
      avgMag += acc_history[i];
    avgMag /= static_cast<float>(baselineCount);
  }

  const float STA = rawMag;
  const float LTA = avgMag > 1.0f ? avgMag : 1.0f;

  const bool high_g_impact = (rawMag >= static_cast<float>(sensitivity));
  const bool anomalia_detectada = (STA / LTA) > kStaLtaRatio;

  if (!high_g_impact) {
    acc_history[acc_idx % FILTER_SIZE] = rawMag;
    acc_idx++;
  }

  bool validacion_gps = true;
  if (high_g_impact && speedKmph > kHighSpeedKmph) {
    // High-G at sustained high speed -> likely rough road, not a crash; damp immediate rebound sample.
    validacion_gps = false;
    vibration = 2;
  }

  if (high_g_impact && anomalia_detectada && validacion_gps) {
    sample.impact_detected = true;
    sample.impact_magnitude = rawMag;
    vibration = devibrate;
  }

  const float axf = ax / kAccelLsbPerG;
  const float ayf = ay / kAccelLsbPerG;
  const float azf = az / kAccelLsbPerG;

  // Peak 3-axis G-force vector magnitude (GTCRA acce_squares_root)
  sample.peak_g = std::sqrt(axf * axf + ayf * ayf + azf * azf);

  // Virtual ignition state (GTAVS / GTVVS: vibration + speed correlation)
  sample.virtual_ignition = (rawMag >= 180.0f) || (speedKmph >= 3.0f);

  // Harsh Driving Behavior Monitoring (GTHBM)
  if (!sample.impact_detected && speedKmph >= 10.0f) {
    if (axf <= -0.48f) {
      sample.harsh_braking = true;
    } else if (axf >= 0.43f) {
      sample.harsh_acceleration = true;
    }
    if (speedKmph >= 15.0f && std::fabs(ayf) >= 0.45f) {
      sample.harsh_cornering = true;
    }
  }

  const float roll =
      std::atan2(ayf, std::sqrt(axf * axf + azf * azf)) * 180.0f / kPi;
  const float pitch =
      std::atan2(-axf, std::sqrt(ayf * ayf + azf * azf)) * 180.0f / kPi;

  sample.roll_angle = roll;
  sample.pitch_angle = pitch;

  if (std::fabs(roll) > rolloverAngleDeg ||
      std::fabs(pitch) > rolloverAngleDeg) {
    sample.rollover_detected = true;
  }

  return sample;
}
