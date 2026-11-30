#include "motor/foc.h"

#include <math.h>

#include "config.h"

// ---------------------------------------------------------------------------
// Math
// ---------------------------------------------------------------------------
namespace foc {

namespace {
constexpr float TWO_PI_F = 6.28318530718f;
constexpr float SQRT3_F = 1.73205080757f;
constexpr float INV_SQRT3_F = 0.57735026919f;
}  // namespace

float wrapAngle(float a) {
  a = fmodf(a, TWO_PI_F);
  return (a < 0.0f) ? a + TWO_PI_F : a;
}

AlphaBeta clarke(float ia, float ib) { return {ia, (ia + 2.0f * ib) * INV_SQRT3_F}; }

DQ park(AlphaBeta x, float s, float c) {
  return {x.alpha * c + x.beta * s, -x.alpha * s + x.beta * c};
}

AlphaBeta inversePark(DQ x, float s, float c) {
  return {x.d * c - x.q * s, x.d * s + x.q * c};
}

void svpwm(AlphaBeta v, float vbus, float& da, float& db, float& dc) {
  const float ua = v.alpha;
  const float ub = -0.5f * v.alpha + 0.5f * SQRT3_F * v.beta;
  const float uc = -0.5f * v.alpha - 0.5f * SQRT3_F * v.beta;
  // Shift the three phase voltages so they sit centered in the bus:
  // equivalent to space-vector modulation, 15% more range than sine PWM.
  const float hi = fmaxf(ua, fmaxf(ub, uc));
  const float lo = fminf(ua, fminf(ub, uc));
  const float mid = 0.5f * (hi + lo);
  const float inv = (vbus > 0.1f) ? 1.0f / vbus : 0.0f;
  da = 0.5f + (ua - mid) * inv;
  db = 0.5f + (ub - mid) * inv;
  dc = 0.5f + (uc - mid) * inv;
}

float maxVoltage(float vbus) { return (2.0f * PWM_MAX_DUTY - 1.0f) * vbus * INV_SQRT3_F; }

}  // namespace foc

// ---------------------------------------------------------------------------
// FocMotor
// ---------------------------------------------------------------------------

namespace {
constexpr float TWO_PI_F = 6.28318530718f;
constexpr float INV_SQRT3_F = 0.57735026919f;
constexpr float CURRENT_FILTER_ALPHA = 0.05f;
constexpr float OMEGA_FILTER_ALPHA = 0.02f;  // ~65 Hz at 20 kHz
constexpr int ALIGN_STEPS = 200;

inline float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }
}  // namespace

const char* alignResultName(AlignResult r) {
  switch (r) {
    case AlignResult::NotRun: return "not run";
    case AlignResult::Ok: return "ok";
    case AlignResult::EncoderMissing: return "encoder PIO failed";
    case AlignResult::NoMotion:
      return "no encoder counts (check SH1.0 cable orientation, magnet gap 0.5-2 mm / centering, "
             "3V3 at the port, motor phases)";
    case AlignResult::PolePairMismatch:
      return "counts per e-rev wrong (MT6701_ABZ_PPR or MOTOR_POLE_PAIRS)";
    case AlignResult::NoBattery:
      return "battery voltage too low to drive (USB power only?)";
  }
  return "?";
}

void FocMotor::begin() {
  setCurrentLoop(FOC_CURRENT_KP, FOC_CURRENT_KI, FOC_CURRENT_LIMIT_A, FOC_PHASE_RESISTANCE_OHM);
  pwm_.begin();
  aligned_ = false;
  countsPerErev_ = ENCODER_CPR / MOTOR_POLE_PAIRS;
}

float FocMotor::electricalAngle(int32_t raw) const {
  // Reduce in integer counts first so the angle stays exact over many turns.
  int32_t m = (int32_t)dir_ * (raw - zeroOffset_);
  m %= ENCODER_CPR;
  if (m < 0) m += ENCODER_CPR;
  const float mech = (float)m * (TWO_PI_F / (float)ENCODER_CPR);
  return foc::wrapAngle(mech * (float)MOTOR_POLE_PAIRS);
}

void FocMotor::applyVoltage(float ud, float uq, float angle, float vbus) {
  float s, c;
  s = sinf(angle);
  c = cosf(angle);
  float da, db, dc;
  foc::svpwm(foc::inversePark({ud, uq}, s, c), vbus, da, db, dc);
  pwm_.setDuties(da, db, dc);
}

void FocMotor::holdVector(float volts, float angle, float vbus) {
  applyVoltage(volts, 0.0f, angle, vbus);  // all voltage on d at "angle"
  ud_ = volts;
  uq_ = 0.0f;
}

void FocMotor::brake() {
  pwm_.setNeutral();
  uq_ = 0.0f;
  ud_ = 0.0f;
  iqInt_ = 0.0f;
  idInt_ = 0.0f;
}

AlignResult FocMotor::align(float vbus, float alignVolts) {
  aligned_ = false;
  if (!enc_.ok()) return AlignResult::EncoderMissing;
  if (vbus < MIN_DRIVE_VBUS_V) return AlignResult::NoBattery;

  const uint32_t stepMs = (FOC_ALIGN_SWEEP_MS / ALIGN_STEPS) > 0 ? FOC_ALIGN_SWEEP_MS / ALIGN_STEPS : 1;

  // 1. Pull the rotor to electrical angle 0.
  holdVector(alignVolts, 0.0f, vbus);
  delay(FOC_ALIGN_SETTLE_MS);
  const int32_t start = enc_.read();

  // 2. Sweep one electrical revolution forward, then back.
  for (int i = 1; i <= ALIGN_STEPS; ++i) {
    holdVector(alignVolts, TWO_PI_F * i / ALIGN_STEPS, vbus);
    delay(stepMs);
  }
  const int32_t mid = enc_.read();
  for (int i = ALIGN_STEPS - 1; i >= 0; --i) {
    holdVector(alignVolts, TWO_PI_F * i / ALIGN_STEPS, vbus);
    delay(stepMs);
  }

  // 3. Settle at angle 0 and record it as the electrical zero.
  delay(FOC_ALIGN_SETTLE_MS);
  const int32_t zero = enc_.read();
  brake();

  const int32_t delta = mid - start;
  countsPerErev_ = (delta < 0) ? -delta : delta;  // kept even on failure, for diagnostics
  const float expected = (float)ENCODER_CPR / (float)MOTOR_POLE_PAIRS;
  const float moved = (float)countsPerErev_;
  // Reversed cable, unpowered encoder, bad magnet placement or open phases look like this.
  if (moved < 0.1f * expected) return AlignResult::NoMotion;
  if (moved < FOC_ALIGN_MIN_FRACTION * expected || moved > expected / FOC_ALIGN_MIN_FRACTION) {
    return AlignResult::PolePairMismatch;
  }

  dir_ = (delta > 0) ? 1 : -1;
  zeroOffset_ = zero;
  aligned_ = true;
  return AlignResult::Ok;
}

void FocMotor::update(float vbus, float ia, float ib, bool currentValid, bool drive) {
  measure(ia, ib, currentValid);
  commutate(vbus, drive);
}

void FocMotor::measure(float ia, float ib, bool currentValid) {
  const int32_t raw = enc_.read();
  position_ = aligned_ ? (int32_t)dir_ * (raw - zeroOffset_) : raw;

  // Electrical speed from the count change per FOC cycle (for angle lead).
  const float fs = ThreePhasePwm::frequencyHz() / (float)FOC_LOOP_DIVIDER;
  if (haveLastRaw_) {
    const float dCounts = (float)((int32_t)dir_ * (raw - lastRaw_));
    const float w = dCounts * (TWO_PI_F / (float)ENCODER_CPR) * (float)MOTOR_POLE_PAIRS * fs;
    omegaE_ += OMEGA_FILTER_ALPHA * (w - omegaE_);
  }
  lastRaw_ = raw;
  haveLastRaw_ = true;

  if (!aligned_) {
    theta_ = 0.0f;
    if (currentValid) {
      idRaw_ = ia;  // at angle 0, d = phase A
      iqRaw_ = 0.0f;
    }
    (void)ib;
    return;
  }

  // The duty computed now only goes live at the next PWM wrap and the encoder
  // count is a few us old, so lead the angle by the speed x that latency.
  // Matters for fast (high-kV, belted) motors: 350 Hz electrical x 75 us = 9 deg.
  // The currents were sampled at the wrap, so they are transformed with the
  // angle as measured; only the output vector gets the lead.
  const float thetaNow = electricalAngle(raw);
  theta_ = foc::wrapAngle(thetaNow + omegaE_ * (FOC_ANGLE_LEAD_PERIODS / fs));

#if CURRENT_SENSE_ENABLED
  // Samples outside the low-side window are dropped by CurrentSense; hold the
  // last valid dq currents rather than filtering in garbage.
  if (currentValid) {
    const foc::DQ i = foc::park(foc::clarke(ia, ib), sinf(thetaNow), cosf(thetaNow));
    idRaw_ = i.d;
    iqRaw_ = i.q;
    iqFilt_ += CURRENT_FILTER_ALPHA * (i.q - iqFilt_);
    idFilt_ += CURRENT_FILTER_ALPHA * (i.d - idFilt_);
  }
#else
  (void)ia;
  (void)ib;
  (void)currentValid;
#endif
}

void FocMotor::commutate(float vbus, bool drive) {
  if (!aligned_ || !drive) {
    brake();
    return;
  }

  const float vLimit = foc::maxVoltage(vbus);  // max vector with no phase clipped at PWM_MAX_DUTY
  float ud = 0.0f;
  float uq = 0.0f;

#if FOC_CURRENT_MODE && CURRENT_SENSE_ENABLED
  // dq current loop: Id -> 0, Iq -> target (amps).
  const float dt = (float)FOC_LOOP_DIVIDER / ThreePhasePwm::frequencyHz();
  // Runtime-tunable gains (foc_kp / foc_ki / foc_ilim / foc_r), defaulting to config.h.
  const float iqRef = clampf(target_, ilim_);
  const float eq = iqRef - iqRaw_;
  const float ed = 0.0f - idRaw_;
  iqInt_ = clampf(iqInt_ + ki_ * eq * dt, vLimit);
  idInt_ = clampf(idInt_ + ki_ * ed * dt, vLimit);
  uq = kp_ * eq + iqInt_ + rff_ * iqRef;
  ud = kp_ * ed + idInt_;
  // Limit the vector magnitude, keeping its direction.
  const float mag = sqrtf(ud * ud + uq * uq);
  if (mag > vLimit) {
    ud *= vLimit / mag;
    uq *= vLimit / mag;
  }
#else
  // Voltage mode: Uq is the command. Back-EMF is handled by the wheel loop
  // feedforward on core 0.
  uq = clampf(target_, vLimit);
#endif

  uq_ = uq;
  ud_ = ud;
  applyVoltage(ud, uq, theta_, vbus);
}
