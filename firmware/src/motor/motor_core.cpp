#include "motor/motor_core.h"

#include <hardware/sync.h>

#include "config.h"
#include "hardware.h"
#include "motor/current_sense.h"
#include "motor/drv8317.h"
#include "motor/encoder.h"

namespace motorcore {

namespace {

constexpr float TWO_PI_F = 6.28318530718f;

// ---------- Hardware (core 1 only) ----------
ThreePhasePwm g_pwm[MOTOR_COUNT] = {
    ThreePhasePwm(PIN_M1_INA, PIN_M1_INB, PIN_M1_INC),
    ThreePhasePwm(PIN_M2_INA, PIN_M2_INB, PIN_M2_INC),
};
QuadratureEncoder g_enc[MOTOR_COUNT] = {
    QuadratureEncoder(PIN_M1_ENC_B),  // B is the lower pin, see hardware.h
    QuadratureEncoder(PIN_M2_ENC_B),
};
FocMotor g_motor[MOTOR_COUNT] = {
    FocMotor(g_pwm[0], g_enc[0]),
    FocMotor(g_pwm[1], g_enc[1]),
};
CurrentSense g_sense;

// ---------- Shared state (core 0 <-> core 1) ----------
volatile bool s_ready = false;
volatile DriveMode s_requestedMode = DriveMode::Off;
volatile DriveMode s_activeMode = DriveMode::Off;
volatile float s_command[MOTOR_COUNT] = {0.0f, 0.0f};
volatile uint32_t s_commandSeq = 0;
volatile uint32_t s_alignRequestSeq = 0;
volatile AlignStatus s_alignStatus = AlignStatus::NotAligned;
volatile AlignResult s_alignResult[MOTOR_COUNT] = {AlignResult::NotRun, AlignResult::NotRun};
volatile int32_t s_alignCounts[MOTOR_COUNT] = {0, 0};
volatile int32_t s_position[MOTOR_COUNT] = {0, 0};
volatile float s_iq[MOTOR_COUNT] = {0.0f, 0.0f};
volatile float s_uq[MOTOR_COUNT] = {0.0f, 0.0f};
volatile float s_vbus = VBAT_NOMINAL_V;
volatile float s_loopRate = 0.0f;
volatile MotorFault s_fault = MotorFault::None;
volatile uint32_t s_clearFaultSeq = 0;
volatile uint32_t s_clearAckSeq = 0;  // = s_clearFaultSeq once core 1 has cleared
volatile float s_senseValidPct[MOTOR_COUNT] = {0.0f, 0.0f};

// ---------- Diagnostics (shared) ----------
enum class DiagKind : uint8_t { None = 0, OpenLoop, RMeas };
volatile uint32_t s_diagReqSeq = 0;
volatile DiagKind s_diagKind = DiagKind::None;
volatile uint8_t s_diagMotor = 0;
volatile float s_diagVolts = 0.0f;
volatile float s_diagHz = 0.0f;
volatile float s_diagSeconds = 0.0f;
volatile DiagStatus s_diagStatus = DiagStatus::Idle;
volatile bool s_diagAbort = false;
volatile bool s_resetStats = false;
volatile float s_kp = FOC_CURRENT_KP, s_ki = FOC_CURRENT_KI, s_ilim = FOC_CURRENT_LIMIT_A, s_rff = FOC_PHASE_RESISTANCE_OHM;
volatile float s_vbusMin = 99.0f, s_vbusMax = 0.0f;
volatile uint32_t s_ovBrakeCycles = 0;
RMeasResult s_rmeas[MOTOR_COUNT] = {};
float s_alignVolts[MOTOR_COUNT] = {0.0f, 0.0f};
float s_alignAmps[MOTOR_COUNT] = {0.0f, 0.0f};

// Scope capture buffer (written by core 1, read by core 0 once done)
ScopeRow g_scope[SCOPE_SAMPLES];
volatile uint16_t s_scopeCount = 0;
volatile bool s_scopeArmed = false;
volatile uint8_t s_scopeMotor = 0;
volatile uint16_t s_scopeDecim = 1;

// ---------- core 1 bookkeeping ----------
uint32_t c1_alignHandledSeq = 0;
uint32_t c1_clearHandledSeq = 0;
uint32_t c1_diagHandledSeq = 0;
uint32_t c1_lastCommandSeq = 0;
uint32_t c1_lastCommandMs = 0;
uint32_t c1_overcurrentSinceMs = 0;
uint32_t c1_divider = 0;
uint32_t c1_vbatDivider = 0;
uint32_t c1_rateCount = 0;
uint32_t c1_rateStartUs = 0;
uint32_t c1_loopUsMax = 0;
uint8_t c1_nfaultCount = 0;
uint32_t c1_senseValid[MOTOR_COUNT] = {0, 0};
uint32_t c1_senseTotal = 0;
uint16_t c1_scopeDiv = 0;
uint32_t c1_ovSinceMs = 0;

DiagKind c1_diag = DiagKind::None;  // non-blocking diagnostic in progress
uint32_t c1_diagPeriods = 0;
uint32_t c1_diagTotalPeriods = 0;
float c1_olAngle = 0.0f;  // unwrapped open-loop electrical angle, rad

void latchFault(MotorFault f) {
  if (s_fault == MotorFault::None) s_fault = f;
  for (auto& m : g_motor) m.brake();
  if (f == MotorFault::Overvoltage) {
    // Stay awake on the zero vector: Hi-Z would let the body diodes keep
    // pumping back-EMF into VBAT.
    s_activeMode = DriveMode::Brake;
    return;
  }
  Drv8317::setAwake(false);
  s_activeMode = DriveMode::Off;
}

void applyMode(DriveMode m) {
  if (m == s_activeMode) return;
  if (m == DriveMode::Off) {
    for (auto& mot : g_motor) mot.brake();
    Drv8317::setAwake(false);
  } else {
    if (!Drv8317::isAwake()) Drv8317::setAwake(true);
    c1_lastCommandMs = millis();  // fresh timeout window
  }
  s_activeMode = m;
}

// ---------------------------------------------------------------------------
// Blocking helpers (core 1, every other motor braked)
// ---------------------------------------------------------------------------

// Mean phase-A current of motor m while it holds `volts` at electrical angle 0.
// At angle 0 the d axis is phase A, and A sees R in series with B || C driven
// at -V/2, so I_A = V / R exactly (minus dead-time loss).
float holdAndMeasure(uint8_t m, float volts, uint32_t settlePeriods, uint32_t periods) {
  const float vbus = s_vbus;
  for (uint8_t k = 0; k < MOTOR_COUNT; ++k) {
    if (k == m) {
      g_motor[k].holdVector(volts, 0.0f, vbus);
    } else {
      g_motor[k].brake();
    }
  }
  for (uint32_t i = 0; i < settlePeriods; ++i) ThreePhasePwm::waitForPeriodStart();
  float sum = 0.0f;
  for (uint32_t i = 0; i < periods; ++i) {
    ThreePhasePwm::waitForPeriodStart();
    g_sense.sample(g_pwm);
    sum += g_sense.phaseA(m);
  }
  return sum / (float)periods;
}

// Ramp the alignment vector until FOC_ALIGN_CURRENT_A flows (or the voltage
// cap). A 10 ohm gimbal motor ends at the cap; a 0.2 ohm drone / 400 kV motor
// stops at ~0.25 V instead of taking 10 A.
float findAlignVolts(uint8_t m) {
#if CURRENT_SENSE_ENABLED
  float v = 0.1f;
  float i = 0.0f;
  for (; v < FOC_ALIGN_VOLTAGE_V; v += 0.05f) {
    i = fabsf(holdAndMeasure(m, v, 100, 100));  // 10 ms per step at 20 kHz
    if (i >= FOC_ALIGN_CURRENT_A) break;
  }
  if (v > FOC_ALIGN_VOLTAGE_V) v = FOC_ALIGN_VOLTAGE_V;
  s_alignVolts[m] = v;
  s_alignAmps[m] = i;
  return v;
#else
  s_alignVolts[m] = FOC_ALIGN_VOLTAGE_V;
  return FOC_ALIGN_VOLTAGE_V;
#endif
}

void runAlignment() {
  s_alignStatus = AlignStatus::Aligning;
  Drv8317::setAwake(true);
  const float vbus = s_vbus;
  // Fresh zero-current offsets: the battery may have been plugged in after boot,
  // and offsets taken with VM = 0 are garbage.
  for (auto& mot : g_motor) mot.brake();
  delay(2);
  g_sense.calibrateOffsets(CURRENT_OFFSET_SAMPLES / 4);

  bool allOk = true;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    AlignResult r;
    if (vbus < MIN_DRIVE_VBUS_V) {
      r = AlignResult::NoBattery;
    } else {
      r = g_motor[i].align(vbus, findAlignVolts(i));
    }
    s_alignResult[i] = r;
    s_alignCounts[i] = g_motor[i].countsPerElectricalRev();
    allOk = allOk && (r == AlignResult::Ok);
  }
  for (auto& e : g_enc) e.resetIndexStats();
  s_alignStatus = allOk ? AlignStatus::Aligned : AlignStatus::Failed;
  // Leave the motors braked; core 0 decides what happens next.
  s_activeMode = DriveMode::Brake;
}

// Two-point resistance measurement. Using the slope between two currents
// cancels the fixed voltage lost to dead time and FET drops.
void runRMeas(uint8_t m) {
  RMeasResult r = {};
  Drv8317::setAwake(true);
  const float vMax = fminf(4.0f, 0.5f * s_vbus);
  // Snap the rotor to angle 0 gently so it does not move during the ramp.
  holdAndMeasure(m, 0.1f, 4000, 10);
  holdAndMeasure(m, fminf(findAlignVolts(m), 1.0f), 4000, 10);
  bool have1 = false;
  float lastV = 0.0f, lastI = 0.0f;
  for (float v = 0.05f; v <= vMax && !s_diagAbort; v += 0.02f) {
    const float i = fabsf(holdAndMeasure(m, v, 200, 400));
    lastV = v;
    lastI = i;
    if (!have1 && i >= 0.5f * RMEAS_CURRENT_A) {
      r.v1 = v;
      r.i1 = i;
      have1 = true;
    } else if (have1 && i >= RMEAS_CURRENT_A) {
      r.v2 = v;
      r.i2 = i;
      break;
    }
  }
  if (r.i2 == 0.0f) {
    // High-resistance (gimbal) motor never reaches the test current within vMax:
    // use the first point above 1/4 of it and the last point instead.
    if (!have1) {
      r.v1 = 0.25f * lastV;
      r.i1 = fabsf(holdAndMeasure(m, r.v1, 400, 400));
    }
    r.v2 = lastV;
    r.i2 = lastI;
  }
  r.ok = (r.i2 - r.i1) > 0.02f;
  r.ohms = r.ok ? (r.v2 - r.v1) / (r.i2 - r.i1) : 0.0f;

  // Inductance: zero vector, then a voltage step at angle 0, sampling the
  // phase-A current every PWM period; tau = time to 63% of the final value.
  if (r.ok && !s_diagAbort) {
    constexpr int N = 60;
    float trace[N];
    holdAndMeasure(m, 0.0f, 400, 1);
    for (auto& mot : g_motor) mot.brake();
    g_motor[m].holdVector(r.v2, 0.0f, s_vbus);
    for (int k = 0; k < N; ++k) {
      ThreePhasePwm::waitForPeriodStart();
      g_sense.sample(g_pwm);
      trace[k] = fabsf(g_sense.phaseA(m));
    }
    float fin = 0.0f;
    for (int k = N - 10; k < N; ++k) fin += trace[k];
    fin /= 10.0f;
    const float target = 0.632f * fin;
    const float Tus = ThreePhasePwm::periodUs();
    for (int k = 1; k < N; ++k) {
      if (trace[k] >= target && trace[k] > trace[k - 1]) {
        // first sample is one period after the step went live
        const float frac = (target - trace[k - 1]) / (trace[k] - trace[k - 1]);
        r.tauUs = ((float)(k - 1) + frac) * Tus;
        break;
      }
    }
    if (trace[0] >= target) r.tauUs = 0.5f * Tus;  // faster than one PWM period: upper bound
    r.henries = r.tauUs * 1e-6f * r.ohms;
  }
  for (auto& mot : g_motor) mot.brake();
  s_rmeas[m] = r;
  s_activeMode = DriveMode::Brake;
  s_diagStatus = s_diagAbort ? DiagStatus::Aborted : DiagStatus::Done;
}

void recordScope() {
  if (!s_scopeArmed) return;
  if (++c1_scopeDiv < s_scopeDecim) return;
  c1_scopeDiv = 0;
  const uint8_t m = s_scopeMotor;
  const FocMotor& mot = g_motor[m];
  const uint16_t n = s_scopeCount;
  if (n >= SCOPE_SAMPLES) {
    s_scopeArmed = false;
    return;
  }
  g_scope[n] = {mot.position(), g_sense.phaseA(m), g_sense.phaseB(m), g_sense.phaseC(m),
                mot.idRaw(),    mot.iqRaw(),       mot.ud(),          mot.uq(),
                mot.theta(),    c1_olAngle};
  s_scopeCount = n + 1;
  if (n + 1 >= SCOPE_SAMPLES) s_scopeArmed = false;
}

void updateLoopRate() {
  ++c1_rateCount;
  const uint32_t now = micros();
  const uint32_t elapsed = now - c1_rateStartUs;
  if (elapsed >= 500000u) {
    s_loopRate = (float)c1_rateCount * 1e6f / (float)elapsed;
    for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
      s_senseValidPct[i] = c1_senseTotal ? 100.0f * (float)c1_senseValid[i] / (float)c1_senseTotal : 0.0f;
      c1_senseValid[i] = 0;
    }
    c1_senseTotal = 0;
    c1_rateCount = 0;
    c1_rateStartUs = now;
  }
}

void endOfCycle() {
  recordScope();
  const uint32_t el = time_us_32() - ThreePhasePwm::lastWrapUs();
  if (el > c1_loopUsMax) c1_loopUsMax = el;
#if FOC_DEBUG_PIN >= 0
  gpio_put(FOC_DEBUG_PIN, 0);
#endif
  updateLoopRate();
}

void handleDiagRequest() {
  if (s_diagReqSeq == c1_diagHandledSeq) return;
  c1_diagHandledSeq = s_diagReqSeq;
  if (s_fault != MotorFault::None || s_requestedMode == DriveMode::Run ||
      s_vbus < MIN_DRIVE_VBUS_V) {
    s_diagStatus = DiagStatus::Aborted;
    return;
  }
  if (s_diagKind == DiagKind::RMeas) {
    runRMeas(s_diagMotor);
  } else if (s_diagKind == DiagKind::OpenLoop) {
    Drv8317::setAwake(true);
    s_activeMode = DriveMode::Brake;
    c1_diag = DiagKind::OpenLoop;
    c1_olAngle = 0.0f;
    c1_diagPeriods = 0;
    c1_diagTotalPeriods =
        (uint32_t)(s_diagSeconds * ThreePhasePwm::frequencyHz() / (float)FOC_LOOP_DIVIDER);
  }
}

// One open-loop cycle. Returns false when the diagnostic has ended.
bool openLoopStep(float vbus) {
  const bool stop =
      s_diagAbort || s_requestedMode == DriveMode::Run || s_fault != MotorFault::None;
  if (stop || ++c1_diagPeriods > c1_diagTotalPeriods) {
    c1_diag = DiagKind::None;
    for (auto& mot : g_motor) mot.brake();
    s_diagStatus = stop ? DiagStatus::Aborted : DiagStatus::Done;
    return false;
  }
  const float dt = (float)FOC_LOOP_DIVIDER / ThreePhasePwm::frequencyHz();
  c1_olAngle += TWO_PI_F * s_diagHz * dt;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    FocMotor& m = g_motor[i];
    m.measure(g_sense.phaseA(i), g_sense.phaseB(i), g_sense.valid(i));
    if (i == s_diagMotor) {
      m.holdVector(s_diagVolts, foc::wrapAngle(c1_olAngle), vbus);
    } else {
      m.brake();
    }
    s_position[i] = m.position();
    s_iq[i] = m.iq();
  }
  return true;
}

}  // namespace

// ===========================================================================
// core 1
// ===========================================================================

void setup() {
  Drv8317::begin();
  g_sense.begin();
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    g_enc[i].begin();
    g_motor[i].begin();
  }
  // Z index checks: the IRQ lands on this core, next to the FOC encoder reads.
  g_enc[0].attachIndex(PIN_M1_ENC_Z);
  g_enc[1].attachIndex(PIN_M2_ENC_Z);
#if FOC_DEBUG_PIN >= 0
  gpio_init(FOC_DEBUG_PIN);
  gpio_set_dir(FOC_DEBUG_PIN, GPIO_OUT);
  gpio_put(FOC_DEBUG_PIN, 0);
#endif
  ThreePhasePwm::startAll();

  // Battery voltage before anything needs it.
  float v = 0.0f;
  for (int i = 0; i < 16; ++i) v += g_sense.readBatteryVolts();
  s_vbus = v / 16.0f;

  // Zero-current offsets: drivers awake, all phases at 50% duty.
  // (Redone before every alignment, in case the battery was plugged in later.)
  Drv8317::setAwake(true);
  delay(5);
  g_sense.calibrateOffsets(CURRENT_OFFSET_SAMPLES);
  Drv8317::setAwake(false);

  // MT6701 A/B outputs are not valid until ~50 ms after power-up.
  while (millis() < MT6701_STARTUP_MS) {
    tight_loop_contents();
  }

  c1_rateStartUs = micros();
  s_ready = true;
}

void loop() {
  // ---- One-shot requests from core 0 ----
  if (s_clearFaultSeq != c1_clearHandledSeq) {
    const uint32_t seq = s_clearFaultSeq;
    c1_clearHandledSeq = seq;
    // Clear the software latch first, then pulse nSLEEP (~3 ms). Core 0 keeps
    // ignoring fault() until it sees the ack, so it cannot re-enter FAULT on
    // the stale value while the driver is being reset.
    s_activeMode = DriveMode::Off;
    s_requestedMode = DriveMode::Off;
    c1_nfaultCount = 0;
    c1_overcurrentSinceMs = 0;
    s_fault = MotorFault::None;
    Drv8317::clearFault();
    Drv8317::setAwake(false);
    __dmb();  // fault/mode writes visible to core 0 before the ack
    s_clearAckSeq = seq;
  }
  if (s_alignRequestSeq != c1_alignHandledSeq) {
    c1_alignHandledSeq = s_alignRequestSeq;
    if (s_fault == MotorFault::None) {
      runAlignment();
    } else {
      s_alignStatus = AlignStatus::Failed;
    }
  }
  if (s_resetStats) {
    s_resetStats = false;
    g_sense.resetStats();
    c1_loopUsMax = 0;
    s_vbusMin = 99.0f;
    s_vbusMax = 0.0f;
    s_ovBrakeCycles = 0;
    for (auto& e : g_enc) e.resetIndexStats();
  }
  handleDiagRequest();

  // ---- Lock to the PWM period (center of the low-side window) ----
  ThreePhasePwm::waitForPeriodStart();
  if (++c1_divider < FOC_LOOP_DIVIDER) return;
  c1_divider = 0;
#if FOC_DEBUG_PIN >= 0
  gpio_put(FOC_DEBUG_PIN, 1);
#endif

#if CURRENT_SENSE_ENABLED
  g_sense.sample(g_pwm);
  ++c1_senseTotal;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    if (g_sense.valid(i)) ++c1_senseValid[i];
  }
#endif

  // Battery every cycle (one 2 us conversion): SVPWM scales by the real bus,
  // sag and regen pumping are seen within ~1 ms.
  (void)c1_vbatDivider;
  s_vbus = s_vbus + VBUS_FILTER_ALPHA * (g_sense.readBatteryVolts() - s_vbus);
  const float vbus = s_vbus;
  if (vbus < s_vbusMin) s_vbusMin = vbus;
  if (vbus > s_vbusMax) s_vbusMax = vbus;
  const bool ovBrake = vbus > VBUS_OV_BRAKE_V;
  if (ovBrake) s_ovBrakeCycles = s_ovBrakeCycles + 1;
  if (vbus > VBUS_OV_FAULT_V) {
    if (c1_ovSinceMs == 0) c1_ovSinceMs = millis() | 1u;
    else if (millis() - c1_ovSinceMs > VBUS_OV_FAULT_MS) latchFault(MotorFault::Overvoltage);
  } else {
    c1_ovSinceMs = 0;
  }

  // ---- Safety that applies to diagnostics too ----
  if (Drv8317::isAwake()) {
    c1_nfaultCount = Drv8317::faultActive() ? (uint8_t)(c1_nfaultCount + 1) : 0;
    if (c1_nfaultCount >= 3) latchFault(MotorFault::DriverFault);
  }

  // ---- Open-loop diagnostic owns the motors while it runs ----
  if (c1_diag == DiagKind::OpenLoop && openLoopStep(vbus)) {
    endOfCycle();
    return;
  }

  // ---- Mode + safety ----
  if (s_fault == MotorFault::None) {
    applyMode(s_requestedMode);
  }

  const uint32_t nowMs = millis();
  if (s_commandSeq != c1_lastCommandSeq) {
    c1_lastCommandSeq = s_commandSeq;
    c1_lastCommandMs = nowMs;
  }
  bool drive = (s_activeMode == DriveMode::Run) && !ovBrake;
  if (drive && (nowMs - c1_lastCommandMs) > COMMAND_TIMEOUT_MS) {
    latchFault(MotorFault::CommandTimeout);
    drive = false;
  }

  // ---- FOC ----
  bool overcurrent = false;
  for (uint8_t i = 0; i < MOTOR_COUNT; ++i) {
    FocMotor& m = g_motor[i];
    m.setCurrentLoop(s_kp, s_ki, s_ilim, s_rff);
    m.setTarget(s_command[i]);
    m.update(vbus, g_sense.phaseA(i), g_sense.phaseB(i), g_sense.valid(i), drive);
    s_position[i] = m.position();
    s_iq[i] = m.iq();
    s_uq[i] = m.uq();
    if (fabsf(m.iq()) > OVERCURRENT_A) overcurrent = true;
  }

#if CURRENT_SENSE_ENABLED
  if (OVERCURRENT_TIME_MS > 0 && drive) {
    if (!overcurrent) {
      c1_overcurrentSinceMs = 0;
    } else if (c1_overcurrentSinceMs == 0) {
      c1_overcurrentSinceMs = nowMs;
    } else if (nowMs - c1_overcurrentSinceMs > OVERCURRENT_TIME_MS) {
      latchFault(MotorFault::Overcurrent);
    }
  }
#else
  (void)overcurrent;
#endif

  endOfCycle();
}

// ===========================================================================
// core 0 API
// ===========================================================================

bool ready() { return s_ready; }

void setMode(DriveMode m) { s_requestedMode = m; }
DriveMode mode() { return s_activeMode; }

void setCommands(float m1, float m2) {
  s_command[0] = m1;
  s_command[1] = m2;
  s_commandSeq = s_commandSeq + 1;
}

void requestAlign() {
  s_alignStatus = AlignStatus::Aligning;
  s_alignRequestSeq = s_alignRequestSeq + 1;
}

AlignStatus alignStatus() { return s_alignStatus; }
AlignResult alignResult(uint8_t m) { return m < MOTOR_COUNT ? s_alignResult[m] : AlignResult::NotRun; }
int32_t alignCountsPerErev(uint8_t m) { return m < MOTOR_COUNT ? s_alignCounts[m] : 0; }

int32_t position(uint8_t m) { return m < MOTOR_COUNT ? s_position[m] : 0; }
float iq(uint8_t m) { return m < MOTOR_COUNT ? s_iq[m] : 0.0f; }
float command(uint8_t m) { return m < MOTOR_COUNT ? s_uq[m] : 0.0f; }
float busVoltage() { return s_vbus; }
float loopRateHz() { return s_loopRate; }
float currentSenseValidPct(uint8_t m) { return m < MOTOR_COUNT ? s_senseValidPct[m] : 0.0f; }

MotorFault fault() { return s_fault; }

const char* faultName(MotorFault f) {
  switch (f) {
    case MotorFault::None: return "none";
    case MotorFault::DriverFault: return "DRV8317 nFAULT";
    case MotorFault::Overcurrent: return "overcurrent";
    case MotorFault::CommandTimeout: return "command timeout";
    case MotorFault::Overvoltage: return "VBAT overvoltage (regen?) - motors held braked";
  }
  return "?";
}

void clearFault() {
  s_requestedMode = DriveMode::Off;
  s_clearFaultSeq = s_clearFaultSeq + 1;
}

bool clearPending() { return s_clearAckSeq != s_clearFaultSeq; }

void setCurrentLoop(float kp, float ki, float ilim, float r) {
  s_kp = kp;
  s_ki = ki;
  s_ilim = ilim;
  s_rff = r;
}

// ---------- Diagnostics ----------

namespace {
bool startDiag(DiagKind k, uint8_t motor) {
  if (motor >= MOTOR_COUNT || s_diagStatus == DiagStatus::Running) return false;
  if (s_alignStatus == AlignStatus::Aligning) return false;
  s_diagKind = k;
  s_diagMotor = motor;
  s_diagAbort = false;
  s_diagStatus = DiagStatus::Running;
  s_diagReqSeq = s_diagReqSeq + 1;
  return true;
}
}  // namespace

bool startOpenLoop(uint8_t motor, float volts, float elecHz, float seconds) {
  if (s_diagStatus == DiagStatus::Running) return false;
  s_diagVolts = volts;
  s_diagHz = elecHz;
  s_diagSeconds = seconds;
  return startDiag(DiagKind::OpenLoop, motor);
}

bool startRMeas(uint8_t motor) { return startDiag(DiagKind::RMeas, motor); }
void abortDiag() { s_diagAbort = true; }
DiagStatus diagStatus() { return s_diagStatus; }
RMeasResult rmeasResult(uint8_t m) { return m < MOTOR_COUNT ? s_rmeas[m] : RMeasResult{}; }

void scopeArm(uint8_t motor, uint16_t decimation) {
  s_scopeArmed = false;
  s_scopeMotor = motor < MOTOR_COUNT ? motor : 0;
  s_scopeDecim = decimation > 0 ? decimation : 1;
  s_scopeCount = 0;
  s_scopeArmed = true;
}
bool scopeDone() { return !s_scopeArmed && s_scopeCount > 0; }
uint16_t scopeCount() { return s_scopeCount; }
uint8_t scopeMotor() { return s_scopeMotor; }
float scopeDtSeconds() {
  return (float)(s_scopeDecim * FOC_LOOP_DIVIDER) / ThreePhasePwm::frequencyHz();
}
ScopeRow scopeRow(uint16_t i) { return i < SCOPE_SAMPLES ? g_scope[i] : ScopeRow{}; }

FocDebug debugInfo() {
  FocDebug d = {};
  d.loopRateHz = s_loopRate;
  d.loopUsMax = c1_loopUsMax;
  d.periodUs = (uint32_t)(ThreePhasePwm::periodUs() * FOC_LOOP_DIVIDER);
  d.sampleEndUsMax = g_sense.sampleEndUsMax();
  d.lateSamples = g_sense.lateSamples();
  d.totalSamples = g_sense.totalSamples();
  for (uint8_t m = 0; m < MOTOR_COUNT; ++m) {
    for (uint8_t p = 0; p < 3; ++p) d.csaOffsetV[m][p] = g_sense.offsetVolts(m, p);
    d.alignVolts[m] = s_alignVolts[m];
    d.alignAmps[m] = s_alignAmps[m];
    d.elecHz[m] = g_motor[m].elecVelocity() / TWO_PI_F;
    d.z[m] = g_enc[m].indexStats();
  }
  d.vbusMin = s_vbusMin;
  d.vbusMax = s_vbusMax;
  d.ovBrakeCycles = s_ovBrakeCycles;
  return d;
}

void resetDebugStats() { s_resetStats = true; }

}  // namespace motorcore
