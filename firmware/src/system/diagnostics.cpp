#include "system/diagnostics.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "motor/motor_core.h"
#include "system/state.h"

namespace diagnostics {

namespace {

constexpr float TWO_PI_F = 6.28318530718f;

enum class Job : uint8_t { None, RMeas, OpenLoop, EncLin };
Job g_job = Job::None;
uint8_t g_jobMotor = 0;
State g_jobState = State::Ready;  // leaving this state aborts the job

bool parseMotor(const char* s, uint8_t& m) {
  if (s == nullptr) return false;
  const int v = atoi(s);
  if (v < 1 || v > motorcore::MOTOR_COUNT) return false;
  m = (uint8_t)(v - 1);
  return true;
}

bool parseFloat(const char* s, float& out) {
  if (s == nullptr) return false;
  char* end = nullptr;
  out = strtof(s, &end);
  return end != s && *end == '\0';
}

bool needReady() {
  if (state::current() != State::Ready) {
    Serial.println("needs READY (aligned, not running). Wheels off the ground!");
    return false;
  }
  if (g_job != Job::None || motorcore::diagStatus() == motorcore::DiagStatus::Running) {
    Serial.println("busy: a diagnostic is running ('stop' aborts it)");
    return false;
  }
  g_jobState = State::Ready;
  return true;
}

// Open loop needs no encoder, so it may also run after a failed alignment (one
// motor on the bench, no encoder yet). Nothing else limits the current there, so
// the voltage is capped at what drove <= FOC_ALIGN_CURRENT_A during alignment.
bool openLoopAllowed(uint8_t m, float& volts) {
  if (state::current() != State::Fault) return needReady();
  const AlignResult r = motorcore::alignResult(m);
  const float cap = motorcore::debugInfo().alignVolts[m];
  if (motorcore::fault() != MotorFault::None || motorcore::clearPending() ||
      (r != AlignResult::Ok && r != AlignResult::NoMotion && r != AlignResult::PolePairMismatch) ||
      cap <= 0.0f) {
    Serial.println("not available in this fault ('status' for the reason, 'clear' to retry)");
    return false;
  }
  if (g_job != Job::None || motorcore::diagStatus() == motorcore::DiagStatus::Running) {
    Serial.println("busy: a diagnostic is running ('stop' aborts it)");
    return false;
  }
  if (volts > cap) volts = cap;
  g_jobState = State::Fault;
  return true;
}

uint16_t decimationFor(float seconds) {
  const float periods = seconds * (float)PWM_FREQUENCY_HZ / (float)FOC_LOOP_DIVIDER;
  const float d = ceilf(periods / (float)SCOPE_SAMPLES);
  return (uint16_t)(d < 1.0f ? 1.0f : d);
}

float safeVolts(float v) {
  // Default/limit from the alignment ramp: the voltage that drove FOC_ALIGN_CURRENT_A.
  const motorcore::FocDebug d = motorcore::debugInfo();
  float cap = FOC_ALIGN_VOLTAGE_V;
  for (uint8_t m = 0; m < motorcore::MOTOR_COUNT; ++m) {
    if (d.alignVolts[m] > 0.0f && d.alignVolts[m] < cap) cap = d.alignVolts[m];
  }
  if (v <= 0.0f) return cap;
  return v;
}

// ---------------------------------------------------------------------------

void printFoc() {
  const motorcore::FocDebug d = motorcore::debugInfo();
  Serial.printf("FOC loop %.0f Hz, worst cycle %lu us of %lu us period%s\n", d.loopRateHz,
                (unsigned long)d.loopUsMax, (unsigned long)d.periodUs,
                d.loopUsMax > d.periodUs * 8 / 10 ? "  <-- TOO SLOW (missing PWM periods)" : "");
  const float latePct = d.totalSamples ? 100.0f * d.lateSamples / d.totalSamples : 0.0f;
  Serial.printf("ADC: last conversion done %lu us after the wrap; %lu of %lu phase reads late "
                "(%.2f%%)%s\n",
                (unsigned long)d.sampleEndUsMax, (unsigned long)d.lateSamples,
                (unsigned long)d.totalSamples, latePct,
                latePct > 1.0f ? "  <-- currents unreliable, lower PWM_FREQUENCY_HZ or voltage" : "");
  Serial.printf("VBAT: now %.2f V, min %.2f / max %.2f since reset%s; %lu overvoltage brake cycles\n",
                motorcore::busVoltage(), d.vbusMin, d.vbusMax,
                d.vbusMin < 7.0f ? "  <-- deep sag: cells weak / high resistance (use NiMH)" : "",
                (unsigned long)d.ovBrakeCycles);
  for (uint8_t m = 0; m < motorcore::MOTOR_COUNT; ++m) {
    const auto& z = d.z[m];
    Serial.printf("M%u: CSA zero A %.3f B %.3f C %.3f V (expect ~1.65)%s\n", m + 1,
                  d.csaOffsetV[m][0], d.csaOffsetV[m][1], d.csaOffsetV[m][2],
                  (fabsf(d.csaOffsetV[m][0] - 1.65f) > 0.2f || fabsf(d.csaOffsetV[m][1] - 1.65f) > 0.2f ||
                   fabsf(d.csaOffsetV[m][2] - 1.65f) > 0.2f)
                      ? "  <-- check battery / CSAREF"
                      : "");
    Serial.printf("    align %.2f V -> %.2f A, %ld counts/e-rev (=> %.2f pole pairs at %d CPR), "
                  "speed %.1f Hz elec\n",
                  d.alignVolts[m], d.alignAmps[m], (long)motorcore::alignCountsPerErev(m),
                  motorcore::alignCountsPerErev(m) > 0
                      ? (float)ENCODER_CPR / (float)motorcore::alignCountsPerErev(m)
                      : 0.0f,
                  ENCODER_CPR, d.elecHz[m]);
    Serial.printf("    Z index: %lu pulses, drift %ld counts (worst %ld)%s\n",
                  (unsigned long)z.pulses, (long)z.drift, (long)z.maxAbsDrift,
                  z.pulses < 2       ? "  (spin it a few turns to test)"
                  : z.maxAbsDrift <= 2 ? "  OK: no lost counts"
                                       : "  <-- LOST/EXTRA COUNTS: cable, noise, magnet or speed");
  }
}

void finishRMeas() {
  const motorcore::RMeasResult r = motorcore::rmeasResult(g_jobMotor);
  if (!r.ok) {
    Serial.printf("rmeas M%u: FAILED (could not reach %.2f A; open phase or CSA problem?)\n",
                  g_jobMotor + 1, RMEAS_CURRENT_A);
    return;
  }
  Serial.printf("rmeas M%u: %.2f V -> %.3f A, %.2f V -> %.3f A  =>  R = %.3f ohm (phase)\n",
                g_jobMotor + 1, r.v1, r.i1, r.v2, r.i2, r.ohms);
  if (r.tauUs > 0.0f) {
    const float w = 2.0f * 3.14159265f * FOC_CURRENT_BANDWIDTH_HZ;
    Serial.printf("  tau %.0f us  =>  L ~ %.0f uH (phase); %s\n", r.tauUs, r.henries * 1e6f,
                  r.tauUs < 1.5f * 1e6f / PWM_FREQUENCY_HZ ? "faster than ~1 PWM period: L is an upper bound"
                                                           : "ok");
    Serial.printf("  current loop for %.0f Hz bandwidth:  set foc_kp %.3f   set foc_ki %.1f   set foc_r %.3f\n",
                  FOC_CURRENT_BANDWIDTH_HZ, w * r.henries, w * r.ohms, r.ohms);
  }
  Serial.printf("  voltage-mode stall current at the %.1f V limit would be %.1f A\n",
                MOTOR_VOLTAGE_LIMIT_V, r.ohms > 0.0f ? MOTOR_VOLTAGE_LIMIT_V / r.ohms : 0.0f);
  if (r.ohms < 2.0f) {
    Serial.println("  LOW-RESISTANCE MOTOR: set FOC_CURRENT_MODE 1 (current loop) and");
    Serial.printf("  FOC_PHASE_RESISTANCE_OHM %.3f in config.h; voltage mode can hit the DRV8317 "
                  "current limit at stall.\n",
                  r.ohms);
  }
}

// RMS of each phase current: equal on a healthy driver + motor.
void finishOpenLoop() {
  const uint16_t n = motorcore::scopeCount();
  double sum[3] = {0, 0, 0}, sq[3] = {0, 0, 0};
  for (uint16_t i = 0; i < n; ++i) {
    const motorcore::ScopeRow r = motorcore::scopeRow(i);
    const float c[3] = {r.ia, r.ib, r.ic};
    for (int k = 0; k < 3; ++k) sum[k] += c[k], sq[k] += (double)c[k] * c[k];
  }
  float rms[3] = {0, 0, 0};
  for (int k = 0; k < 3 && n > 0; ++k) {
    const double mean = sum[k] / n;
    rms[k] = (float)sqrt(fmax(0.0, sq[k] / n - mean * mean));
  }
  Serial.printf("ol M%u done: phase current RMS A %.3f B %.3f C %.3f A (should be equal), %u rows, "
                "'scopedump' to export\n",
                g_jobMotor + 1, rms[0], rms[1], rms[2], n);
}

// Encoder linearity: rotor follows a slow open-loop field for one motor rev.
// Residual = measured mech angle - best linear fit of commanded mech angle.
void finishEncLin() {
  const uint16_t n = motorcore::scopeCount();
  if (n < 50) {
    Serial.println("enclin: no data captured");
    return;
  }
  const uint16_t start = n / 10;  // skip the start-up transient
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  uint16_t cnt = 0;
  for (uint16_t i = start; i < n; ++i) {
    const motorcore::ScopeRow r = motorcore::scopeRow(i);
    const double x = r.thetaCmd / (double)MOTOR_POLE_PAIRS;
    const double y = r.pos * (double)TWO_PI_F / (double)ENCODER_CPR;
    sx += x; sy += y; sxx += x * x; sxy += x * y;
    ++cnt;
  }
  const double den = cnt * sxx - sx * sx;
  if (fabs(den) < 1e-9) {
    Serial.println("enclin: rotor did not move (raise the voltage)");
    return;
  }
  const double k = (cnt * sxy - sx * sy) / den;
  const double b = (sy - k * sx) / cnt;
  double emin = 1e9, emax = -1e9, c1 = 0, s1 = 0, cp = 0, sp = 0;
  for (uint16_t i = start; i < n; ++i) {
    const motorcore::ScopeRow r = motorcore::scopeRow(i);
    const double x = r.thetaCmd / (double)MOTOR_POLE_PAIRS;
    const double y = r.pos * (double)TWO_PI_F / (double)ENCODER_CPR;
    const double e = y - (k * x + b);
    if (e < emin) emin = e;
    if (e > emax) emax = e;
    c1 += e * cos(x); s1 += e * sin(x);
    cp += e * cos(x * MOTOR_POLE_PAIRS); sp += e * sin(x * MOTOR_POLE_PAIRS);
  }
  const double toDeg = 57.2957795;
  const double h1 = 2.0 * sqrt(c1 * c1 + s1 * s1) / cnt * toDeg;
  const double hp = 2.0 * sqrt(cp * cp + sp * sp) / cnt * toDeg;
  Serial.printf("enclin M%u: %u samples, scale %.4f (%.0f counts per motor rev, expect %d)%s\n",
                g_jobMotor + 1, cnt, fabs(k), fabs(k) * ENCODER_CPR, ENCODER_CPR,
                fabs(fabs(k) - 1.0) > 0.02 ? "  <-- PPR or pole pairs wrong / slipping" : "");
  Serial.printf("  error pk-pk %.2f mech deg; 1x/rev %.2f deg (magnet off-center), "
                "%dx/rev %.2f deg (cogging + open-loop lag)\n",
                (emax - emin) * toDeg, h1, MOTOR_POLE_PAIRS, hp);
  Serial.printf("  => worst FOC angle error ~%.0f elec deg (keep < ~20)\n",
                0.5 * (emax - emin) * toDeg * MOTOR_POLE_PAIRS);
  Serial.println("  This error is periodic: it repeats every rev and does NOT accumulate into");
  Serial.println("  distance. 'scopedump' for the raw data.");
}

void cmdScopeDump() {
  const uint16_t n = motorcore::scopeCount();
  if (!motorcore::scopeDone()) {
    Serial.printf("capture not finished (%u / %d rows)\n", n, SCOPE_SAMPLES);
    if (n == 0) return;
  }
  const float dt = motorcore::scopeDtSeconds();
  Serial.printf("# motor %u, dt %.6f s\n", motorcore::scopeMotor() + 1, dt);
  Serial.println("t,pos,ia,ib,ic,id,iq,ud,uq,theta,theta_cmd");
  for (uint16_t i = 0; i < n; ++i) {
    const motorcore::ScopeRow r = motorcore::scopeRow(i);
    Serial.printf("%.6f,%ld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f\n", i * dt, (long)r.pos,
                  r.ia, r.ib, r.ic, r.id, r.iq, r.ud, r.uq, r.theta, r.thetaCmd);
  }
  Serial.printf("# %u rows\n", n);
}

}  // namespace

bool handle(int argc, char** argv) {
  const char* c = argv[0];
  uint8_t m = 0;
  if (!strcasecmp(c, "foc")) {
    if (argc >= 2 && !strcasecmp(argv[1], "reset")) {
      motorcore::resetDebugStats();
      Serial.println("FOC stats cleared");
    } else {
      printFoc();
    }
  } else if (!strcasecmp(c, "rmeas")) {
    if (argc < 2 || !parseMotor(argv[1], m)) {
      Serial.println("usage: rmeas <1|2>");
    } else if (needReady() && motorcore::startRMeas(m)) {
      g_job = Job::RMeas;
      g_jobMotor = m;
      Serial.printf("rmeas M%u: ramping current at a fixed angle (rotor will snap once)...\n", m + 1);
    }
  } else if (!strcasecmp(c, "ol")) {
    float v, hz, s = 2.0f;
    if (argc < 4 || !parseMotor(argv[1], m) || !parseFloat(argv[2], v) || !parseFloat(argv[3], hz) ||
        (argc >= 5 && !parseFloat(argv[4], s))) {
      Serial.println("usage: ol <1|2> <volts> <elec Hz> [seconds]   e.g. ol 1 0.5 5 2");
    } else if (v = fminf(fabsf(v), MOTOR_VOLTAGE_LIMIT_V); openLoopAllowed(m, v)) {
      s = fminf(fmaxf(s, 0.2f), 20.0f);
      motorcore::scopeArm(m, decimationFor(s));
      if (motorcore::startOpenLoop(m, v, hz, s)) {
        g_job = Job::OpenLoop;
        g_jobMotor = m;
        Serial.printf("ol M%u: %.2f V at %.2f Hz elec for %.1f s (capturing; 'scopedump' after)\n",
                      m + 1, v, hz, s);
      }
    }
  } else if (!strcasecmp(c, "enclin")) {
    float v = 0.0f;
    if (argc < 2 || !parseMotor(argv[1], m) || (argc >= 3 && !parseFloat(argv[2], v))) {
      Serial.println("usage: enclin <1|2> [volts]");
    } else if (needReady()) {
      v = safeVolts(v);
      const float hz = 1.0f;  // 1 electrical rev per second: slow, rotor follows closely
      const float s = (float)MOTOR_POLE_PAIRS / hz + 0.5f;
      motorcore::scopeArm(m, decimationFor(s));
      if (motorcore::startOpenLoop(m, v, hz, s)) {
        g_job = Job::EncLin;
        g_jobMotor = m;
        Serial.printf("enclin M%u: one slow motor rev at %.2f V (%.1f s)...\n", m + 1, v, s);
      }
    }
  } else if (!strcasecmp(c, "scope")) {
    int decim = 1;
    if (argc < 2 || !parseMotor(argv[1], m)) {
      Serial.println("usage: scope <1|2> [decimation]   (1 = every FOC cycle = 0.1 s of data)");
    } else {
      if (argc >= 3) decim = atoi(argv[2]);
      if (decim < 1) decim = 1;
      motorcore::scopeArm(m, (uint16_t)decim);
      Serial.printf("scope M%u armed: %d rows, %.3f s ('scopedump' when done)\n", m + 1,
                    SCOPE_SAMPLES, SCOPE_SAMPLES * decim / (float)PWM_FREQUENCY_HZ);
    }
  } else if (!strcasecmp(c, "scopedump")) {
    cmdScopeDump();
  } else {
    return false;
  }
  return true;
}

void update() {
  if (g_job == Job::None) return;
  // "stop" or a START press aborts.
  if (state::current() != g_jobState) motorcore::abortDiag();
  const motorcore::DiagStatus st = motorcore::diagStatus();
  if (st == motorcore::DiagStatus::Running) return;
  const Job job = g_job;
  g_job = Job::None;
  if (st == motorcore::DiagStatus::Aborted) {
    Serial.println("diagnostic aborted (fault, run start, low battery, or 'stop')");
    return;
  }
  switch (job) {
    case Job::RMeas: finishRMeas(); break;
    case Job::OpenLoop: finishOpenLoop(); break;
    case Job::EncLin: finishEncLin(); break;
    default: break;
  }
}

void printHelp(Print& out) {
  out.println(
      "---- FOC / encoder debugging (wheels off the ground) ----\n"
      "  foc [reset]             loop + ADC timing, CSA zero, Z-index drift\n"
      "  rmeas <1|2>             phase resistance -> voltage vs current mode advice\n"
      "  ol <1|2> <V> <Hz> [s]   open-loop spin + capture (currents should be sines)\n"
      "  enclin <1|2> [V]        encoder error over one motor rev\n"
      "  scope <1|2> [decim]     capture currents at the FOC rate (works during runs)\n"
      "  scopedump               CSV of the capture (paste into a spreadsheet / Teleplot)");
}

}  // namespace diagnostics
