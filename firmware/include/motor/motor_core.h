#ifndef MOTOR_CORE_H
#define MOTOR_CORE_H

#include <Arduino.h>

#include "motor/foc.h"

// The motor engine runs on core 1. It owns the DRV8317s, PWM, ADC and encoders,
// and runs FOC for both motors in lock-step with the PWM.
//
// Core 0 talks to it only through the functions below. Every shared value is a
// single aligned 32-bit word, so reads and writes are atomic across cores.

enum class DriveMode : uint8_t {
  Off = 0,  // drivers asleep, motors coast
  Brake,    // drivers awake, zero voltage vector (phases shorted = dynamic brake)
  Run       // FOC active, following setCommands()
};

enum class AlignStatus : uint8_t { NotAligned = 0, Aligning, Aligned, Failed };

enum class MotorFault : uint8_t {
  None = 0,
  DriverFault,     // DRV8317 pulled nFAULT low (OCP / OTP / UVLO)
  Overcurrent,     // software |Iq| limit
  CommandTimeout,  // core 0 stopped sending commands while in Run
  Overvoltage      // VBAT above VBUS_OV_FAULT_V (regen with the battery disconnected?)
};

namespace motorcore {

constexpr uint8_t MOTOR_COUNT = 2;

// ----- core 1 -----
void setup();
void loop();

// ----- core 0 -----
bool ready();  // core 1 finished hardware init + current offset calibration

void setMode(DriveMode mode);
DriveMode mode();

// Motor-frame commands (V in voltage mode, A in current mode). Positive
// command increases position(m). Call at the control rate while in Run.
void setCommands(float m1, float m2);

void requestAlign();  // both motors, runs asynchronously on core 1
AlignStatus alignStatus();
AlignResult alignResult(uint8_t motor);
int32_t alignCountsPerErev(uint8_t motor);  // measured during the last alignment

int32_t position(uint8_t motor);  // motor-positive counts
float iq(uint8_t motor);          // filtered, A
float command(uint8_t motor);     // last applied Uq, V
float busVoltage();               // filtered battery voltage, V
float loopRateHz();               // measured FOC rate
// Share of FOC cycles (last 0.5 s) whose current sample landed inside the
// low-side windows. Low under load = Iq and the software overcurrent check are
// running on held values; DRV8317 OCP (nFAULT) still protects.
float currentSenseValidPct(uint8_t motor);

MotorFault fault();
const char* faultName(MotorFault f);
void clearFault();     // also returns to Off; completes asynchronously on core 1
bool clearPending();   // true until core 1 has cleared the fault (fault() is stale)

// Current-loop gains (FOC_CURRENT_MODE 1), pushed from params every control tick.
void setCurrentLoop(float kp, float ki, float ilim, float r);

// ===========================================================================
// FOC diagnostics (core 0 API). Everything here is for the bench: wheels off
// the ground, car in READY. Any Run request aborts a running diagnostic.
// ===========================================================================

enum class DiagStatus : uint8_t { Idle = 0, Running, Done, Aborted };

// Open-loop spin: a d-axis voltage vector of `volts` rotating at `elecHz`
// electrical Hz on one motor, ignoring the encoder. Uses: check the phase
// currents are clean sines, check encoder direction / counts / linearity.
bool startOpenLoop(uint8_t motor, float volts, float elecHz, float seconds);
// Phase resistance: two-point current ramp at electrical angle 0 (blocking on
// core 1, ~1-3 s). Rotor snaps to the nearest pole first.
bool startRMeas(uint8_t motor);
void abortDiag();
DiagStatus diagStatus();

struct RMeasResult {
  bool ok;
  float v1, i1, v2, i2;  // the two operating points (V on phase A, A in phase A)
  float ohms;            // (v2 - v1) / (i2 - i1): dead-time voltage drop cancels
  float tauUs;           // current rise time constant from a voltage step (0 = not measured)
  float henries;         // tau * R
};
RMeasResult rmeasResult(uint8_t motor);

// Software oscilloscope: one row per FOC cycle (or every `decimation` cycles)
// of one motor, captured on core 1 at the PWM rate, in any mode.
struct ScopeRow {
  int32_t pos;      // encoder count (motor-positive once aligned)
  float ia, ib, ic; // phase currents, A
  float id, iq;     // A, unfiltered
  float ud, uq;     // applied vector, V
  float theta;      // electrical angle used (encoder), rad
  float thetaCmd;   // open-loop commanded electrical angle (unwrapped), rad
};
void scopeArm(uint8_t motor, uint16_t decimation);
bool scopeDone();
uint16_t scopeCount();
uint8_t scopeMotor();
float scopeDtSeconds();
ScopeRow scopeRow(uint16_t i);

struct FocDebug {
  float loopRateHz;
  uint32_t loopUsMax;        // wrap -> FOC finished, worst case (must stay < PWM period)
  uint32_t periodUs;
  uint32_t sampleEndUsMax;   // wrap -> last ADC conversion done
  uint32_t lateSamples, totalSamples;  // ADC reads outside a low-side window
  float csaOffsetV[MOTOR_COUNT][3];    // zero-current CSA output (expect ~AVDD/2 = 1.65 V)
  float alignVolts[MOTOR_COUNT];       // vector the alignment ramp settled on
  float alignAmps[MOTOR_COUNT];
  float elecHz[MOTOR_COUNT];
  QuadratureEncoder::IndexStats z[MOTOR_COUNT];
  float vbusMin, vbusMax;   // since "foc reset": sag under load / regen pumping
  uint32_t ovBrakeCycles;   // FOC cycles forced to brake by overvoltage
};
FocDebug debugInfo();
void resetDebugStats();

}  // namespace motorcore

#endif  // MOTOR_CORE_H
