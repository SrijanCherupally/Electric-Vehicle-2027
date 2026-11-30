#ifndef FOC_H
#define FOC_H

#include <Arduino.h>

#include "motor/drv8317.h"
#include "motor/encoder.h"

// ---------------------------------------------------------------------------
// FOC math (pure functions, no hardware)
// ---------------------------------------------------------------------------
namespace foc {

struct AlphaBeta {
  float alpha;
  float beta;
};

struct DQ {
  float d;
  float q;
};

float wrapAngle(float a);  // -> [0, 2pi)

// Clarke transform with ia + ib + ic = 0.
AlphaBeta clarke(float ia, float ib);
DQ park(AlphaBeta x, float sinTheta, float cosTheta);
AlphaBeta inversePark(DQ x, float sinTheta, float cosTheta);

// Space-vector PWM via midpoint clamping: returns duties 0..1 for a, b, c.
void svpwm(AlphaBeta v, float vbus, float& da, float& db, float& dc);

// Largest voltage vector svpwm() can make without any phase clipping at
// PWM_MAX_DUTY. Midpoint clamping gives duty = 0.5 +- (hi - lo) / (2 vbus) and
// hi - lo peaks at sqrt(3) |V|, so |V| <= (2 * PWM_MAX_DUTY - 1) * vbus / sqrt(3).
float maxVoltage(float vbus);

}  // namespace foc

// ---------------------------------------------------------------------------
// One BLDC motor under field-oriented control (runs on core 1)
// ---------------------------------------------------------------------------

enum class AlignResult : uint8_t {
  NotRun = 0,
  Ok,
  EncoderMissing,   // PIO decoder could not start
  NoMotion,         // encoder did not move during the sweep
  PolePairMismatch, // moved, but not CPR / pole pairs counts per e-rev
  NoBattery         // bus voltage too low to drive (USB only?)
};

const char* alignResultName(AlignResult r);

class FocMotor {
 public:
  FocMotor(ThreePhasePwm& pwm, QuadratureEncoder& encoder) : pwm_(pwm), enc_(encoder) {}

  void begin();

  // Blocking (~2 s): finds encoder direction and the electrical zero.
  // The wheel turns up to one electrical revolution; lift it or let it roll.
  // alignVolts: vector amplitude, picked by motor_core from a current ramp so a
  // low-resistance motor is not hit with FOC_ALIGN_VOLTAGE_V straight away.
  AlignResult align(float vbus, float alignVolts);
  bool aligned() const { return aligned_; }

  // Command: volts on q (voltage mode) or amps on q (current mode).
  void setTarget(float target) { target_ = target; }
  void setCurrentLoop(float kp, float ki, float ilim, float r) { kp_ = kp; ki_ = ki; ilim_ = ilim; rff_ = r; }

  // One commutation step. Reads the encoder, so call every FOC cycle even
  // when braking to keep position() fresh. currentValid = false holds the last
  // measured currents (sample missed the low-side window).
  void update(float vbus, float ia, float ib, bool currentValid, bool drive);
  // update() split in two, for diagnostics that drive the bridge themselves:
  void measure(float ia, float ib, bool currentValid);  // encoder + Park, no output
  void commutate(float vbus, bool drive);               // FOC output from the last measure()
  void brake();  // zero voltage vector: phases shorted through the low sides
  void holdVector(float volts, float angle, float vbus);  // open-loop d-axis vector

  // Motor-positive position: positive target makes this count up.
  int32_t position() const { return position_; }
  float iq() const { return iqFilt_; }
  float id() const { return idFilt_; }
  float uq() const { return uq_; }
  float ud() const { return ud_; }
  float idRaw() const { return idRaw_; }  // unfiltered, this FOC cycle
  float iqRaw() const { return iqRaw_; }
  float theta() const { return theta_; }  // electrical angle used this cycle (rad)
  float elecVelocity() const { return omegaE_; }  // rad/s electrical, filtered
  int8_t direction() const { return dir_; }
  int32_t countsPerElectricalRev() const { return countsPerErev_; }

 private:
  float electricalAngle(int32_t raw) const;
  void applyVoltage(float ud, float uq, float angle, float vbus);

  ThreePhasePwm& pwm_;
  QuadratureEncoder& enc_;

  bool aligned_ = false;
  int8_t dir_ = 1;
  int32_t zeroOffset_ = 0;
  int32_t countsPerErev_ = 0;
  int32_t position_ = 0;
  int32_t lastRaw_ = 0;
  bool haveLastRaw_ = false;
  float omegaE_ = 0.0f;
  float theta_ = 0.0f;
  float idRaw_ = 0.0f;  // last VALID measured dq currents (held when a sample is dropped)
  float iqRaw_ = 0.0f;
  float ud_ = 0.0f;

  float target_ = 0.0f;
  float uq_ = 0.0f;
  float iqFilt_ = 0.0f;
  float idFilt_ = 0.0f;

  // Current-mode PI state
  float iqInt_ = 0.0f;
  float kp_ = 0.0f, ki_ = 0.0f, ilim_ = 0.0f, rff_ = 0.0f;
  float idInt_ = 0.0f;
};

#endif  // FOC_H
