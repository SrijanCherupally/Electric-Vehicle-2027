#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>
#include <hardware/pio.h>

// Quadrature (A/B) decoder running on a PIO state machine, so no edges are
// missed at any motor speed and the CPU never takes encoder interrupts.
//
// The decoder reads two CONSECUTIVE pins starting at pinBase. The PIO program
// is the classic pico-examples jump-table decoder; it uses computed jumps, so
// it must be loaded at instruction offset 0 of whichever PIO block is free.
class QuadratureEncoder {
 public:
  explicit QuadratureEncoder(uint pinBase) : pinBase_(pinBase) {}

  bool begin();
  int32_t read();  // raw x4 count, direction as wired (IRQ-safe)
  bool ok() const { return sm_ >= 0; }

  // ---- Z index check (core 1 only: the IRQ runs on the core that calls this) ----
  // On every Z rising edge the count is latched. A healthy encoder + decoder
  // gives exactly ENCODER_CPR counts between index pulses, forever. Any drift
  // means missed / extra A-B edges (noise, a bad cable, too-fast motion) and
  // is exactly the slow error build-up you would never see otherwise.
  void attachIndex(uint pinZ);
  struct IndexStats {
    uint32_t pulses;      // Z edges seen
    int32_t lastCount;    // raw count at the last Z edge
    int32_t drift;        // (lastCount - firstCount) mod CPR, wrapped to +-CPR/2
    int32_t maxAbsDrift;  // worst |drift| seen (1-2 = edge jitter, more = lost counts)
  };
  IndexStats indexStats() const;
  void resetIndexStats();
  void onIndexEdge();  // called from the GPIO IRQ

 private:
  uint pinBase_;
  int pinZ_ = -1;
  volatile uint32_t zPulses_ = 0;
  volatile int32_t zFirst_ = 0;
  volatile int32_t zLast_ = 0;
  volatile int32_t zDrift_ = 0;
  volatile int32_t zMaxDrift_ = 0;
  PIO pio_ = nullptr;
  int sm_ = -1;
};

#endif  // ENCODER_H
