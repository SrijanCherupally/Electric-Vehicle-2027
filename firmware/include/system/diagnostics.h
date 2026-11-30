#ifndef DIAGNOSTICS_H
#define DIAGNOSTICS_H

#include <Arduino.h>

// Bench FOC / encoder debugging over USB (core 0). See README "FOC debugging".
//
//   foc                    loop timing, ADC sample timing, CSA offsets, Z-index drift
//   foc reset              clear the timing / drift statistics
//   rmeas <1|2>            phase resistance (wheels up)
//   ol <1|2> <V> <Hz> [s]  open-loop spin + capture (wheels up)
//   enclin <1|2> [V]       encoder linearity over one motor revolution (wheels up)
//   scope <1|2> [decim]    capture phase currents etc. at the FOC rate (any state)
//   scopedump              print the capture as CSV
namespace diagnostics {

// Returns true if argv[0] was a diagnostics command.
bool handle(int argc, char** argv);
void update();  // call from the control tick: reports finished jobs
void printHelp(Print& out);

}  // namespace diagnostics

#endif  // DIAGNOSTICS_H
