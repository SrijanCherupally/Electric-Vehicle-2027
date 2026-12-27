# EV Controller 2027 firmware

Firmware for the [EV Controller v1](../hardware/controller-v1) board (RP2350B + 2x DRV8317H, dual-motor FOC) for the 2027 Science Olympiad Div C Electric Vehicle event.

This version uses the motor encoders and the gyro for navigation. The odometry pods are not used yet.

## The run (2027 rules)

```
Start ──────── bottle (2/3/4 m) ════ push ════► bottle past Bottle Line
  MP=0           xContact                         xPush
                                     ◄── reverse ── MP stops on Target Point (xFinal)
```

All positions are the Measurement Point (MP, rear of the car) measured from the Start Point. The planner works out these positions from the parameters:

| | |
|---|---|
| `xContact` | `bottle_start - mp_to_bottle` (the pusher meets the bottle) |
| `xPush` | the bottle's near side ends `bottle_margin` past the Bottle Line (`target_distance + bottle_line`) |
| `xFinal` | `target_distance + distance_trim` |

It then picks one cruise speed so that start delay + push + dwell + reverse takes exactly `target_time + time_trim`. Near the bottle it slows to `contact_speed`. Run `plan` to see the numbers.

## Building / uploading

Open the repo folder in VS Code with the PlatformIO extension installed. `platformio.ini` sits at the repo root and points at `firmware/`.

- **Board:** `solderparty_rp2350_stamp_xl`. This is the earlephilhower **RP2350B** variant (48 GPIO, 16 MB flash, 12 MHz crystal), which matches this board. Do not use `rpipico2`: that is the RP2350A and cannot reach GPIO 30-47.
- **First upload:** hold BOOT (SW3), tap RESET (SW1), release BOOT. The board shows up as a USB drive. After that, normal uploads over USB work.
- **Serial monitor:** 115200 baud. Type `help`.

## Code layout

```
firmware/
  include/config.h       every tunable, with units ([P] = changeable over USB)
  include/hardware.h     pin map from the schematic netlist
  motor/                 core 1 FOC engine + core 0 wheel control
    drv8317              nSLEEP / nFAULT + phase-aligned 3-phase PWM
    encoder              PIO quadrature decoder (no interrupts)
    current_sense        ADC sampling, synced to the low-side window
    foc                  Clarke/Park/SVPWM, alignment, voltage or current mode
    motor_core           the core 1 loop + the only API core 0 uses
    drivetrain           counts -> meters, per-wheel speed loops
  sensors/
    imu                  ICM-42688-P yaw rate, bias calibration
    tokmas_imu           driver for the TOKMAS ICM-42688-P (different register map)
    battery              pack voltage + low warning
  control/
    trajectory           analytic trapezoid motion profiles
    run_plan             the 2027 run: geometry + time solve
    localizer            x / y / heading from encoders + gyro
    controller           trajectory tracking (along-track, heading, lateral)
  system/
    params               runtime parameters, saved in flash
    state                BOOT -> ALIGN -> CAL -> READY -> RUN -> FINISHED / FAULT
    commands             USB command line
    telemetry            Teleplot live view + RAM run log (CSV dump)
    ui                   START button, status LED
    diagnostics          FOC / encoder bench tools (foc, rmeas, ol, enclin, scope)
  src/main.cpp           core 0 loop at CONTROL_HZ, core 1 runs motorcore
```

**Core split.** Core 1 runs only FOC. Each PWM period it waits for the counter wrap, samples the current, reads both encoders and commutates both motors. Core 0 runs everything else at 1 kHz. The two cores only talk through `motor/motor_core.h`.

## Bring-up checklist (do once per build)

Do this with the car on a stand, wheels off the ground.

1. **Encoders need no setup.** The encoder boards use the MT6701QT-ACD (LCSC C49257133), which comes factory-programmed: ABZ output, 1024 PPR, Z width 1 LSB. ABZ is selected in hardware (MODE tied to GND on the encoder PCB). Keep `MT6701_ABZ_PPR = 1024`.
2. **Check `config.h` against the real hardware:** `MOTOR_POLE_PAIRS`, `GEAR_RATIO`, and `CSA_GAIN_V_PER_A`: 1.0 for controller v1.2, where the DRV8317H GAIN pin floats; 0.25 for v1 / v1.1, where GAIN is tied to AGND (DRV8317H datasheet GAIN table).
3. **Boot and watch the serial log.** First check the `IMU:` lines. The TOKMAS ICM-42688-P on the BOM (LCSC C54308212) is not register-compatible with the TDK part, so it has its own driver: expect `IMU: TOKMAS part, chip ID 0xA1`, then about 1 g and `gyro live`. A TDK part prints `WHO_AM_I = 0x47`. An ID of 0x00 or 0xFF means there was no SPI response. `imu` prints the IDs, a live sample and a register dump. After that the log should go `ALIGN: ok` → `GYRO` → `READY`. For each motor, alignment prints a line like `ALIGN M1: ok, 585 counts/e-rev (expect 585) -> MT6701 ~1024 PPR`. If alignment fails, it tells you why:
   - **no encoder counts:** check the SH1.0 cable orientation (these cables are often reversed), the magnet gap (0.5–2 mm) and centering (within 0.3 mm), the 3V3 at the port, and the motor phases
   - **counts per e-rev wrong:** almost always `MOTOR_POLE_PAIRS` (585 counts/e-rev is what a 7-pole-pair motor gives at 1024 PPR)
4. **Check directions.** Run `mtest 1`. Both wheels should spin **forward**. If one spins backwards, flip `LEFT_WHEEL_DIR` / `RIGHT_WHEEL_DIR`. If left and right are swapped, swap `LEFT_MOTOR_INDEX` / `RIGHT_MOTOR_INDEX`.
5. **Check the gyro sign.** Run `tele on`, then turn the car counter-clockwise by hand. `heading_deg` should increase. If it doesn't, flip `IMU_YAW_SIGN`.
6. **Measure the back-EMF feedforward.** Run `kvcal 2`, then `save`. This sets `kff_vel`.
7. **Check current-sense coverage under load.** During `mtest`, `status` shows `current samples valid N% / N%`. Current is only sampled while the low-side FET is on. At high phase duty that window gets too short, so the sample is dropped and the last good value is held. If coverage stays low at your run voltage, the iq readings and the software overcurrent check are running on stale values. DRV8317 OCP (nFAULT) still protects the hardware either way.

## FOC debugging (do this before the first floor run)

FOC fails in a handful of known ways. Each one has a command here that finds it, so you rarely need an oscilloscope. When you do want one, the board has test points for it.

Do all of this **on a stand, with the wheels off the ground, on the real battery pack** (8x AA NiMH). Do not hot-plug the board into a bench supply: a low-resistance supply plus the board's ceramic caps can ring to about 20 V when it connects. Turn the supply output on after connecting it, or use the battery.

### Order of tests

| # | Command | What good looks like | If not |
|---|---|---|---|
| 1 | `foc` (no motor moving) | CSA zero A/B/C about **1.65 V**; worst cycle well under the 50 us period; 0% late ADC reads | Zero far from 1.65 V: battery missing when offsets were taken (re-run `align`), or a dead CSA |
| 2 | `align` (automatic at boot) | `ALIGN M1: ok, 585 counts/e-rev` for a 7 pole-pair motor. `foc` prints the pole pairs it implies | Wrong counts: set `MOTOR_POLE_PAIRS` to the printed value. "no encoder counts": cable orientation, magnet gap, 3V3 |
| 3 | `rmeas 1`, `rmeas 2` | R in ohms, L in uH, plus a ready-made `set foc_kp / foc_ki / foc_r` line | R below ~2 ohm (drone / 400 kV motors): set `FOC_CURRENT_MODE 1` and use the printed gains. Voltage mode would put Uq/R amps through a stalled motor |
| 4 | `enclin 1`, `enclin 2` | Scale 1.000 (4096 counts/rev); error pk-pk a few mech degrees | Large 1x/rev error = magnet off-center. Large Nx/rev = cogging or too little voltage (pass a higher V) |
| 5 | spin a wheel 20+ turns by hand, then `foc` | `Z index: ... drift 0 (worst 1-2) OK` | Drift that grows = lost or extra encoder edges: cable, noise, missing ground, magnet too far |
| 6 | `ol 1 0.5 5 2`, then `scopedump` | ia, ib, ic are clean sines 120 deg apart, the same size | Flat tops = CSA clipping (lower V). One phase dead = motor wire or connector. Noisy / steppy = see the timing line in `foc` |
| 7 | `mtest 1`, then `scope 1 10` while it spins, then `scopedump` | iq steady, id near 0 | id large = electrical zero wrong (re-run `align`). iq oscillating = current gains too high |
| 8 | `kvcal 2`, `save` | kff_vel measured | |

Paste `scopedump` output into a spreadsheet or Teleplot and plot ia/ib/ic against t. That is the "probe the currents, they should be sinusoidal" check, sampled at the PWM rate, on all three phases at once.

### Test points (bottom side, controller v1.2)

All pads are 1.3 mm and labeled on the back silkscreen.

**Motor 1 line** along the left edge (as seen from the top; it is on the right when you flip the board), from top to bottom:

| Pad | Signal | Scale |
|---|---|---|
| 3V3 | Logic supply | |
| GND | Scope ground | |
| M1 IA | Motor 1 phase A current-sense output | 1.65 V = 0 A, **1 V/A** (+-1.65 A) |
| M1 IC | Motor 1 phase C current-sense output | same |
| GND | Scope ground | |
| VBAT | Battery bus | watch sag while accelerating and pumping while braking |

**Motor 2**, next to its driver: **M2 IC** (phase C current, same scale) with a **GND** pad beside it.

Phase B has no pad (its trace is the middle of a 0.4 mm bundle). On a scope, IB = -(IA + IC); `scopedump` logs all three phases.

On a v1 / v1.1 board the pads are IA1, IC2, VBAT and 3V3 with nearby GND pads, at **0.25 V/A**.

The sense output only means something while that phase's low-side FET is on. On a scope you will see a chopped waveform whose envelope is the sine. Trigger on the FOC loop pin to see where the firmware samples: set `FOC_DEBUG_PIN 6` (J10 pin 3, "IO"), and that pin goes high while core 1 runs FOC. The phase voltages can be probed on the MR30 pins.

### What the firmware already defends against

- **Sampling outside the current window.** Each motor reads the two phases with the lowest duty and rebuilds the third, so high duty never gives garbage current. `foc` counts any late read.
- **Low-resistance motors.** Alignment ramps the voltage until 1 A flows instead of using a fixed 2 V. `rmeas` warns and gives current-loop gains.
- **Encoder latency.** The angle is advanced by speed x 1.5 PWM periods. This matters for fast, belted motors.
- **Lost encoder counts.** The Z-index drift check runs all the time. Alignment fails loudly on wrong PPR or pole pairs.
- **Regen pumping the battery bus.** Above 17.5 V the drivers are held on the zero vector (dynamic brake, which does not pump). Above 19.5 V for 5 ms it latches a fault and stays braked, not Hi-Z. The SMF13A TVS on VBAT clamps short spikes.
- **No battery (USB only).** Alignment and diagnostics refuse to drive below 5 V, and current offsets are re-taken at every alignment.
- **Driver faults, overcurrent, a stalled core 0.** nFAULT, the software Iq limit and the command watchdog all latch a fault.

### Hardware notes

- Use NiMH (Eneloop-type), not alkaline. Alkaline sags 4-6 V at 3 A and gets worse every run. `foc` prints the minimum VBAT since `foc reset`.
- Solder a 100-220 uF / 25 V electrolytic across the battery pack leads, right at the XT30 pigtail. It damps hot-plug ringing and absorbs braking energy. It holds about 16 mJ, which is decoupling, not energy storage under the rules.
- Never disconnect the battery while a wheel is spinning fast. With nothing to absorb regen, the bus pumps up. The firmware brakes, but do not rely on it.

## Calibration (on the floor)

- **Wheel diameter:** drive a run, measure how far the car actually went, then set `wheel_dia` to `wheel_dia * actual / reported`.
- **Track width / gyro scale:** spin the car 10 turns by hand. `heading_deg` should read 3600; adjust `gyro_scale` until it does.
- **Distance and time trims:** after a few runs, set `distance_trim` to the average stop error and `time_trim` to the average time error.
- **Bottle:** tune `bottle_margin` (bottle ends just past the line for the -20 bonus) and `contact_speed` (bottle must stay upright and in the pusher).
- **Logs:** after any run, `dump` prints a CSV (reference vs actual position, speed, heading, motor commands) you can paste into a spreadsheet.

## Competition day

```
set target_distance 7.25
set target_time 14.5
set bottle_line 1.75
level regional          (or state / national)
plan                    check: valid, OK (not LATE)
save
```

Then put the MP over the Start Point and press START with the pencil. The LED shows the state:

| LED | Meaning |
|---|---|
| slow blink | ready |
| solid | running |
| double blink | finished |
| strobe | fault |

When a run finishes, press START again to re-arm. In a fault, hold START for 1.5 s (or type `clear`) to re-align.

Only the pencil may start the run, so `go` over USB is for bench testing only.

## Safety behavior

- The DRV8317 nFAULT pin, a software overcurrent check, and a command watchdog on core 1 all latch a fault and put the drivers to sleep.
- VBAT overvoltage (regen) brakes on the zero vector above 17.5 V and latches a braked fault above 19.5 V.
- Falling more than `MAX_TRACKING_ERROR_M` behind or ahead of the plan aborts the run.
- A fresh START press during a run (after 1 s) aborts it.

## Not done yet

- Odometry pods (J7/J8): the pins are in `hardware.h`.
- Encoder Z index: could be used to skip the boot alignment.
- Expansion UART (J10).
