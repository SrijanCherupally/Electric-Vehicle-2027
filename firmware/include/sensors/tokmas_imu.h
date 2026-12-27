#ifndef TOKMAS_IMU_H
#define TOKMAS_IMU_H

#include <Arduino.h>

// Driver for the TOKMAS "ICM-42688-P" (LCSC C54308212) on SPI0. Despite the
// name it shares only the footprint with the TDK part: the chip ID, data, range
// and power registers are all different. Register map: TOKMAS datasheet, sec. 9.
namespace tokmas {

constexpr uint8_t REG_CHIP_ID = 0x1F;
constexpr uint8_t CHIP_ID = 0xA1;

// Resets and configures the chip (+-250 dps, +-4 g), then checks that the data
// is live and reads ~1 g. Keep the car still. Takes ~0.2 s. The caller has
// checked CHIP_ID. Prints the reason on failure.
bool begin();

// One burst read. Gyro in dps, accel in g, chip axes (same as the TDK part).
void read(float gyroDps[3], float accG[3]);

}  // namespace tokmas

// Raw SPI register access shared by the IMU code (mode 3, bit 7 = read).
namespace imuspi {
void read(uint8_t reg, uint8_t* buf, size_t n);
uint8_t read(uint8_t reg);
void write(uint8_t reg, uint8_t value);
}  // namespace imuspi

#endif  // TOKMAS_IMU_H
