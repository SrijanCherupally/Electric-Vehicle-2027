#include "sensors/tokmas_imu.h"

#include <SPI.h>
#include <math.h>
#include <string.h>

#include "hardware.h"

namespace imuspi {

constexpr uint32_t CLOCK_HZ = 4000000;  // TOKMAS max 10 MHz, TDK max 24 MHz

void read(uint8_t reg, uint8_t* buf, size_t n) {
  SPI.beginTransaction(SPISettings(CLOCK_HZ, MSBFIRST, SPI_MODE3));
  digitalWrite(PIN_IMU_CS, LOW);
  SPI.transfer(reg | 0x80);
  for (size_t i = 0; i < n; ++i) buf[i] = SPI.transfer(0x00);
  digitalWrite(PIN_IMU_CS, HIGH);
  SPI.endTransaction();
}

uint8_t read(uint8_t reg) {
  uint8_t v = 0;
  read(reg, &v, 1);
  return v;
}

void write(uint8_t reg, uint8_t value) {
  SPI.beginTransaction(SPISettings(CLOCK_HZ, MSBFIRST, SPI_MODE3));
  digitalWrite(PIN_IMU_CS, LOW);
  SPI.transfer(reg & 0x7F);
  SPI.transfer(value);
  digitalWrite(PIN_IMU_CS, HIGH);
  SPI.endTransaction();
}

}  // namespace imuspi

namespace tokmas {

namespace {

constexpr uint8_t REG_DATA = 0x00;        // acc XYZ then gyro XYZ, low byte first
constexpr uint8_t REG_SOFT_RESET = 0x00;  // write 0x73
constexpr uint8_t REG_AGC_CONFIG1 = 0x2B;
constexpr uint8_t REG_PAGE = 0x7F;           // bit 0 selects addresses 0x80-0xFF
constexpr uint8_t REG_ADC_CONFIG = 0x51;     // 0xD1 = page 1, 0x51

constexpr float GYRO_LSB_PER_DPS = 131.0f;  // +-250 dps
constexpr float ACC_LSB_PER_G = 8192.0f;    // +-4 g

struct RegValue {
  uint8_t reg, value;
};
// Data rate 1760 Hz (CONTROL_HZ is 1000), low-pass at 0.06 * ODR = 106 Hz.
constexpr RegValue CONFIG[] = {
    {0x20, 0x01},  // accel digital filter on
    {0x21, 0x18},  // accel +-4 g, 1760 Hz
    {0x22, 0x0B},  // accel low-pass
    {0x23, 0x01},  // gyro digital filter on
    {0x24, 0x38},  // gyro +-250 dps, 1760 Hz
    {0x25, 0x0B},  // gyro low-pass
};

void readRaw(int16_t raw[6]) {
  uint8_t b[12];
  imuspi::read(REG_DATA, b, sizeof(b));
  for (int i = 0; i < 6; ++i) raw[i] = (int16_t)((uint16_t)b[2 * i + 1] << 8 | b[2 * i]);
}

}  // namespace

bool begin() {
  // Datasheet figure 5: initialization sequence.
  imuspi::write(REG_PAGE, 0);
  imuspi::write(REG_AGC_CONFIG1, 0x01);
  imuspi::write(REG_SOFT_RESET, 0x73);
  delay(100);
  imuspi::write(REG_PAGE, 1);
  imuspi::write(REG_ADC_CONFIG, 0x6B);
  imuspi::write(REG_ADC_CONFIG, 0x68);
  imuspi::write(REG_PAGE, 0);

  for (const RegValue& c : CONFIG) {
    imuspi::write(c.reg, c.value);
    const uint8_t got = imuspi::read(c.reg);
    if (got != c.value) {
      Serial.printf("IMU: register 0x%02X wrote 0x%02X, read 0x%02X\n", c.reg, c.value, got);
      return false;
    }
  }
  delay(100);  // let the gyro and filters settle

  // The gyro must be live (its noise changes the readings) and gravity ~1 g.
  int16_t first[6], raw[6];
  readRaw(first);
  bool gyroLive[3] = {false, false, false};
  float acc[3] = {0.0f, 0.0f, 0.0f};
  constexpr int N = 50;
  for (int i = 0; i < N; ++i) {
    delay(1);
    readRaw(raw);
    for (int k = 0; k < 3; ++k) {
      acc[k] += raw[k] / (ACC_LSB_PER_G * N);
      if (raw[3 + k] != first[3 + k]) gyroLive[k] = true;
    }
  }
  const float g = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  const bool live = gyroLive[0] && gyroLive[1] && gyroLive[2];
  Serial.printf("IMU: |a| = %.2f g at rest, gyro %s\n", g, live ? "live" : "NOT CHANGING");
  return live && g > 0.7f && g < 1.3f;
}

void read(float gyroDps[3], float accG[3]) {
  int16_t raw[6];
  readRaw(raw);
  for (int k = 0; k < 3; ++k) {
    accG[k] = raw[k] / ACC_LSB_PER_G;
    gyroDps[k] = raw[3 + k] / GYRO_LSB_PER_DPS;
  }
}

}  // namespace tokmas
