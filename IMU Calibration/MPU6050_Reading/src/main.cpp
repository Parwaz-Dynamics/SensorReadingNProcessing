#include <Arduino.h>
// Teensy 4.0 + MPU6050: 200 Hz, gyro +/-500 deg/s, accel +/-8 g
// Wiring: VCC->3.3V, GND->GND, SDA->18, SCL->19
#include <Wire.h>

const uint8_t ADDR = 0x68;               // 0x69 if AD0 is high
void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADDR, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  Wire.begin();
  Wire.setClock(400000);

  writeReg(0x6B, 0x80);  // device reset
  delay(100);
  writeReg(0x6B, 0x01);  // wake, clock = gyro X PLL
  delay(100);

  uint8_t id = 0;
  if (!readRegs(0x75, &id, 1) || id != 0x68) {
    while (true) {
      Serial.printf("MPU6050 not found, WHO_AM_I=0x%02X\n", id);
      delay(1000);
    }
  }

  writeReg(0x1A, 0x03);  // DLPF ~42 Hz, internal rate 1 kHz
  writeReg(0x19, 0x04);  // 1 kHz / (1 + 4) = 200 Hz
  writeReg(0x1B, 0x08);  // gyro +/-500 deg/s
  writeReg(0x1C, 0x10);  // accel +/-8 g
  writeReg(0x38, 0x01);  // enable data-ready flag

  Serial.println("t_us,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw,temp_c");
}

void loop() {
  uint8_t status;
  if (!readRegs(0x3A, &status, 1) || !(status & 0x01)) return;
  uint32_t t = micros();

  uint8_t b[14];
  if (!readRegs(0x3B, b, 14)) return;

  auto s16 = [&](uint8_t i) -> int16_t {
    return (int16_t)((uint16_t(b[i]) << 8) | b[i + 1]);
  };

  Serial.printf("%lu,%d,%d,%d,%d,%d,%d,%.2f\n", (unsigned long)t,
                s16(0), s16(2), s16(4),
                s16(8), s16(10), s16(12), s16(6) / 340.0f + 36.53f);
}