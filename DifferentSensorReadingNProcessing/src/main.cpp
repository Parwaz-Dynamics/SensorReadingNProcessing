#include <Wire.h>
#include <math.h>
#include <ms5611.h>

static const uint8_t MS5611_ADDRESS = 0x77;
static ms5611_t sensor;

static bool writeCommand(void *, uint8_t command) {
  Wire.beginTransmission(MS5611_ADDRESS);
  Wire.write(command);
  return Wire.endTransmission() == 0;
}

static bool readBytes(void *, uint8_t *buffer, size_t length) {
  if (Wire.requestFrom(MS5611_ADDRESS, (uint8_t)length) != length) {
    return false;
  }
  for (size_t i = 0; i < length; ++i) {
    int value = Wire.read();
    if (value < 0) {
      return false;
    }
    buffer[i] = (uint8_t)value;
  }
  return true;
}

static void delayMilliseconds(void *, uint32_t milliseconds) {
  delay(milliseconds);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  const ms5611_bus_t bus = {
    nullptr,
    writeCommand,
    readBytes,
    delayMilliseconds
  };

  while (!ms5611_init(&sensor, &bus)) {
    Serial.println("MS5611 init/CRC failed");
    delay(500);
  }
  while (!ms5611_start(&sensor, micros())) {
    Serial.println("MS5611 pressure conversion start failed");
    delay(500);
  }
}

void loop() {
  ms5611_measurement_t measurement;
  const ms5611_status_t status = ms5611_poll(&sensor, micros(), &measurement);

  if (status == MS5611_STATUS_MEASUREMENT) {
    const float pressure = measurement.pressure_pa;
    const float altitude =
        44330.0f * (1.0f - powf(pressure / 101325.0f, 0.190295f));
    Serial.printf("%ld,%.2f\n",
                  (long)measurement.pressure_pa, altitude);
  } else if (status == MS5611_STATUS_IO_ERROR ||
             status == MS5611_STATUS_STOPPED) {
    Serial.println("MS5611 conversion failed; restarting");
    if (!ms5611_start(&sensor, micros())) {
      Serial.println("MS5611 pressure conversion start failed");
    }
  }
}