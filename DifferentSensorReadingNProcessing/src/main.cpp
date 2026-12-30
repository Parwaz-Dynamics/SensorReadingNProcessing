#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <ms5611.h>
#include <bmm150.h>

static const uint8_t MS5611_ADDRESS = 0x77;
static uint8_t bmm150Address = 0x13;
static ms5611_t sensor;
static bmm150_dev bmm150;
static bmm150_settings bmm150Settings;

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

static int8_t bmm150Read(uint8_t reg, uint8_t *data, uint32_t length,
                         void *context) {
  const uint8_t address = *(uint8_t *)context;
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(address, (uint8_t)length) != length) {
    return -1;
  }

  for (uint32_t i = 0; i < length; ++i) {
    const int value = Wire.read();
    if (value < 0) {
      return -1;
    }
    data[i] = (uint8_t)value;
  }
  return 0;
}

static int8_t bmm150Write(uint8_t reg, const uint8_t *data, uint32_t length,
                          void *context) {
  Wire.beginTransmission(*(uint8_t *)context);
  Wire.write(reg);
  Wire.write(data, length);
  return Wire.endTransmission() == 0 ? 0 : -1;
}

static void delayMicrosecondsCallback(uint32_t microseconds, void *) {
  delayMicroseconds(microseconds);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);

  bmm150.intf = BMM150_I2C_INTF;
  bmm150.intf_ptr = &bmm150Address;
  bmm150.read = bmm150Read;
  bmm150.write = bmm150Write;
  bmm150.delay_us = delayMicrosecondsCallback;

  int8_t bmm150Result = bmm150_init(&bmm150);
  if (bmm150Result != BMM150_OK) {
    while (true) {
      Serial.printf("BMM150 init failed: %d\n", bmm150Result);
      delay(1000);
    }
  }

  bmm150Settings.pwr_mode = BMM150_POWERMODE_NORMAL;
  bmm150Result = bmm150_set_op_mode(&bmm150Settings, &bmm150);
  if (bmm150Result == BMM150_OK) {
    bmm150Settings.preset_mode = BMM150_PRESETMODE_REGULAR;
    bmm150Result = bmm150_set_presetmode(&bmm150Settings, &bmm150);
  }
  if (bmm150Result != BMM150_OK) {
    while (true) {
      Serial.printf("BMM150 configuration failed: %d\n", bmm150Result);
      delay(1000);
    }
  }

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
  static uint32_t lastBmm150Read = 0;
  const uint32_t now = millis();
  if ((uint32_t)(now - lastBmm150Read) >= 100) {
    lastBmm150Read = now;
    bmm150_mag_data magneticField;
    const int8_t result = bmm150_read_mag_data(&magneticField, &bmm150);
    if (result == BMM150_OK) {
      Serial.printf("MAG,%.2f,%.2f,%.2f\n",
                    (float)magneticField.x,
                    (float)magneticField.y,
                    (float)magneticField.z);
    } else {
      Serial.printf("BMM150 read failed: %d\n", result);
    }
  }

  ms5611_measurement_t measurement;
  const ms5611_status_t status = ms5611_poll(&sensor, micros(), &measurement);

  if (status == MS5611_STATUS_MEASUREMENT) {
    const float pressure = measurement.pressure_pa;
    const float altitude =
        44330.0f * (1.0f - powf(pressure / 101325.0f, 0.190295f));
    Serial.printf("BAR,%ld,%.2f\n",
                  (long)measurement.pressure_pa, altitude);
  } else if (status == MS5611_STATUS_IO_ERROR ||
             status == MS5611_STATUS_STOPPED) {
    Serial.println("MS5611 conversion failed; restarting");
    if (!ms5611_start(&sensor, micros())) {
      Serial.println("MS5611 pressure conversion start failed");
    }
  }
}