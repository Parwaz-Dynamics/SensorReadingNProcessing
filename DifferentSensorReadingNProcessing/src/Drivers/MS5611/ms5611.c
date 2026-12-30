#include "ms5611.h"

#include <string.h>

static bool read_word(ms5611_t *sensor, uint8_t command, uint16_t *value)
{
    uint8_t bytes[2];

    if (!sensor->bus.write_command(sensor->bus.context, command) ||
        !sensor->bus.read_bytes(sensor->bus.context, bytes, sizeof(bytes))) {
        return false;
    }

    *value = ((uint16_t)bytes[0] << 8) | bytes[1];
    return true;
}

static bool crc_is_valid(const uint16_t calibration[8])
{
    uint16_t remainder = 0;

    for (int i = 0; i < 16; ++i) {
        uint16_t word = calibration[i >> 1];
        if ((i >> 1) == 7) {
            word &= 0xFF00;
        }

        remainder ^= (i & 1) ? (word & 0xFF) : (word >> 8);
        for (int bit = 0; bit < 8; ++bit) {
            remainder = (remainder & 0x8000)
                ? (uint16_t)((remainder << 1) ^ 0x3000)
                : (uint16_t)(remainder << 1);
        }
    }

    return ((remainder >> 12) & 0x0F) == (calibration[7] & 0x0F);
}

static bool start_conversion(ms5611_t *sensor, uint32_t now_us)
{
    const uint8_t command = sensor->phase == MS5611_PHASE_TEMPERATURE
        ? 0x58
        : 0x48;

    if (!sensor->bus.write_command(sensor->bus.context, command)) {
        sensor->conversion_active = false;
        return false;
    }

    sensor->conversion_started_us = now_us;
    sensor->conversion_active = true;
    return true;
}

static bool read_adc(ms5611_t *sensor, uint32_t *value)
{
    uint8_t bytes[3];

    if (!sensor->bus.write_command(sensor->bus.context, 0x00) ||
        !sensor->bus.read_bytes(sensor->bus.context, bytes, sizeof(bytes))) {
        return false;
    }

    *value = ((uint32_t)bytes[0] << 16) |
             ((uint32_t)bytes[1] << 8) |
             bytes[2];
    return *value != 0;
}

static void compensate(
    const ms5611_t *sensor,
    uint32_t temperature_raw,
    ms5611_measurement_t *measurement)
{
    const int64_t d_t = (int64_t)temperature_raw -
                        ((int64_t)sensor->calibration[5] << 8);
    int64_t temperature = 2000 +
                          ((d_t * sensor->calibration[6]) >> 23);
    int64_t offset = ((int64_t)sensor->calibration[2] << 16) +
                     (((int64_t)sensor->calibration[4] * d_t) >> 7);
    int64_t sensitivity = ((int64_t)sensor->calibration[1] << 15) +
                          (((int64_t)sensor->calibration[3] * d_t) >> 8);

    if (temperature < 2000) {
        const int64_t delta = temperature - 2000;
        int64_t offset_correction = 5 * delta * delta / 2;
        int64_t sensitivity_correction = 5 * delta * delta / 4;

        if (temperature < -1500) {
            const int64_t cold_delta = temperature + 1500;
            offset_correction += 7 * cold_delta * cold_delta;
            sensitivity_correction += 11 * cold_delta * cold_delta / 2;
        }

        offset -= offset_correction;
        sensitivity -= sensitivity_correction;
    }

    measurement->pressure_pa = (int32_t)(
        ((((int64_t)sensor->pressure_raw * sensitivity) >> 21) - offset) >> 15);
    measurement->temperature_centi_c = (int32_t)temperature;
}

bool ms5611_init(ms5611_t *sensor, const ms5611_bus_t *bus)
{
    if (sensor == NULL || bus == NULL ||
        bus->write_command == NULL || bus->read_bytes == NULL ||
        bus->delay_ms == NULL) {
        return false;
    }

    memset(sensor, 0, sizeof(*sensor));
    sensor->bus = *bus;

    if (!sensor->bus.write_command(sensor->bus.context, 0x1E)) {
        return false;
    }
    sensor->bus.delay_ms(sensor->bus.context, 3);

    for (uint8_t index = 0; index < 8; ++index) {
        if (!read_word(sensor, (uint8_t)(0xA0 + 2 * index),
                       &sensor->calibration[index])) {
            return false;
        }
    }

    sensor->initialized = sensor->calibration[1] != 0 &&
                          crc_is_valid(sensor->calibration);
    return sensor->initialized;
}

bool ms5611_start(ms5611_t *sensor, uint32_t now_us)
{
    if (sensor == NULL || !sensor->initialized) {
        return false;
    }

    sensor->phase = MS5611_PHASE_PRESSURE;
    return start_conversion(sensor, now_us);
}

ms5611_status_t ms5611_poll(
    ms5611_t *sensor,
    uint32_t now_us,
    ms5611_measurement_t *measurement)
{
    uint32_t raw;

    if (sensor == NULL || measurement == NULL ||
        !sensor->initialized) {
        return MS5611_STATUS_STOPPED;
    }
    if (!sensor->conversion_active) {
        return MS5611_STATUS_STOPPED;
    }
    if ((uint32_t)(now_us - sensor->conversion_started_us) <
        MS5611_CONVERSION_TIME_US) {
        return MS5611_STATUS_NOT_READY;
    }
    if (!read_adc(sensor, &raw)) {
        if (start_conversion(sensor, now_us)) {
            return MS5611_STATUS_IO_ERROR;
        }
        return MS5611_STATUS_IO_ERROR;
    }

    if (sensor->phase == MS5611_PHASE_PRESSURE) {
        sensor->pressure_raw = raw;
        sensor->phase = MS5611_PHASE_TEMPERATURE;
        return start_conversion(sensor, now_us)
            ? MS5611_STATUS_NOT_READY
            : MS5611_STATUS_IO_ERROR;
    }

    compensate(sensor, raw, measurement);
    sensor->phase = MS5611_PHASE_PRESSURE;
    start_conversion(sensor, now_us);
    return MS5611_STATUS_MEASUREMENT;
}
