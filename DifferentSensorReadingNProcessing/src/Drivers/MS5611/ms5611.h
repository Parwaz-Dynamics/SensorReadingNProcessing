#ifndef MS5611_H
#define MS5611_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MS5611_CONVERSION_TIME_US 9100U

typedef struct {
    void *context;
    bool (*write_command)(void *context, uint8_t command);
    bool (*read_bytes)(void *context, uint8_t *buffer, size_t length);
    void (*delay_ms)(void *context, uint32_t milliseconds);
} ms5611_bus_t;

typedef struct {
    int32_t pressure_pa;
    int32_t temperature_centi_c;
} ms5611_measurement_t;

typedef enum {
    MS5611_STATUS_NOT_READY,
    MS5611_STATUS_MEASUREMENT,
    MS5611_STATUS_IO_ERROR,
    MS5611_STATUS_STOPPED
} ms5611_status_t;

typedef enum {
    MS5611_PHASE_PRESSURE,
    MS5611_PHASE_TEMPERATURE
} ms5611_phase_t;

typedef struct {
    ms5611_bus_t bus;
    uint16_t calibration[8];
    uint32_t pressure_raw;
    uint32_t conversion_started_us;
    ms5611_phase_t phase;
    bool initialized;
    bool conversion_active;
} ms5611_t;

bool ms5611_init(ms5611_t *sensor, const ms5611_bus_t *bus);
bool ms5611_start(ms5611_t *sensor, uint32_t now_us);
ms5611_status_t ms5611_poll(
    ms5611_t *sensor,
    uint32_t now_us,
    ms5611_measurement_t *measurement);

#ifdef __cplusplus
}
#endif

#endif
