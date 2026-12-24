# MS5611 C library

The driver is hardware-independent C. Supply callbacks for sending a sensor
command, reading bytes, and delaying during reset:

1. Fill an `ms5611_bus_t` with the callbacks.
2. Call `ms5611_init()` to reset the sensor, read its PROM, and verify its CRC.
3. Call `ms5611_start()` to begin the pressure/temperature conversion cycle.
4. Poll `ms5611_poll()` with the current microsecond counter. It returns
   `MS5611_STATUS_MEASUREMENT` with pressure in Pa and temperature in
   centi-degrees Celsius when a full sample is ready.

The caller supplies the bus implementation, so this library can be used with
Arduino `Wire` or another I2C driver without depending on either.
