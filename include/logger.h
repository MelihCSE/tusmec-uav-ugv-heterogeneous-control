#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>
#include "vehicle.h"

int  logger_init(const char *telemetry_path, const char *events_path);
void logger_log_telemetry(uint64_t ts_ms, const Vehicle_t *v);
void logger_log_event(uint64_t ts_ms, const char *event_type,
                      const char *vehicle_name, const char *detail);
void logger_close(void);

#endif /* LOGGER_H */