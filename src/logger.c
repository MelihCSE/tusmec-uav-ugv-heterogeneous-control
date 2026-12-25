#include "logger.h"
#include <stdio.h>
#include <sys/stat.h>

static FILE* g_telem_fp = NULL;
static FILE* g_event_fp = NULL;

int logger_init(const char *telemetry_path, const char *events_path) {
    mkdir("simulation", 0755);
    mkdir("simulation/logs", 0755);

    g_telem_fp = fopen(telemetry_path, "w");
    g_event_fp = fopen(events_path, "w");
    if (g_telem_fp == NULL || g_event_fp == NULL) {
        logger_close();
        return -1;
    }

    fprintf(g_telem_fp, "timestamp_ms,vehicle,type,lat,lon,alt_m,armed,battery_pct,gps_fix,sats,role_state\n");
    fprintf(g_event_fp, "timestamp_ms,event_type,vehicle,detail\n");
    fflush(g_telem_fp);
    fflush(g_event_fp);
    return 0;
}

void logger_log_telemetry(uint64_t ts_ms, const Vehicle_t *v) {
    if (g_telem_fp == NULL || v == NULL) return;
    fprintf(g_telem_fp, "%llu,%s,%s,%.7f,%.7f,%.2f,%d,%d,%u,%u,%d\n",
            (unsigned long long)ts_ms,
            v->name,
            (v->type == VEHICLE_TYPE_UAV) ? "UAV" : "UGV",
            v->telemetry.latitude,
            v->telemetry.longitude,
            v->telemetry.altitude,
            v->telemetry.isArmed ? 1 : 0,
            (int)v->telemetry.battery_remaining,
            v->telemetry.gps_fix_type,
            v->telemetry.satellites_visible,
            (int)v->role_state);
    fflush(g_telem_fp);
}

void logger_log_event(uint64_t ts_ms, const char *event_type,
                      const char *vehicle_name, const char *detail) {
    if (g_event_fp == NULL) return;
    fprintf(g_event_fp, "%llu,%s,%s,\"%s\"\n",
            (unsigned long long)ts_ms,
            event_type ? event_type : "INFO",
            vehicle_name ? vehicle_name : "SYSTEM",
            detail ? detail : "");
    fflush(g_event_fp);
}

void logger_close(void) {
    if (g_telem_fp != NULL) { fclose(g_telem_fp); g_telem_fp = NULL; }
    if (g_event_fp != NULL) { fclose(g_event_fp); g_event_fp = NULL; }
}