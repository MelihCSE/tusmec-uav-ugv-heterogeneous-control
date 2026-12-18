#ifndef CONFIG_H
#define CONFIG_H

#include "cJSON.h"
#include <stdint.h>
#include "vehicle.h"
#include "planner.h"
#include "coordinator.h"

#define MAX_TARGETS 32

typedef struct 
{
    VehicleType_t type;
    uint8_t id;
    uint16_t port;
    uint32_t capabilities;
    char ip[VEHICLE_IP_LENGTH];

} VehicleConfig_t;

typedef struct {
    double width_m;
    double height_m;
    double step_m;
    double altitude_m;
    double detection_radius_m;
    double waypoint_tolerance_m;

} ScanAreaConfig_t;

typedef struct {
    VehicleConfig_t vehicles[MAX_VEHICLES];
    int vehicle_count;

    ScanAreaConfig_t scan_area;

    Rotation_t targets[MAX_TARGETS];
    int target_count;
    int random_target_count;
} MissionConfig_t;

int config_load(const char* filepath, MissionConfig_t* cfg);


#endif /* CONFIG_H */