#ifndef COORDINATOR_H
#define COORDINATOR_H

#include <stdbool.h>
#include "vehicle.h"
#include "config.h"
#include "task.h"

typedef enum {
    STATE_INIT = 0,
    STATE_PREPARE,
    STATE_RUNNING,
    STATE_MISSION_COMPLETE
} Mission_Status;

typedef struct {
    Vehicle_t *vehicles[MAX_VEHICLES];
    int vehicle_count;

    MissionConfig_t config;
    bool target_discovered[MAX_TARGETS];
    TaskQueue_t queue;

    Mission_Status status;
} Coordinator_t;

void coordinator_init(Coordinator_t *coord, const MissionConfig_t *cfg);
int  coordinator_add_vehicle(Coordinator_t *coord, Vehicle_t *vehicle);
int  coordinator_step(Coordinator_t *coord);

#endif /* COORDINATOR_H */
