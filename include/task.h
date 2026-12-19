#ifndef TASK_H
#define TASK_H

#include <stdint.h>
#include <stdbool.h>
#include "planner.h"
#include "vehicle.h"

#define MAX_TASK 64       // Defining a limit for consistent result of simulation

typedef enum
{
    TASK_AERIAL_SCAN = 0,
    TASK_GROUND_REACH

} TaskType_t;

typedef enum 
{
    TASK_PENDING = 0,
    TASK_ASSIGNED,
    TASK_COMPLETED

} TaskStatus_t;

typedef struct 
{
    int id;
    TaskType_t type;
    uint32_t required_cap;
    TaskStatus_t status;
    int assigned_vehicle_idx;       // Will be -1 (has not implemented yet)

    Rotation_t waypoints[MAX_WAYPOINTS];
    int wp_count;
    int current_wp;

    Rotation_t target_point;

} Task_t;

typedef struct 
{
    Task_t tasks[MAX_TASK];
    int count;
} TaskQueue_t;

void task_queue_init(TaskQueue_t* q);

int task_queue_add_scan(TaskQueue_t* q, const Rotation_t* wps, int wp_count);

int task_queue_add_ground(TaskQueue_t* q, Rotation_t target);

bool task_queue_all_complete(const TaskQueue_t* q);


#endif /* TASK_H */