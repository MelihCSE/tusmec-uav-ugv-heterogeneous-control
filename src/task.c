#include "task.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>



void task_queue_init(TaskQueue_t* q){
    if(q == NULL) return;
    // Clear all the variables with memset
    memset(q, 0, sizeof(TaskQueue_t));
}


int task_queue_add_scan(TaskQueue_t* q, const Rotation_t* wps, int wp_count){
    if(q == NULL || wps == NULL || wp_count <= 0 || q->count >= MAX_TASK) return -1;

    // Creating a task and filling it for air scan process
    Task_t* t = &q->tasks[q->count];

    t->id = q->count;
    t->type = TASK_AERIAL_SCAN;
    t->required_cap = CAP_AERIAL_SCAN;
    t->status = TASK_PENDING;
    t->assigned_vehicle_idx = -1;

    if(wp_count > MAX_WAYPOINTS){
        wp_count = MAX_WAYPOINTS;
    }
    memcpy(t->waypoints, wps, (size_t)wp_count * sizeof(Rotation_t));
    t->wp_count = wp_count;
    t->current_wp = 0;
    q->count++;
    
    return t->id;
}


int task_queue_add_ground(TaskQueue_t* q, Rotation_t target){
    if(q == NULL || q->count >= MAX_TASK) return -1;

    // Creating a task and filling it for gound reach process
    Task_t* t = &q->tasks[q->count];

    t->id = q->count;
    t->type = TASK_GROUND_REACH;
    t->required_cap = CAP_GROUND_REACH;
    t->status = TASK_PENDING;
    t->assigned_vehicle_idx = -1;
    t->target_point = target;
    q->count++;
    
    return t->id;
}


bool task_queue_all_complete(const TaskQueue_t* q){
    if(q == NULL || q->count == 0) return false;

    for(int i=0; i<q->count; i++){
        // Check if any task whether it has not been completed
        if(q->tasks[i].status != TASK_COMPLETED) return false;
    }

    // If not return true for accomplish
    return true;
}
