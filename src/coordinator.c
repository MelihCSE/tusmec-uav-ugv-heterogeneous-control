#include "coordinator.h"
#include "mavlink_helper.h"
#include "assigner.h"
#include <float.h>
#include <stdio.h>
#include <string.h>

void coordinator_init(Coordinator_t *coord, const MissionConfig_t *cfg) {
    if (coord == NULL) return;
    memset(coord, 0, sizeof(Coordinator_t));
    if (cfg != NULL) {
        coord->config = *cfg;
    }
    task_queue_init(&coord->queue);
    coord->status = STATE_INIT;
}

int coordinator_add_vehicle(Coordinator_t *coord, Vehicle_t *vehicle) {
    if (coord == NULL || vehicle == NULL || coord->vehicle_count >= MAX_VEHICLES) {
        return -1;
    }
    coord->vehicles[coord->vehicle_count++] = vehicle;
    return 0;
}

static void assign_for_capability(Coordinator_t* coord, uint32_t cap){
    int veh_idx[ASSIGNER_MAX_N];
    int task_idx[ASSIGNER_MAX_N];
    int n_veh = 0, n_task = 0;

    // Claim free vehicles that have this capability
    for(int i=0; i<coord->vehicle_count && n_veh < ASSIGNER_MAX_N; i++){
        Vehicle_t* v = coord->vehicles[i];
        if(v->is_connected && v->role_state == VEH_STATE_IDLE && (v->capabilities & cap) == cap){
            veh_idx[n_veh++] = i;
        }
    }

    // Claim tasks that have this capability
    for(int i=0; i<coord->queue.count && n_task < ASSIGNER_MAX_N; i++){
        Task_t* t = &coord->queue.tasks[i];
        if(t->status == TASK_PENDING && t->required_cap == cap){
            task_idx[n_task++] = i;
        }
    }

    if(n_veh == 0 || n_task == 0) return;

    // Build the Cost Matrix
    double cost[ASSIGNER_MAX_N][ASSIGNER_MAX_N];
    for(int r=0; r<n_veh; r++){
        Vehicle_t* v = coord->vehicles[veh_idx[r]];
        Rotation_t v_pos = {v->telemetry.latitude, v->telemetry.longitude, v->telemetry.altitude};

        for(int c=0; c<n_task; c++){
            Task_t* t = &coord->queue.tasks[task_idx[c]];
            Rotation_t ref = (t->type == TASK_AERIAL_SCAN) ? t->waypoints[t->current_wp] : t->target_point;
            cost[r][c] = gps_distance(v_pos, ref);      // Fill cost matrix wia gps_distance function
        }
    }

    // Find the global optimum matches with Hungarian-Algorithm
    int assignment[ASSIGNER_MAX_N];
    double total_cost = hungarian_solve(n_veh, n_task, cost, assignment);

    // Apply the optimum matches
    for(int r=0; r<n_veh; r++){
        int c = assignment[r];
        if (c<0) continue;

        Vehicle_t* v = coord->vehicles[veh_idx[r]];
        Task_t* t = &coord->queue.tasks[task_idx[c]];

        t->status = TASK_ASSIGNED;
        t->assigned_vehicle_idx = veh_idx[r];
        v->role_state = VEH_STATE_BUSY;
        v->has_target = false;
        printf("[COORD_HUNGARIAN] Task %d -> %s (cost: %.1fm | total optimal: %.1f m)\n", t->id, v->name, cost[r][c], total_cost);
    }
}


// Helper: Call capability function to implement every vehicles task with Hungarian-Algorithm
static void assign_pending_tasks(Coordinator_t *coord) {
    assign_for_capability(coord, CAP_AERIAL_SCAN);
    assign_for_capability(coord, CAP_GROUND_REACH);
}


int coordinator_step(Coordinator_t *coord) {
    if (coord == NULL || coord->vehicle_count <= 0) {
        return -1;
    }

    // 1. Send 1 Hz GCS heartbeat to all connected vehicles
    static uint64_t last_gcs_hb_ms = 0;
    uint64_t now_ms = get_time_ms();
    if (now_ms - last_gcs_hb_ms >= 1000) {
        for (int i = 0; i < coord->vehicle_count; i++) {
            if (coord->vehicles[i]->is_connected) {
                mavlink_send_gcs_heartbeat(coord->vehicles[i]->sock_fd);
            }
        }
        last_gcs_hb_ms = now_ms;
    }

    // 2. Update telemetry of all vehicles via polymorphic VTable
    for (int i = 0; i < coord->vehicle_count; i++) {
        Vehicle_t *v = coord->vehicles[i];
        if (v->VTable.update_telemetry != NULL) {
            v->VTable.update_telemetry(v);
        }
    }

    switch (coord->status) {
        case STATE_INIT: {
            // Wait for 3D GPS lock on all vehicles
            int scanner_idx = -1;
            int num_scanners = 0;
            for (int i = 0; i < coord->vehicle_count; i++) {
                Vehicle_t *v = coord->vehicles[i];
                if (!v->telemetry.gps_flag) {
                    return 0;
                }
                if (v->capabilities & CAP_AERIAL_SCAN) {
                    if(scanner_idx < 0) scanner_idx = i;    // Fırst UAV is are scan reference
                    num_scanners++;                         // Total scanner UAV number
                }
            }

            if (scanner_idx < 0) {
                fprintf(stderr, "[COORD] No vehicle with CAP_AERIAL_SCAN found!\n");
                return -1;
            }

            // Generate Boustrophedon scan route centered on first aerial scanner
            Vehicle_t *scanner = coord->vehicles[scanner_idx];
            Rotation_t center = {
                scanner->telemetry.latitude,
                scanner->telemetry.longitude,
                coord->config.scan_area.altitude_m
            };

            // Generate sub-zones for aerial scan task (to avoid collision while drone scans)
            int total_wps = 0;
            for(int k=0; k<num_scanners; k++){
                Rotation_t wps[MAX_WAYPOINTS];
                int wp_count = boustrophedon_partition(center, coord->config.scan_area.width_m, 
                    coord->config.scan_area.height_m, 
                    coord->config.scan_area.step_m, 
                    k, num_scanners, 5.0, wps, MAX_WAYPOINTS);
                

                if (wp_count <= 0) {
                    fprintf(stderr, "[COORD] Failed to generate scan waypoints for zone %d!\n", k);
                    return -1;
                }
                
                // Add queue for scan task process
                task_queue_add_scan(&coord->queue, wps, wp_count);
                total_wps += wp_count;
            }

            // If we wanted random target in JSON file 
            if(coord->config.random_target_count > 0){
                int remaining_slots = MAX_TARGETS - coord->config.target_count;
                int added = generate_random_targets(center, 
                    coord->config.scan_area.width_m, 
                    coord->config.scan_area.height_m, 
                    coord->config.random_target_count,
                    0, 
                    &coord->config.targets[coord->config.target_count], 
                    remaining_slots);

                coord->config.target_count += added;
                printf("[COORD] Generated %d random targets (total: %d).\n", added, coord->config.random_target_count); 
            }

            printf("[COORD] All %d vehicles GPS locked. %d scan zones (%d total points) queued.\n",
                   coord->vehicle_count, num_scanners, total_wps);

            coord->status = STATE_PREPARE;
            break;
        }

        case STATE_PREPARE: {
            bool all_ready = true;
            double base_alt = coord->config.scan_area.altitude_m;
            int aerial_idx = 0;

            for (int i = 0; i < coord->vehicle_count; i++) {
                Vehicle_t *v = coord->vehicles[i];
                bool is_aerial = (v->capabilities & CAP_AERIAL_SCAN) != 0;
                double alt = is_aerial ? (base_alt + aerial_idx * 5.0) : 0.0;
                if(is_aerial) aerial_idx++;

                int ready = v->VTable.prepare(v, alt);
                if (ready < 0) {
                    fprintf(stderr, "[COORD] Vehicle preparation failed: %s\n", v->name);
                    return -1;
                }
                if (ready == 0) {
                    all_ready = false;
                } else if (is_aerial && v->telemetry.altitude < (alt - 1.0)) {
                    all_ready = false;
                }
            }

            if (all_ready) {
                printf("[COORD] All %d vehicles ready. Mission execution begins!\n",
                       coord->vehicle_count);
                coord->status = STATE_RUNNING;
            }
            break;
        }

        case STATE_RUNNING: {
            // Assign any pending tasks to available capable vehicles
            assign_pending_tasks(coord);

            double wp_tol = coord->config.scan_area.waypoint_tolerance_m;
            double det_rad = coord->config.scan_area.detection_radius_m;

            // Step all active tasks
            for (int i = 0; i < coord->queue.count; i++) {
                Task_t *t = &coord->queue.tasks[i];
                if (t->status != TASK_ASSIGNED || t->assigned_vehicle_idx < 0) continue;

                Vehicle_t *v = coord->vehicles[t->assigned_vehicle_idx];
                Rotation_t v_pos = {v->telemetry.latitude, v->telemetry.longitude, v->telemetry.altitude};

                if (t->type == TASK_AERIAL_SCAN) {
                    if (t->current_wp < t->wp_count) {
                        Rotation_t wp = t->waypoints[t->current_wp];
                        v->VTable.guidance(v, wp.longitude, wp.latitude, wp.altitude);

                        if (gps_distance(v_pos, wp) < wp_tol) {
                            printf("[COORD] %s completed scan point %d/%d (Task #%d)\n",
                                   v->name, t->current_wp + 1, t->wp_count, t->id);
                            t->current_wp++;
                        }
                    }

                    // Check virtual target detection from config targets
                    for (int k = 0; k < coord->config.target_count; k++) {
                        if (coord->target_discovered[k]) continue;
                        if (gps_distance(v_pos, coord->config.targets[k]) < det_rad) {
                            coord->target_discovered[k] = true;
                            int tid = task_queue_add_ground(&coord->queue, coord->config.targets[k]);
                            printf("[COORD] TARGET #%d DETECTED by %s (%.6f, %.6f) -> Ground Task #%d queued!\n",
                                   k, v->name,
                                   coord->config.targets[k].latitude,
                                   coord->config.targets[k].longitude, tid);
                        }
                    }

                    if (t->current_wp >= t->wp_count) {
                        t->status = TASK_COMPLETED;
                        v->role_state = VEH_STATE_IDLE;
                        v->has_target = false;
                        printf("[COORD] Aerial Scan Task #%d COMPLETED by %s.\n", t->id, v->name);
                    }
                } else if (t->type == TASK_GROUND_REACH) {
                    v->VTable.guidance(v, t->target_point.longitude, t->target_point.latitude, 0.0);

                    double dist = gps_distance(v_pos, t->target_point);
                    if (dist < wp_tol) {
                        t->status = TASK_COMPLETED;
                        v->role_state = VEH_STATE_IDLE;
                        v->has_target = false;
                        printf("[COORD] Ground Task #%d COMPLETED by %s (dist: %.2f m).\n",
                               t->id, v->name, dist);
                    }
                }
            }

            // Mission finishes ONLY when ALL scan tasks and ALL discovered ground tasks are done
            if (task_queue_all_complete(&coord->queue)) {
                printf("[COORD] All %d tasks completed! Finishing mission...\n", coord->queue.count);
                coord->status = STATE_MISSION_COMPLETE;
            }
            break;
        }

        case STATE_MISSION_COMPLETE: {
            for (int i = 0; i < coord->vehicle_count; i++) {
                Vehicle_t *v = coord->vehicles[i];
                if (v->capabilities & CAP_AERIAL_SCAN) {
                    v->VTable.landing(v);
                } else {
                    v->VTable.hold_vehicle(v);
                }
            }
            return 1;
        }
    }

    return 0;
}
