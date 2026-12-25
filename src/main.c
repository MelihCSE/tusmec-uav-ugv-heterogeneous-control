#include <unistd.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdio.h>
#include "logger.h"

#include "coordinator.h"
#include "vehicle.h"
#include "net_tcp.h"
#include "config.h"

int main(int argc, char *argv[]) {
    // 1. Load mission configuration from JSON
    const char *cfg_path = (argc > 1) ? argv[1] : "config/mission.json";
    MissionConfig_t cfg;
    if (config_load(cfg_path, &cfg) < 0 || cfg.vehicle_count <= 0) {
        fprintf(stderr, "Error: Failed to load mission config (%s).\n", cfg_path);
        return EXIT_FAILURE;
    }

    if (logger_init("simulation/logs/telemetry.csv", "simulation/logs/events.csv") == 0) {
        printf("[LOGGER] CSV logging active -> simulation/logs/{telemetry,events}.csv\n");
    }

    // 2. Initialize coordinator and create all vehicles dynamically
    Coordinator_t coord;
    coordinator_init(&coord, &cfg);

    Vehicle_t vehicles[MAX_VEHICLES];
    for (int i = 0; i < cfg.vehicle_count; i++) {
        VehicleConfig_t *vc = &cfg.vehicles[i];
        vehicles[i] = vehicle_create(vc->type, vc->id, vc->ip, vc->port, vc->capabilities);
        if (vehicles[i].sock_fd < 0) {
            fprintf(stderr, "Error: Failed TCP connection for %s (%s:%u).\n",
                    vehicles[i].name, vehicles[i].ip, vehicles[i].port);
            for (int j = 0; j < i; j++) {
                vehicle_destroy(&vehicles[j]);
            }
            return EXIT_FAILURE;
        }

        if (coordinator_add_vehicle(&coord, &vehicles[i]) < 0) {
            fprintf(stderr, "Error: Failed adding vehicle %s.\n", vehicles[i].name);
            for (int j = 0; j <= i; j++) {
                vehicle_destroy(&vehicles[j]);
            }
            return EXIT_FAILURE;
        }
        printf("Connected: %s (%s:%u)\n", vehicles[i].name, vehicles[i].ip, vehicles[i].port);
    }

    // 3. Main mission cycle (10 Hz)
    while (true) {
        int res = coordinator_step(&coord);
        if (res == 1) {
            printf("Mission completed successfully!\n");
            break;
        } else if (res < 0) {
            fprintf(stderr, "Error: Mission aborted due to an error.\n");
            break;
        }
        usleep(100000);
    }

    // 4. Clean up all vehicles and close CSV logs
    for (int i = 0; i < cfg.vehicle_count; i++) {
        vehicle_destroy(&vehicles[i]);
    }
    logger_close();

    return 0;
}