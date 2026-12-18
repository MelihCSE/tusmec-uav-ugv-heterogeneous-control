#include "vehicle.h"
#include "net_tcp.h"
#include <stdlib.h>

Vehicle_t vehicle_create(VehicleType_t type, uint8_t id, const char *ip, uint16_t port, uint32_t capabilities) {
    if (type == VEHICLE_TYPE_UAV) {
        return UAV_create(id, ip, port, capabilities);
    }
    return UGV_create(id, ip, port, capabilities);
}

void vehicle_destroy(Vehicle_t *vehicle) {
    if (vehicle == NULL) return;
    if (vehicle->sock_fd >= 0) {
        tcp_close(vehicle->sock_fd);
        vehicle->sock_fd = -1;
    }
    if (vehicle->parser != NULL) {
        free(vehicle->parser);
        vehicle->parser = NULL;
    }
    vehicle->is_connected = false;
}