#include "vehicle.h"
#include "net_tcp.h"
#include "mavlink_helper.h"

#include <stdlib.h>

// ArduCopter Flight Mode Constants
#define COPTER_MODE_GUIDED 4
#define COPTER_MODE_LOITER 5
#define COPTER_MODE_LAND   9
#define COPTER_MODE_RTL    6


// VTable->update_telemetry
static void uav_update_telemetry(Vehicle_t* self){
    if(self == NULL || self->parser == NULL) return;
    mavlink_poll_telemetry(self, (MavlinkParser_t*)self->parser);
}

// VTable->take_off
static int uav_prepare(Vehicle_t* self, double target_alt){
    if(self == NULL) return -1;
    if(self->prep_state == PREP_DONE) return 1;
    if(self->prep_state == PREP_FAILED) return -1;

    if(self->prep_state == PREP_IDLE){
        self->prep_state = PREP_SET_MODE;
        self->cmd.state = CMD_STATE_IDLE;
        self->cmd.retry_count = 0;
    }

    mavlink_check_cmd_timeout(self, 2000);      // Timeout control

    // Rejection Control
    if(self->cmd.state == CMD_STATE_REJECTED || self->cmd.state == CMD_STATE_TIMEOUT){
        if(self->cmd.retry_count < 3){
            self->cmd.retry_count++;
            self->cmd.state = CMD_STATE_IDLE;
        } else {
            self->prep_state = PREP_FAILED;
            return -1;
        }
    }

    // Acception Control
    if(self->cmd.state == CMD_STATE_ACCEPTED){
        self->cmd.state = CMD_STATE_IDLE;
        self->cmd.retry_count = 0;
        if(self->prep_state == PREP_SET_MODE) self->prep_state = PREP_ARM;
        else if(self->prep_state == PREP_ARM) self->prep_state = PREP_TAKEOFF;
        else if(self->prep_state == PREP_TAKEOFF){
            self->prep_state = PREP_DONE;
            return 1;
        }
    }

    // Send Next Command
    if(self->cmd.state == CMD_STATE_IDLE){
        if(self->prep_state == PREP_SET_MODE){
            if(mavlink_send_set_mode(self->sock_fd, self->mavlink_id, COPTER_MODE_GUIDED) == 0){
                mavlink_track_command(self, MAV_CMD_DO_SET_MODE);
            }
        }
        else if(self->prep_state == PREP_ARM){
            if(mavlink_send_arm(self->sock_fd, self->mavlink_id, true) == 0){
                mavlink_track_command(self, MAV_CMD_COMPONENT_ARM_DISARM);
            }
        }
        else if(self->prep_state == PREP_TAKEOFF){
            if(mavlink_send_takeoff(self->sock_fd, self->mavlink_id, target_alt) == 0){
                mavlink_track_command(self, MAV_CMD_NAV_TAKEOFF);
            }
        }
    }

    return 0;   // Preparations keep going
}

// VTable->landing
static int uav_landing(Vehicle_t* self){
    if(self == NULL) return -1;

    return mavlink_send_set_mode(self->sock_fd, self->mavlink_id, COPTER_MODE_LAND);
}

// VTable->guidance
static void uav_guidance(Vehicle_t* self, double lon, double lat, double alt){
    if(self == NULL) return;

    if(self->has_target && 
        self->target_lat == lat &&
        self->target_alt == alt && 
        self->target_lon == lon){
            return;     // Same target, stop the repetition
    }

    if(mavlink_send_guided_target(self->sock_fd, self->mavlink_id, lat, lon, alt) == 0){
        self->has_target = true;
        self->target_alt = alt;
        self->target_lat = lat;
        self->target_lon = lon;
    }
}

// VTable->hold_vehicle
static void uav_hold_vehicle(Vehicle_t* self){
    if(self == NULL) return;

    mavlink_send_set_mode(self->sock_fd, self->mavlink_id, COPTER_MODE_LOITER);
}

static int uav_rtl(Vehicle_t* self){
    if(self == NULL) return -1;
    
    return mavlink_send_set_mode(self->sock_fd, self->mavlink_id, COPTER_MODE_RTL);
}

Vehicle_t UAV_create(uint8_t id, const char *ip, uint16_t port, uint32_t capabilities){
    Vehicle_t uav;
    memset(&uav, 0, sizeof(Vehicle_t));

    snprintf(uav.name, VEHICLE_NAME_LENGTH, "UAV_%u", id);
    snprintf(uav.ip, VEHICLE_IP_LENGTH, "%s", (ip != NULL) ? ip : "127.0.0.1");

    uav.type = VEHICLE_TYPE_UAV;
    uav.capabilities = (capabilities != CAP_NONE) ? capabilities : CAP_AERIAL_SCAN;
    uav.role_state = VEH_STATE_IDLE;
    uav.mavlink_id = id;
    uav.port = port;
    uav.parser = calloc(1, sizeof(MavlinkParser_t));
    uav.telemetry.battery_remaining = 100;
    uav.telemetry.last_heartbeat_ms = get_time_ms();
    
    uav.sock_fd = tcp_connect(uav.ip, port);
    if (uav.sock_fd >= 0) {
        mavlink_request_data_stream(uav.sock_fd, uav.mavlink_id, 10);   // Request 10hz temeletry flow
        uav.is_connected = true;
    }

    // Connect VTable polymorfic functions to UAV 
    uav.VTable.update_telemetry = uav_update_telemetry;
    uav.VTable.prepare          = uav_prepare;
    uav.VTable.landing          = uav_landing;
    uav.VTable.guidance         = uav_guidance;
    uav.VTable.hold_vehicle     = uav_hold_vehicle;
    uav.VTable.rtl              = uav_rtl;

    return uav;
}
