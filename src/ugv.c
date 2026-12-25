#include "vehicle.h"
#include "net_tcp.h"
#include "mavlink_helper.h"

#include <stdlib.h>
#include <unistd.h>

// ArduRover Ride Mode Constants
#define ROVER_MODE_HOLD     4
#define ROVER_MODE_GUIDED   15
#define ROVER_MODE_RTL      11


static void ugv_update_telemetry(Vehicle_t *self){
    if(self == NULL || self->parser == NULL) return;

    mavlink_poll_telemetry(self, (MavlinkParser_t*)self->parser);
}

static int ugv_prepare(Vehicle_t* self, double target_alt){
    if(self == NULL) return -1;
    if(self->prep_state == PREP_DONE) return 1;
    if(self->prep_state == PREP_FAILED) return -1;

    (void)target_alt;    // UGV does not use Altitude Value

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
        else if(self->prep_state == PREP_ARM){
            self->prep_state = PREP_DONE;
            return 1;
        }
        
    }

    // Send Next Command
    if(self->cmd.state == CMD_STATE_IDLE){
        if(self->prep_state == PREP_SET_MODE){
            if(mavlink_send_set_mode(self->sock_fd, self->mavlink_id, ROVER_MODE_GUIDED) == 0){
                mavlink_track_command(self, MAV_CMD_DO_SET_MODE);
            }
        }
        else if(self->prep_state == PREP_ARM){
            if(mavlink_send_arm(self->sock_fd, self->mavlink_id, true) == 0){
                mavlink_track_command(self, MAV_CMD_COMPONENT_ARM_DISARM);
            }
        }
    }

    return 0;   // Preparations keep going
}

static int ugv_landing(Vehicle_t* self){
    if(self == NULL) return -1;

    return mavlink_send_set_mode(self->sock_fd, self->mavlink_id, ROVER_MODE_HOLD);
}

static void ugv_guidance(Vehicle_t* self, double lon, double lat, double alt){
    if(self == NULL) return;

    // UGV does not use altitude
    (void)alt;

    if(self->has_target && 
        self->target_lat == lat &&
        self->target_alt == alt && 
        self->target_lon == lon){
            return;     // Same target, stop the repetition
    }

    if(mavlink_send_guided_target(self->sock_fd, self->mavlink_id, lat, lon, 0.0f) == 0){
        self->has_target = true;
        self->target_alt = alt;
        self->target_lat = lat;
        self->target_lon = lon;
    }   
}

static void ugv_hold_vehicle(Vehicle_t* self){
    if(self == NULL) return;

    mavlink_send_set_mode(self->sock_fd, self->mavlink_id, ROVER_MODE_HOLD);
}


static int ugv_rtl(Vehicle_t* self){
    if(self == NULL) return -1;
    
    return mavlink_send_set_mode(self->sock_fd, self->mavlink_id, ROVER_MODE_RTL);
}


Vehicle_t UGV_create(uint8_t id, const char* ip, uint16_t port, uint32_t capabilities){
    Vehicle_t ugv;
    memset(&ugv, 0, sizeof(ugv));

    snprintf(ugv.name, VEHICLE_NAME_LENGTH, "UGV_%u", id);
    snprintf(ugv.ip, VEHICLE_IP_LENGTH, "%s", (ip != NULL) ? ip : "127.0.0.1");
    
    ugv.capabilities = (capabilities != CAP_NONE) ? capabilities : CAP_GROUND_REACH;
    ugv.type =  VEHICLE_TYPE_UGV;
    ugv.role_state = VEH_STATE_IDLE;
    ugv.mavlink_id = id;
    ugv.port = port;
    ugv.parser = calloc(1, sizeof(MavlinkParser_t));
    ugv.telemetry.battery_remaining = 100;
    ugv.telemetry.last_heartbeat_ms = get_time_ms();
    
    ugv.sock_fd = tcp_connect(ugv.ip, port);
    if(ugv.sock_fd >= 0){
        mavlink_request_data_stream(ugv.sock_fd, ugv.mavlink_id, 10); // Request 10hz temeletry flow
        ugv.is_connected = true;
    }

    ugv.VTable.update_telemetry = ugv_update_telemetry;
    ugv.VTable.prepare          = ugv_prepare;
    ugv.VTable.landing          = ugv_landing;
    ugv.VTable.guidance         = ugv_guidance;
    ugv.VTable.hold_vehicle     = ugv_hold_vehicle;
    ugv.VTable.rtl              = ugv_rtl;

    return ugv;
}