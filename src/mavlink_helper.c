#include "mavlink_helper.h"
#include "net_tcp.h"

#define GCS_SYSID 255   // QGroundController ID
#define GCS_COMPID 190  // Mission planner ID


// Common Helper 1: Changes any mavlink message to byte and send from TCP
static int send_mavlink_msg(int sock_fd, const mavlink_message_t *msg) {
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, msg);
    return (tcp_send(sock_fd, buf, len) > 0) ? 0 : -1;
}

// Common helper 2: Packages all COMMAND_LONG commands (Arm, Mod, Takeoff) in one place
static int send_command_long(int sock_fd, uint8_t target_sysid, uint16_t command,
                             float p1, float p2, float p3, float p4,
                             float p5, float p6, float p7) {
    mavlink_message_t msg;
    mavlink_msg_command_long_pack(GCS_SYSID, GCS_COMPID, &msg,
                                  target_sysid, 1, command, 0,
                                  p1, p2, p3, p4, p5, p6, p7);
    return send_mavlink_msg(sock_fd, &msg);
}


void mavlink_poll_telemetry(Vehicle_t* vehicle, MavlinkParser_t* parser){

    uint8_t temp[4096];
    ssize_t bytes_read;
    int max_reads = 64;
    while(max_reads-- > 0){

        bytes_read = tcp_receive(vehicle->sock_fd, temp, sizeof(temp));     // Recevie TCP and provide connection properly
        if(bytes_read < 0){ 
            vehicle->is_connected = false;
            return;
        }

        if(bytes_read == 0) break;

        for(ssize_t i=0; i<bytes_read; i++){
            if (mavlink_parse_char_buffer(&parser->rxmsg, &parser->rx_status,
                              temp[i], &parser->msg, &parser->status)){
                switch (parser->msg.msgid)
                {
                case MAVLINK_MSG_ID_HEARTBEAT: {
                    mavlink_heartbeat_t hb;
                    mavlink_msg_heartbeat_decode(&parser->msg, &hb);
                    vehicle->telemetry.isArmed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
                    vehicle->telemetry.autopilot = (uint8_t)hb.custom_mode;
                    vehicle->telemetry.last_heartbeat_ms = get_time_ms();

                    break;
                }
                
                case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
                    mavlink_global_position_int_t pos;
                    mavlink_msg_global_position_int_decode(&parser->msg, &pos);
                    vehicle->telemetry.altitude = (double)pos.relative_alt / 1000.0;
                    vehicle->telemetry.latitude = (double)pos.lat / 1e7;
                    vehicle->telemetry.longitude = (double)pos.lon / 1e7;
                    bool valid_coords = (pos.lat != 0 || pos.lon != 0);
                    bool valid_fix = (vehicle->telemetry.gps_fix_type >= 3 &&
                                        vehicle->telemetry.satellites_visible >= 6);
                    vehicle->telemetry.gps_flag = (valid_coords && valid_fix);
                    
                    break;
                }

                case MAVLINK_MSG_ID_GPS_RAW_INT: {
                    mavlink_gps_raw_int_t gps;
                    mavlink_msg_gps_raw_int_decode(&parser->msg, &gps);
                    vehicle->telemetry.gps_fix_type = gps.fix_type;
                    vehicle->telemetry.satellites_visible = gps.satellites_visible;
                    
                    break;
                }

                case MAVLINK_MSG_ID_COMMAND_ACK: {
                    mavlink_command_ack_t ack;
                    mavlink_msg_command_ack_decode(&parser->msg, &ack);
                    
                    if(vehicle->cmd.state == CMD_STATE_PENDING && ack.command == vehicle->cmd.pending_command){
                        vehicle->cmd.last_result = ack.result;
                        
                        if(ack.result == MAV_RESULT_ACCEPTED){
                            vehicle->cmd.state = CMD_STATE_ACCEPTED;
                            printf("[ACK] %s cmd=%u ACCEPTED\n", vehicle->name, ack.command);
                        } else if(ack.result != MAV_RESULT_IN_PROGRESS){
                            vehicle->cmd.state = CMD_STATE_REJECTED;
                            fprintf(stderr, "[ACK] %s cmd=%u REJECTED (result=%u)\n", vehicle->name, ack.command, ack.result);
                        }
                    }
                    
                    break;
                }

                case MAVLINK_MSG_ID_SYS_STATUS: {
                    mavlink_sys_status_t sys;
                    mavlink_msg_sys_status_decode(&parser->msg, &sys);
                    if (sys.battery_remaining >= 0) {
                        vehicle->telemetry.battery_remaining = sys.battery_remaining;
                    }
                    break;
                }

                default:
                    break;
                }
            }
        }
    }
}

int mavlink_request_data_stream(int sock_fd, uint8_t target_sysid, uint16_t rate_hz){
    mavlink_message_t msg;
    mavlink_msg_request_data_stream_pack(GCS_SYSID, GCS_COMPID, &msg, target_sysid, 1, MAV_DATA_STREAM_ALL, rate_hz, 1);

    return send_mavlink_msg(sock_fd, &msg);
}

int mavlink_send_arm(int sock_fd, uint8_t target_sysid, bool arm){
    return send_command_long(sock_fd, target_sysid, MAV_CMD_COMPONENT_ARM_DISARM, 
                            arm ? 1.0f : 0.0f, 0, 0, 0, 0, 0, 0);

}

int mavlink_send_set_mode(int sock_fd, uint8_t target_sysid, uint32_t custom_mode){
    return send_command_long(sock_fd, target_sysid, MAV_CMD_DO_SET_MODE, (float)MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 
                            (float)custom_mode, 0, 0, 0, 0, 0);
}

int mavlink_send_takeoff(int sock_fd, uint8_t target_sysid, double altitude){
    return send_command_long(sock_fd, target_sysid, MAV_CMD_NAV_TAKEOFF, 
                            0, 0, 0, 0, 0, 0, altitude);
}

int mavlink_send_guided_target(int sock_fd, uint8_t target_sysid, double lat, double lon, double alt){
    mavlink_message_t msg;
    uint16_t type_mask = 0x0DF8; // Follow only x, y, z location

    mavlink_msg_set_position_target_global_int_pack(GCS_SYSID, GCS_COMPID, &msg, 0, target_sysid, 1, MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, type_mask, 
                                            (int32_t)(lat * 1e7), (int32_t)(lon * 1e7), alt, 
                                            0.0f, 0.0f, 0.0f, // vx, vy, vz
                                            0.0f, 0.0f, 0.0f, // afx, afy, afz
                                            0.0f, 0.0f);      // yaw, yaw_rate
    return send_mavlink_msg(sock_fd, &msg);
}

uint64_t get_time_ms(void){
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

void mavlink_track_command(Vehicle_t* vehicle, uint16_t command){
    if(vehicle == NULL) return;

    vehicle->cmd.pending_command = command;
    vehicle->cmd.state = CMD_STATE_PENDING;
    vehicle->cmd.last_result = 0;
    vehicle->cmd.sent_time_ms = get_time_ms();
}

void mavlink_check_cmd_timeout(Vehicle_t* vehicle, uint64_t timeout_ms){
    if(vehicle == NULL || vehicle->cmd.state != CMD_STATE_PENDING) return;

    // Checking if vehicle state TIMEOUT or not
    if(get_time_ms() - vehicle->cmd.sent_time_ms > timeout_ms){
        vehicle->cmd.state = CMD_STATE_TIMEOUT;
        fprintf(stderr, "[ACK] %s cmd=%u TIMEOUT!\n", vehicle->name, vehicle->cmd.pending_command);
    }

}

int mavlink_send_gcs_heartbeat(int sock_fd) {
    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(GCS_SYSID, GCS_COMPID, &msg,
                               MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID,
                               0, 0, MAV_STATE_ACTIVE);
    return send_mavlink_msg(sock_fd, &msg);
}