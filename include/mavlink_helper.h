#ifndef MAVLINK_HELPER_H
#define MAVLINK_HELPER_H

#include "mavlink/c_library_v2/ardupilotmega/mavlink.h"
#include "vehicle.h"
#include <time.h>

typedef struct 
{
    mavlink_message_t rxmsg;
    mavlink_status_t rx_status;
    mavlink_message_t msg;
    mavlink_status_t status;

} MavlinkParser_t;

int mavlink_request_data_stream(int sock_fd, uint8_t target_sysid, uint16_t rate_hz);

void mavlink_poll_telemetry(Vehicle_t* vehicle, MavlinkParser_t* parser);

int mavlink_send_arm(int sock_fd, uint8_t target_sysid, bool arm);

int mavlink_send_set_mode(int sock_fd, uint8_t target_sysid, uint32_t custom_mode);

int mavlink_send_takeoff(int sock_fd, uint8_t target_sysid, double altitude);

int mavlink_send_guided_target(int sock_fd, uint8_t target_sysid, double lat, double lon, double alt);

uint64_t get_time_ms(void);

void mavlink_track_command(Vehicle_t* vehicle, uint16_t command);

void mavlink_check_cmd_timeout(Vehicle_t* vehicle, uint64_t timeout_ms);

int mavlink_send_gcs_heartbeat(int sock_ft);

#endif /* MAVLINK_HELPER_H */
