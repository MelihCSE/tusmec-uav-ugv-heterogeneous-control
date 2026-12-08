#ifndef VEHICLE_H
#define VEHICLE_H

#include <stdbool.h>
#include <stdint.h>

#define VEHICLE_NAME_LENGTH 128

typedef struct Vehicle Vehicle_t;

typedef struct 
{
    double longitude;
    double latitude;    
    double altitude;
    uint8_t autopilot;
    bool isArmed;
    bool gps_flag;
    uint8_t gps_fix_type;
    uint8_t satellites_visible;

} Telemetry_t;

typedef enum
{
    CMD_STATE_IDLE = 0,
    CMD_STATE_PENDING,
    CMD_STATE_ACCEPTED,
    CMD_STATE_REJECTED,
    CMD_STATE_TIMEOUT

} CmdAckState_t;

typedef struct
{
    uint16_t pending_command;
    CmdAckState_t state;
    uint8_t last_result;
    uint64_t sent_time_ms;
    uint8_t retry_count;

} CommandTracker_t;     // Creating to track command's state

typedef enum
{
    PREP_IDLE = 0,
    PREP_SET_MODE,
    PREP_ARM,
    PREP_TAKEOFF,
    PREP_DONE,
    PREP_FAILED

} PrepareState_t;

typedef struct 
{
    void (*update_telemetry)(Vehicle_t *self);
    int (*prepare)(Vehicle_t *self, double target_alt);
    int (*landing)(Vehicle_t *self);
    void (*guidance)(Vehicle_t *self, double longitude, double latitude, double altitude);
    void (*hold_vehicle)(Vehicle_t *self);

} VTable_t;

typedef struct Vehicle 
{
    char name[VEHICLE_NAME_LENGTH];
    int sock_fd;
    uint16_t port;
    uint8_t mavlink_id;
    VTable_t VTable;
    Telemetry_t telemetry;
    bool is_connected;
    CommandTracker_t cmd;
    PrepareState_t prep_state;
    bool has_target;
    double target_lat;
    double target_lon;
    double target_alt;

} Vehicle_t;

Vehicle_t UAV_create(uint8_t id, uint16_t port);
Vehicle_t UGV_create(uint8_t id, uint16_t port);


#endif /* VEHICLE_H */