#include "config.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>


/* Base Functions
cJSON_Parse(const char* value);

cJSON_GetObjectItemCaseSensitive(const cJSON * const object, const char * const string);

cJSON_ArrayForEach(element, array) for(element = (array != NULL) ? (array)->child : NULL; element != NULL; element = element->next);

cJSON_Delete(cJSON* item);
*/

static uint32_t parse_capabilities(const cJSON* caps_arr){
    uint32_t mask = CAP_NONE;

    if(!cJSON_IsArray(caps_arr)) return mask;

    const cJSON* item = NULL;
    cJSON_ArrayForEach(item, caps_arr){
        if(!cJSON_IsString(item)) continue;
        if(strcmp(item->valuestring, "AERIAL_SCAN") == 0){
            mask |= CAP_AERIAL_SCAN;
        } else if(strcmp(item->valuestring, "GROUND_REACH") == 0){
            mask |= CAP_GROUND_REACH;
        }
    }
    
    return mask;
}


int config_load(const char* filepath, MissionConfig_t* cfg){
    if (filepath == NULL || cfg == NULL) return -1;
    memset(cfg, 0, sizeof(MissionConfig_t));

    // 1. Varsayilan scan_area degerleri
    cfg->scan_area.width_m              = 80.0;
    cfg->scan_area.height_m             = 60.0;
    cfg->scan_area.step_m               = 15.0;
    cfg->scan_area.altitude_m           = 15.0;
    cfg->scan_area.detection_radius_m   = 10.0;
    cfg->scan_area.waypoint_tolerance_m = 2.5;

   
    // 2. Open File, Measure the length of the file and close file.
    FILE* fp = fopen(filepath, "rb");
    if(fp == NULL) {
        fprintf(stderr, "[CONFIG] File can not opened: %s\n", filepath);
        return -1;
    }

    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if(fsize < 0){
        fclose(fp);
        return -1;
    }

    char* buffer = (char*)malloc((size_t)fsize+1);
    if(buffer == NULL){
        fclose(fp);
        return -1;
    }

    fread(buffer, 1, (size_t)fsize, fp);
    buffer[fsize] = '\0';
    fclose(fp);


    // 3. Create root tree with cJSON_Parse, and free the tree.
    cJSON* root = cJSON_Parse(buffer);
    free(buffer);
    if(root == NULL) {
        fprintf(stderr, "[CONFIG] JSON parse error!\n");
        return -1;
    }

    cJSON* area = cJSON_GetObjectItemCaseSensitive(root, "scan_area");
    if(cJSON_IsObject(area)){
        cJSON* v;
        if ((v = cJSON_GetObjectItemCaseSensitive(area, "width_m")) && cJSON_IsNumber(v))
            cfg->scan_area.width_m = v->valuedouble;
        if ((v = cJSON_GetObjectItemCaseSensitive(area, "height_m")) && cJSON_IsNumber(v))
            cfg->scan_area.height_m = v->valuedouble;
        if ((v = cJSON_GetObjectItemCaseSensitive(area, "step_m")) && cJSON_IsNumber(v))
            cfg->scan_area.step_m = v->valuedouble;
        if ((v = cJSON_GetObjectItemCaseSensitive(area, "altitude_m")) && cJSON_IsNumber(v))
            cfg->scan_area.altitude_m = v->valuedouble;
        if ((v = cJSON_GetObjectItemCaseSensitive(area, "detection_radius_m")) && cJSON_IsNumber(v))
            cfg->scan_area.detection_radius_m = v->valuedouble;
        if ((v = cJSON_GetObjectItemCaseSensitive(area, "waypoint_tolerance_m")) && cJSON_IsNumber(v))
            cfg->scan_area.waypoint_tolerance_m = v->valuedouble;
    }

    // 4. Vehicles
    cJSON* vehicles = cJSON_GetObjectItemCaseSensitive(root, "vehicles");
    if(cJSON_IsArray(vehicles)){
        const cJSON* veh = NULL;
        cJSON_ArrayForEach(veh, vehicles){
            if(cfg->vehicle_count >= MAX_VEHICLES) break;
            cJSON *type = cJSON_GetObjectItemCaseSensitive(veh, "type");
            cJSON *id   = cJSON_GetObjectItemCaseSensitive(veh, "id");
            cJSON *ip   = cJSON_GetObjectItemCaseSensitive(veh, "ip");
            cJSON *port = cJSON_GetObjectItemCaseSensitive(veh, "port");
            cJSON *caps = cJSON_GetObjectItemCaseSensitive(veh, "capabilities");
        
            if (!cJSON_IsString(type) || !cJSON_IsNumber(id) || !cJSON_IsNumber(port)) {
                continue;
            }
        
            VehicleConfig_t* vc = &cfg->vehicles[cfg->vehicle_count];
            vc->type = (strcmp(type->valuestring, "UAV") == 0) ? VEHICLE_TYPE_UAV : VEHICLE_TYPE_UGV;
            vc->id = (uint8_t)id->valueint;
            snprintf(vc->ip, VEHICLE_IP_LENGTH, "%s", cJSON_IsString(ip) ? ip->valuestring : "127.0.0.1");
            vc->port = (uint16_t)port->valueint;
            vc->capabilities = parse_capabilities(caps);
            cfg->vehicle_count++;    
        }        
    }

    // 5. Targets
    cJSON* targets = cJSON_GetObjectItemCaseSensitive(root, "targets");
    if(cJSON_IsArray(targets)){
        const cJSON* t = NULL;
        cJSON_ArrayForEach(t, targets){
            if(cfg->target_count >= MAX_TARGETS) break;
            cJSON *lat = cJSON_GetObjectItemCaseSensitive(t, "latitude");
            cJSON *lon = cJSON_GetObjectItemCaseSensitive(t, "longitude");
            if(cJSON_IsNumber(lat) && cJSON_IsNumber(lon)) {
                cfg->targets[cfg->target_count].latitude = lat->valuedouble;
                cfg->targets[cfg->target_count].longitude = lon->valuedouble;
                cfg->target_count++;
            }
        }
    }

    cJSON *rnd = cJSON_GetObjectItemCaseSensitive(root, "random_target_count");
    if (cJSON_IsNumber(rnd)) {
        cfg->random_target_count = rnd->valueint;
    }

    cJSON_Delete(root);
    printf("[CONFIG] Uploaded. %d vehicles, %d constant target, Area=%.0fx%.0fm\n", 
        cfg->vehicle_count, cfg->target_count, cfg->scan_area.width_m, cfg->scan_area.height_m);

    return 0;
}

