#ifndef PLANNER_H
#define PLANNER_H

#define MAX_WAYPOINTS 128

#include <stdlib.h>
#include <time.h>

typedef struct 
{
    double latitude;
    double longitude;
    double altitude;
} Rotation_t;

int boustrophedon(Rotation_t center, double width_m, double height_m, double step_m,
            Rotation_t* waypoints, int max_waypoints);


int boustrophedon_partition(Rotation_t center, double width_m, double height_m, double step_m,
            int part_idx, int total_parts, double alt_step_m,
            Rotation_t* waypoints, int max_waypoints);

int generate_random_targets(Rotation_t center, double width_m, double height_m,
            int count, unsigned int seed,
            Rotation_t* out_targets, int max_targets);


double gps_distance(Rotation_t p1, Rotation_t p2);

#endif /* PLANNER_H */