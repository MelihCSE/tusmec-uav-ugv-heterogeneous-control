#ifndef ASSIGNER_H
#define ASSIGNER_H

#include <stdint.h>

#define ASSIGNER_MAX_N    64


// Total_Cost =  n_rows (vehicle_size) x n_cols (tasks)
double hungarian_solve(int n_rows, int n_cols, const double cost[ASSIGNER_MAX_N][ASSIGNER_MAX_N], int out_assigment[ASSIGNER_MAX_N]);


#endif /* ASSIGNER_H */