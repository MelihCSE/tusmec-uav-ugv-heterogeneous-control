#include "assigner.h"

#include <float.h>
#include <stddef.h>


double hungarian_solve(int n_rows, int n_cols, const double cost[ASSIGNER_MAX_N][ASSIGNER_MAX_N], int out_assigment[ASSIGNER_MAX_N]){
    if(cost == NULL || out_assigment == NULL || n_cols <= 0 || n_cols <= 0 || n_rows > ASSIGNER_MAX_N || n_cols > ASSIGNER_MAX_N) return -1.0;

    int dim = (n_rows > n_cols) ? n_rows : n_cols;

    double a[ASSIGNER_MAX_N + 1][ASSIGNER_MAX_N + 1];
    for(int i=1; i<=dim; i++){
        for(int j=1; j<=dim; j++){
            if(i <= n_rows && j <= n_cols){
                a[i][j] = cost[i-1][j-1];
            } else {
                a[i][j] = 0.0;      // Unbalanced matrix (N != M)
            }
        }
    }

    double u[ASSIGNER_MAX_N + 1] = {0};     // Row potential
    double v[ASSIGNER_MAX_N + 1] = {0};     // Col potential
    int p[ASSIGNER_MAX_N + 1] =    {0};     // Pivot: p[j] = j'th row
    int way[ASSIGNER_MAX_N + 1] =  {0};     // Shortest path

    for(int i=1; i<=dim; i++){
        p[0] = i;
        int j0 = 0;
        double minv[ASSIGNER_MAX_N + 1];
        int used[ASSIGNER_MAX_N + 1];

        for(int j=0; j<=dim; j++){
            minv[j] = DBL_MAX;
            used[j] = 0;
        }

        do {
            used[j0] = 1;
            int i0 = p[j0];
            double delta = DBL_MAX;
            int j1 = 0;

            for(int j=1; j<=dim; j++){
                if(!used[j]){
                    double cur = a[i0][j] - u[i0] - v[j];
                    if(cur < minv[j]){
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if(minv[j] < delta){
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }
            for(int j=0; j<=dim; j++){
                if(used[j]){
                    u[p[j]] += delta;
                    v[j]    -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        } while(p[j0] != 0);        // Update the matching

        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while(j0 != 0);           
    }

    // Set a clear output arr
    for(int i=0; i<n_rows; i++){
        out_assigment[i] = -1;
    }

    double total_cost = 0.0;
    for(int j=1; j<=dim; j++){
        int row = p[j] -1;
        int col = j - 1;
        if(row >= 0 && row < n_rows && col >= 0 && col < n_cols){
            out_assigment[row] = col;
            total_cost += cost[row][col];
        }
    }

    return total_cost;
}

