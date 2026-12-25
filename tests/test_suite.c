#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "planner.h"
#include "assigner.h"
#include "task.h"

#define EPSILON 1e-3

static void test_haversine_distance(void) {
    Rotation_t p1 = {42.390000, -71.147600, 15.0};
    Rotation_t p2 = {42.391000, -71.147600, 15.0}; // ~111.3 m North

    assert(fabs(gps_distance(p1, p1)) < EPSILON);

    double d = gps_distance(p1, p2);
    assert(d > 110.0 && d < 113.0);
    printf("[PASS] test_haversine_distance (%.2f m)\n", d);
}

static void test_boustrophedon_and_partition(void) {
    Rotation_t center = {42.390000, -71.147600, 15.0};
    Rotation_t wps[MAX_WAYPOINTS];

    // 80x60m area with 15m step -> 5 rows * 2 endpoints = 10 waypoints
    int n = boustrophedon(center, 80.0, 60.0, 15.0, wps, MAX_WAYPOINTS);
    assert(n == 10);

    // Partition into 2 UAV zones with +5m altitude layering
    Rotation_t west_wps[MAX_WAYPOINTS];
    Rotation_t east_wps[MAX_WAYPOINTS];
    int nw = boustrophedon_partition(center, 120.0, 80.0, 20.0, 0, 2, 5.0, west_wps, MAX_WAYPOINTS);
    int ne = boustrophedon_partition(center, 120.0, 80.0, 20.0, 1, 2, 5.0, east_wps, MAX_WAYPOINTS);
    assert(nw == 10 && ne == 10);

    // Verify altitude layering (Zone 0 -> 15m, Zone 1 -> 20m) and non-overlapping longitudes
    for (int i = 0; i < nw; i++) {
        assert(fabs(west_wps[i].altitude - 15.0) < EPSILON);
        assert(west_wps[i].longitude <= center.longitude + 1e-6);
    }
    for (int i = 0; i < ne; i++) {
        assert(fabs(east_wps[i].altitude - 20.0) < EPSILON);
        assert(east_wps[i].longitude >= center.longitude - 1e-6);
    }
    printf("[PASS] test_boustrophedon_and_partition (west=%d, east=%d, alt=15m/20m)\n", nw, ne);
}

static void test_random_targets(void) {
    Rotation_t center = {42.390000, -71.147600, 15.0};
    Rotation_t t1[8], t2[8];

    int c1 = generate_random_targets(center, 120.0, 80.0, 4, 42U, t1, 8);
    int c2 = generate_random_targets(center, 120.0, 80.0, 4, 42U, t2, 8);
    assert(c1 == 4 && c2 == 4);

    // Deterministic seed check & bounding radius check
    for (int i = 0; i < 4; i++) {
        assert(fabs(t1[i].latitude - t2[i].latitude) < 1e-9);
        assert(fabs(t1[i].longitude - t2[i].longitude) < 1e-9);
        assert(gps_distance(center, t1[i]) < 75.0);
    }
    printf("[PASS] test_random_targets (count=%d, deterministic seed verified)\n", c1);
}

static void test_hungarian_beats_greedy(void) {
    /*
     * Classic case where Greedy fails:
     *   Vehicle 0: cost to Task 0 = 10, Task 1 = 12
     *   Vehicle 1: cost to Task 0 = 11, Task 1 = 50
     * Greedy picks V0->T0 (10) + V1->T1 (50) = 60.
     * Hungarian optimal picks V0->T1 (12) + V1->T0 (11) = 23!
     */
    double cost[ASSIGNER_MAX_N][ASSIGNER_MAX_N] = {{0}};
    cost[0][0] = 10.0; cost[0][1] = 12.0;
    cost[1][0] = 11.0; cost[1][1] = 50.0;

    int assign[ASSIGNER_MAX_N];
    double total = hungarian_solve(2, 2, cost, assign);

    assert(fabs(total - 23.0) < EPSILON);
    assert(assign[0] == 1);
    assert(assign[1] == 0);
    printf("[PASS] test_hungarian_beats_greedy (optimal=%.1f vs greedy=60.0)\n", total);
}

static void test_hungarian_unbalanced_and_handoff(void) {
    double cost[ASSIGNER_MAX_N][ASSIGNER_MAX_N] = {{0}};
    int assign[ASSIGNER_MAX_N];

    // Case A: 3 vehicles, 2 tasks -> 1 vehicle must remain unassigned (-1)
    cost[0][0] = 40.0; cost[0][1] = 15.0;
    cost[1][0] = 10.0; cost[1][1] = 35.0;
    cost[2][0] = 80.0; cost[2][1] = 90.0;

    double total_a = hungarian_solve(3, 2, cost, assign);
    assert(fabs(total_a - 25.0) < EPSILON);
    assert(assign[0] == 1);
    assert(assign[1] == 0);
    assert(assign[2] == -1);

    // Case B: 2 vehicles, 3 tasks -> both vehicles get distinct optimal tasks
    double cost_b[ASSIGNER_MAX_N][ASSIGNER_MAX_N] = {{0}};
    cost_b[0][0] = 50.0; cost_b[0][1] = 14.0; cost_b[0][2] = 60.0;
    cost_b[1][0] = 18.0; cost_b[1][1] = 45.0; cost_b[1][2] = 70.0;

    double total_b = hungarian_solve(2, 3, cost_b, assign);
    assert(fabs(total_b - 32.0) < EPSILON);
    assert(assign[0] == 1);
    assert(assign[1] == 0);

    // Invalid input guard
    assert(hungarian_solve(0, 2, cost, assign) < 0.0);

    // TaskQueue completion guard
    TaskQueue_t q;
    task_queue_init(&q);
    assert(!task_queue_all_complete(&q));
    Rotation_t t = {42.39, -71.14, 0.0};
    int tid = task_queue_add_ground(&q, t);
    assert(tid == 0 && !task_queue_all_complete(&q));
    q.tasks[0].status = TASK_COMPLETED;
    assert(task_queue_all_complete(&q));

    printf("[PASS] test_hungarian_unbalanced_and_handoff (3x2=%.1f, 2x3=%.1f)\n", total_a, total_b);
}

int main(void) {
    printf("=== Running Swarm Planner & Assigner Unit Tests ===\n");
    test_haversine_distance();
    test_boustrophedon_and_partition();
    test_random_targets();
    test_hungarian_beats_greedy();
    test_hungarian_unbalanced_and_handoff();
    printf("=== ALL 5 UNIT TEST SUITES PASSED ===\n");
    return 0;
}
