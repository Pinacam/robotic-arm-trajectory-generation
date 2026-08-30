/* ***************************************************************************
 * File:
 * Description:
 *~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 * Author:Pina Cammisano    	Date:2025-09-23    	Comments on this revision
 *~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 *
 *
 *****************************************************************************/
#include <math.h>
#include <stdio.h>
#include <chrono>
#include <thread>

#define VELO_MAX 10
#define BLOCKING 0
#define NON_BLOCKING 1
#define NUM_JOINTS 4


 // ---------- stubs so it compiles/run now ----------
double sp_angle_get(int jnt) { 
    (void)jnt; 
    return 10.0; 
} // SP=10


// Prints all via points as rows: jnt0 jnt1 jnt2 jnt3 n
void traj_set(double buf[][NUM_JOINTS], int nb, int mode) {
    printf("jnt0 jnt1 jnt2 jnt3 n\n");
    for (int i = 0; i < nb; i++) {
        printf("%5.2f %6.2f %6.2f %6.2f %3d\n", buf[i][0], buf[i][1], buf[i][2], buf[i][3], i);
    }
    (void)mode; // unused for Part 1
}
// ---------- end stubs ----------


// Linear interpolation, one point every 50 ms
void way_gen(double st, double end, int nb, double way[]) {
    double tf = nb * 0.05; // total time (s)
    double a0 = st;
    double a1 = (end - st) / tf; // deg/sec

    // lab wants these printed (matches Table 2 headers)
    printf("tf: %.6f nb: %d, a0: %.6f, a1: %.6f\n", tf, nb, a0, a1);

    for (int i = 0; i < nb; i++) {
        double t = i * 0.05; // 0, 0.05, 0.10, ...
        way[i] = a0 + a1 * t; // y(t) = a0 + a1*t
    }
}


// Four-joint trajectory generator
// Four-joint trajectory generator
void move_joints(double jnt0, double jnt1, double jnt2, double jnt3, int mode) {
    // 1) Read current SP
    double sp[NUM_JOINTS];
    double jnt[NUM_JOINTS] = { jnt0, jnt1, jnt2, jnt3 };
    for (int i = 0; i < NUM_JOINTS; ++i) {
        sp[i] = sp_angle_get(i);
    }

    // 2) Find the largest-range
    double largest = 0.0;
    double r[NUM_JOINTS];
    for (int i = 0; i < NUM_JOINTS; ++i) {
        r[i] = jnt[i] - sp[i];
        if (fabs(r[i]) > largest) largest = fabs(r[i]);
    }

    // 3) Clamp velocity so motion lasts at least 0.5 s
    double vel = VELO_MAX;
    if (largest / VELO_MAX < 0.5) vel = largest / 0.5;

    // 4) Calculate tf given the average velocity
    double tf = largest / vel;

    // 5) Calculate nb (number of via points)
    int nb = (int)(tf / 0.05);
    if (nb < 1) nb = 1;

    // 6) Declare and allocate memory to a 2D traj_buff[nb][NUM_JOINTS]
    double (*traj_buff)[NUM_JOINTS] = new double[nb][NUM_JOINTS];

    // For each joint, generate waypoints and copy to traj_buff
    for (int j = 0; j < NUM_JOINTS; ++j) {
        // 7) Declare and allocate memory to a 1D way[nb]
        double* way = new double[nb];

        // 8) way_gen() calculates all way points for joint j
        way_gen(sp[j], jnt[j], nb, way);

        // 9) Move all way points from 1D way[nb] to 2D traj_buff[nb][NUM_JOINTS]
        for (int i = 0; i < nb; ++i) {
            traj_buff[i][j] = way[i];
        }

        delete[] way;
    }

    // 10) traj_set(&traj_buff[0][0], nb, ...)
    traj_set(traj_buff, nb, mode);

    delete[] traj_buff;

    // 11) If NON_BLOCKING Sleep for 50% of tf
    if (mode == NON_BLOCKING) {
        int delay_ms = static_cast<int>(tf * 0.5 * 1000.0);
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
    }
}