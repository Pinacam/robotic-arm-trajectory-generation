/* ***************************************************************************
 * File:
 * Description:
 *~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 * Author        	Date      		Comments on this revision
 *~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 *
 *
 *****************************************************************************/
#include <math.h>
#include <stdio.h>


#define VELO_MAX 10
#define BLOCKING 0
#define NON_BLOCKING 1
#define NUM_JOINTS 2


 // ---------- stubs so it compiles/run now ----------
double sp_angle_get(int jnt) { (void)jnt; return 10.0; } // per lab: SP=10


// Prints all via points as rows: jnt0 jnt1 n
void traj_set(double buf[][2], int nb, int mode) {
    printf("jnt0 jnt1 n\n");
    for (int i = 0; i < nb; i++) {
        printf("%5.2f %6.2f %3d\n", buf[i][0], buf[i][1], i);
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


// Two-joint trajectory generator
void move_joints(double jnt0, double jnt1, int mode) {
    // 1) start positions
    double sp0 = sp_angle_get(0);
    double sp1 = sp_angle_get(1);



    // 2) largest range (use magnitudes for compare)
    double r0 = jnt0 - sp0;
    double r1 = jnt1 - sp1;


    double largest;
    if (fabs(r0) > fabs(r1)) largest = fabs(r0);
    else largest = fabs(r1);


    // 3) clamp velocity so motion lasts at least 0.5 s
    double vel = VELO_MAX;
    if (largest / VELO_MAX < 0.5) vel = largest / 0.5;


    // 4) tf and 5) nb (50 ms per point)
    double tf = largest / vel;
    int nb = (int)(tf / 0.05);
    if (nb < 1) nb = 1;


    // 6-9) allocate, fill, pack, print
    double* way0 = new double[nb];
    double* way1 = new double[nb];
    double (*traj)[2] = new double[nb][2];


    way_gen(sp0, jnt0, nb, way0); // prints tf/a0/a1 for joint 0
    way_gen(sp1, jnt1, nb, way1); // prints tf/a0/a1 for joint 1


    for (int i = 0; i < nb; i++) {
        traj[i][0] = way0[i];
        traj[i][1] = way1[i];
    }


    traj_set(traj, nb, mode);


    delete[] way0;
    delete[] way1;
    delete[] traj;
}

