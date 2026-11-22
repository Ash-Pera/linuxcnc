/* Check that genhexkins' forward kinematics converges like Newton's method
 * from where motion seeds it.
 *
 * Loaded after genhexkins, so kinematicsForward() and kinematicsInverse()
 * resolve to it; the hal files set genhexkins.limit-iterations to 8, one
 * with no screw lead and one with a lead of 5.  A failed check fails the
 * load, and a failed load fails the test.
 *
 * Motion runs the forward on the joint feedback every servo cycle, seeded
 * with the pose of the cycle before.  The iteration stepped roll, pitch
 * and yaw with Jacobian rows taken in the angular velocity, which agree
 * with their rates only at zero orientation, so with the platform tilted
 * it converged linearly: a dozen iterations and more where Newton takes
 * three or four, and at large tilts not at all.  Over a grid of tilted
 * poses, seed the forward a little off each, as one cycle of motion
 * leaves it, and require the pose back within the limit.  With a screw
 * lead the correction turns with the pose too, and a forward that left
 * its rates out of the step took a dozen iterations again.
 *
 * Require the forward to fail, not converge, on a strut of NaN length.
 * And where a strut's joint axes line up, require the inverse to return
 * strut lengths, not the NaN of asin() past +-1.
 *
 * Author: LinuxCNC
 * License: GPL Version 2
 * System: Linux
 *
 * Copyright (c) 2026 All rights reserved.
 */

#include <rtapi.h>
#include <rtapi_app.h>
#include <rtapi_errno.h>
#include <rtapi_math.h>
#include <hal.h>
#include <emcpos.h>
#include <emcmotcfg.h>
#include <kinematics.h>

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("genhexkins forward convergence checker");

/* the pose must come back to this, in length units and degrees; the
   convergence criterion on the struts is far tighter */
#define TOL 1e-6

#define NELEM(x) (sizeof(x) / sizeof(*(x)))

/* the coordinates of a pose the check compares: x, y, z, a, b and c */
#define POSE_COORDS 6

/* and the joints of the pose, its strut lengths */
#define STRUTS 6

static int comp_id = -1;
static int failures;
static int poses;

static double coord(const EmcPose *p, int i)
{
    const double c[POSE_COORDS] = { p->tran.x, p->tran.y, p->tran.z, p->a, p->b, p->c };
    return c[i];
}

static void check(const EmcPose *pose)
{
    /* one servo cycle of motion away, in every coordinate */
    static const double off[POSE_COORDS] = { .01, -.01, .01, .01, -.01, .01 };
    KINEMATICS_FORWARD_FLAGS ff = 0;
    KINEMATICS_INVERSE_FLAGS inf = 0;
    EmcPose seed = *pose;
    double joints[EMCMOT_MAX_JOINTS];
    double worst = 0;

    poses++;
    if (kinematicsInverse(pose, joints, &inf, &ff)) {
        rtapi_print_msg(RTAPI_MSG_ERR, "hexfwdcheck: FAIL inverse at %g %g %g %g %g %g\n",
                        pose->tran.x, pose->tran.y, pose->tran.z, pose->a, pose->b, pose->c);
        failures++;
        return;
    }
    seed.tran.x += off[0]; seed.tran.y += off[1]; seed.tran.z += off[2];
    seed.a += off[3]; seed.b += off[4]; seed.c += off[5];
    if (kinematicsForward(joints, &seed, &ff, &inf)) {
        rtapi_print_msg(RTAPI_MSG_ERR,
                        "hexfwdcheck: FAIL forward did not converge at %g %g %g %g %g %g\n",
                        pose->tran.x, pose->tran.y, pose->tran.z, pose->a, pose->b, pose->c);
        failures++;
        return;
    }
    for (int i = 0; i < POSE_COORDS; i++) {
        double d = fabs(coord(&seed, i) - coord(pose, i));
        if (d > worst) { worst = d; }
    }
    if (worst > TOL) {
        rtapi_print_msg(RTAPI_MSG_ERR,
                        "hexfwdcheck: FAIL at %g %g %g %g %g %g: worst coordinate error %g\n",
                        pose->tran.x, pose->tran.y, pose->tran.z, pose->a, pose->b, pose->c, worst);
        failures++;
    }
}

/* a strut of NaN length has no pose, and the forward has to say so */
static void check_nan(void)
{
    KINEMATICS_FORWARD_FLAGS ff = 0;
    KINEMATICS_INVERSE_FLAGS inf = 0;
    EmcPose pose = {{0, 0, 20}, 0, 0, 0, 0, 0, 0};
    double joints[EMCMOT_MAX_JOINTS];

    poses++;
    if (kinematicsInverse(&pose, joints, &inf, &ff)) {
        rtapi_print_msg(RTAPI_MSG_ERR, "hexfwdcheck: FAIL inverse at 0 0 20 0 0 0\n");
        failures++;
        return;
    }
    joints[0] = nan("");
    if (!kinematicsForward(joints, &pose, &ff, &inf)) {
        rtapi_print_msg(RTAPI_MSG_ERR, "hexfwdcheck: FAIL forward converged on a NaN strut\n");
        failures++;
    }
}

/* strut 2, counting from 0, has its joint axes opposed at this y, with
   the rest of the pose as below; solved to double precision for the
   default geometry */
#define CORNER_Y 0.29604861213003236

/* the inverse across that corner, 1024 doubles either side: with a
   screw lead, rounding carries the dot product past -1 at some of them */
static void check_corner(void)
{
    double y = CORNER_Y;
    int nan_poses = 0;

    for (int k = 0; k < 1024; k++) { y = nextafter(y, 0); }
    for (int k = 0; k <= 2048; k++, y = nextafter(y, 1)) {
        KINEMATICS_FORWARD_FLAGS ff = 0;
        KINEMATICS_INVERSE_FLAGS inf = 0;
        EmcPose pose = {{-2.34467, y, 18.1624}, 7.88488, -8.34429, -1.10029, 0, 0, 0};
        double joints[EMCMOT_MAX_JOINTS];

        poses++;
        if (kinematicsInverse(&pose, joints, &inf, &ff)) {
            nan_poses++;
            continue;
        }
        for (int i = 0; i < STRUTS; i++) {
            if (isnan(joints[i])) { nan_poses++; break; }
        }
    }
    if (nan_poses) {
        rtapi_print_msg(RTAPI_MSG_ERR, "hexfwdcheck: FAIL inverse gave no strut lengths at %d corner pose(s)\n",
                        nan_poses);
        failures++;
    }
}

/* the hexapod-sim geometry, the module's defaults: home Z 20, struts near
   30; tilts to 30 degrees and the platform turned 45 */
static const double tilt[] = { -30, -15, 0, 15, 30 };
static const double turn[] = { -45, 0, 45 };
static const double across[] = { -5, 5 };
static const double height[] = { 15, 25 };

/* every position of the grid at one orientation */
static void check_orientation(double a, double b, double c)
{
    for (size_t ix = 0; ix < NELEM(across); ix++) {
        for (size_t iy = 0; iy < NELEM(across); iy++) {
            for (size_t iz = 0; iz < NELEM(height); iz++) {
                EmcPose pose = {{across[ix], across[iy], height[iz]}, a, b, c, 0, 0, 0};
                check(&pose);
            }
        }
    }
}

int rtapi_app_main(void)
{
    comp_id = hal_init("hexfwdcheck");
    if (comp_id < 0) { return comp_id; }

    check_nan();
    check_corner();

    for (size_t ia = 0; ia < NELEM(tilt); ia++) {
        for (size_t ib = 0; ib < NELEM(tilt); ib++) {
            for (size_t ic = 0; ic < NELEM(turn); ic++) {
                check_orientation(tilt[ia], tilt[ib], turn[ic]);
            }
        }
    }

    if (failures) {
        rtapi_print_msg(RTAPI_MSG_ERR, "hexfwdcheck: %d of %d pose(s) failed\n",
                        failures, poses);
        hal_exit(comp_id);
        return -ERANGE;
    }
    rtapi_print("hexfwdcheck: converged within the limit over %d pose(s)\n", poses);
    hal_ready(comp_id);
    return 0;
}

void rtapi_app_exit(void) { hal_exit(comp_id); }
