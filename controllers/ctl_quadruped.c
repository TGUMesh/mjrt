/*
 * ctl_quadruped: model-based controller for models/quadruped.xml: stand, walk, jump, sit.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 * This process links MuJoCo itself: it keeps its own internal copy of the robot model and,
 * every tick, evaluates the robot's dynamics at the measured state. Five modes:
 *
 *   stand  the stance controller: feedforward torques
 *
 *              tau_ff = qfrc_bias (gravity + Coriolis)  -  sum_stance_feet  J_foot^T * f_foot
 *
 *          where f_foot is each stance foot's share of the robot's weight, plus a PD term that
 *          tracks a posture ramped from wherever the robot is to the standing pose, so it stands
 *          up smoothly after start-up, resets and safe stops. Without drive commands the
 *          controller never leaves this mode.
 *   walk   a trot: diagonal leg pairs take turns. The feet on the floor produce the force and
 *          the moment that keep the body level, at height and at the commanded speed (least
 *          squares over the feet, then J^T f). The feet in the air swing to where the next
 *          step has to land. The controller has no map: it learns how high and how steep the
 *          floor is from where its feet touch it (the four contact sensors), steps on that
 *          plane, and keeps the body parallel to it.
 *   jump   crouch, push off, tuck the legs, stretch them out again, land, and walk on.
 *   pose   sit, lie, or wave a front paw: PD to a fixed posture plus the stand feedforward.
 *   blend  a short crossfade from the last step of a walk back to stand.
 *
 * The commands come with the state (rep.drive, rep.action; mjrt/drive.c). Nothing here looks
 * at more than the robot's own state and foot contacts: not the load on its back, the wind,
 * or a ramp ahead.
 * Mirrors host/mjrt_ref/quadruped.py.
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <mujoco/mujoco.h>

#include "ctl_common.h"

#define PI 3.14159265358979323846
#define NJ 12
static const double STAND[NJ] = {0, 0.8, -1.6, 0, 0.8, -1.6, 0, 0.8, -1.6, 0, 0.8, -1.6};
static const double KP[3] = {60.0, 70.0, 80.0};
static const double KD[3] = {2.0, 2.0, 2.5};
static const char *FEET[4] = {"FL_foot", "FR_foot", "RL_foot", "RR_foot"};
#define STANDUP_SECONDS 1.5
#define STANCE_HEIGHT   0.04    /* a foot lower than this counts as on the floor (m), */
#define TOUCH           5.0     /* and so does one whose contact sensor reads this much (N) */

/* postures: front left, front right, rear left, rear right; abduction, hip pitch, knee */
static const double SIT[NJ] = {0, 0.45, -1.2, 0, 0.45, -1.2, 0, 1.75, -2.6, 0, 1.75, -2.6};
static const double LIE[NJ] = {0, 1.3, -2.65, 0, 1.3, -2.65, 0, 1.3, -2.65, 0, 1.3, -2.65};
static const double WAVE[NJ] = {-0.12, 0.45, -1.2, 0, -0.75, -1.3, 0, 1.75, -2.6, 0, 1.75, -2.6};
#define POSE_SECONDS 1.2
#define WAVE_SECONDS 4.0
#define SIT_UP       0.985      /* standing on a slope of more than 10 degrees, it does not sit down */

/* walking */
static const double HIP[4][2] = {{0.19, 0.135}, {0.19, -0.135}, {-0.19, 0.135}, {-0.19, -0.135}};  /* a foot's place */
static const double PHASE[4] = {0.0, 0.5, 0.5, 0.0};    /* FL+RR, then FR+RL */
#define PERIOD 0.40             /* one gait cycle (s) */
#define DUTY   0.55             /* share of it a foot is on the floor */
#define HEIGHT 0.30             /* body height (m) */
#define LIFT   0.07             /* foot clearance (m) */
#define FOOT_R 0.022
static const double ACCEL[3] = {1.5, 1.5, 6.0};         /* how fast the commanded speed may change, */
#define BRAKE  2.0                                      /* and how much faster it may drop to zero */
static const double VMAX[3] = {MJRT_DRIVE_VX, MJRT_DRIVE_VY, MJRT_DRIVE_TURN};
#define K_V    6.0              /* speed error -> acceleration, and its integral */
#define KI_V   4.0
#define K_Z    150.0
#define D_Z    18.0
#define KI_Z   200.0
#define K_TILT 150.0            /* N m per rad, N m s per rad */
#define D_TILT 9.0
#define K_YAW  60.0
#define D_YAW  5.0
#define K_FOOT 500.0            /* a swinging foot: N per m, N s per m */
#define D_FOOT 18.0
#define K_STEP 0.12             /* step further by this much per m/s of speed error (s) */
#define MU     0.7              /* friction the feet rely on */
#define F_MAX  250.0            /* most force per foot (N) */
static const double REG[6] = {0.02, 0.02, 0.002, 0.0005, 0.0005, 0.0005};   /* least squares: force, moment */
#define SLOPE_MAX     0.45      /* the steepest floor it believes in, */
#define K_GROUND      12.0      /* and how fast it learns it (1/s) */
#define LEVEL         0.06      /* a floor less steep than this counts as level when it stands */
#define LEAN          0.025     /* weight this far from the middle of the feet (m): lean first */
#define K_LEAN        5.0
#define LEAN_SECONDS  0.8
#define STOP_CYCLES   2         /* steps in place before standing still */
#define BLEND_SECONDS 0.3

/* jumping */
#define CROUCH_SECONDS 0.30
#define CROUCH_Z    0.19
#define TAKEOFF_Z   0.34
#define JUMP_HEIGHT 0.25        /* how far the body rises after take-off (m) */
#define K_SPIN      60.0        /* push-off: N m per N m s of the whole robot's angular momentum */
#define TUCK        0.17        /* leg length in the air, and before landing (m) */
#define REACH       0.27
#define LAND_SECONDS 0.16
#define ACTION_PATIENCE 2.0     /* an action that cannot start within this time is dropped (s) */

#define SAFE_BLIP 0.02          /* a safe action shorter than this does not stop a walk (s) */

enum { M_STAND, M_WALK, M_JUMP, M_POSE };
enum { J_CROUCH, J_PUSH, J_FLY, J_LAND };

/* the controller's own internal model of the robot */
static mjModel *m;
static mjData  *d;
static int      nv, foot_site[4], touch_adr;
static double   mass, gravity, *jacp;

static mjrt_client_t c;

/* the measured state, and what follows from it; new every tick */
static double now, dt;
static const double *q, *dq, *pos, *vel, *rot;      /* joints, body position and velocity, rotation matrix */
static double foot[4][3], omega[3], yaw, cy, sy, up;
static int    touch[4];
static double cmd[3], vd[2], yaw_err;

/* what the controller remembers */
static int      mode, part, pose, still, swing[4], told_fallen;
static uint32_t want;                               /* enum mjrt_action that has not started yet */
static double   want_t, t0, q0[NJ], blend_t, part_t;
static double   phase, v_ref[3], yaw_ref, iv[2], iz, lift_at[4][3], z0, top, lean;
static double   contact[4][3], gz, slope[2];        /* the floor: height under the body, slope in x and y */
static double   posture[NJ];                        /* the standing pose, */
static int      leaning;                            /* changed for a slope */
static int      fresh;                              /* restarted: nothing known about the floor */

static double clamp(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static double smoothstep(double s)
{
    s = clamp(s, 0.0, 1.0);
    return s * s * (3.0 - 2.0 * s);
}

/* tau -= J_foot^T f: the joint torques with which foot k pushes on the floor with -f */
static void add_foot(double *tau, int k, const double *f, double sign)
{
    mj_jacSite(m, d, jacp, NULL, foot_site[k]);
    for (int j = 0; j < NJ; j++) {
        double s = 0.0;
        for (int i = 0; i < 3; i++) {
            s += jacp[i * nv + 6 + j] * f[i];
        }
        tau[j] += sign * s;
    }
}

/* ------------------------------------------------------------------ the ground, felt with the feet */

/* Standing: the floor is where the feet touch it. */
static void level(void)
{
    double z = 0.0;
    int n = 0;
    for (int k = 0; k < 4; k++) {
        if (touch[k]) {
            z += foot[k][2] - FOOT_R;
            n++;
        }
    }
    if (n) {
        gz = z / n;
    }
}

/* The plane through the last contact of each foot: height under the body, slope in x and y. */
static double plane(double *s)
{
    double mid[3] = {0.0, 0.0, 0.0};
    double xx = 0.02, yy = 0.02, xy = 0.0, xz = 0.0, yz = 0.0;  /* narrow footing: rather a level floor */
    for (int k = 0; k < 4; k++) {
        for (int i = 0; i < 3; i++) {
            mid[i] += contact[k][i] / 4.0;
        }
    }
    for (int k = 0; k < 4; k++) {
        double x = contact[k][0] - mid[0], y = contact[k][1] - mid[1], z = contact[k][2] - mid[2];
        xx += x * x;
        xy += x * y;
        yy += y * y;
        xz += x * z;
        yz += y * z;
    }
    double det = xx * yy - xy * xy;
    s[0] = clamp((yy * xz - xy * yz) / det, -SLOPE_MAX, SLOPE_MAX);
    s[1] = clamp((xx * yz - xy * xz) / det, -SLOPE_MAX, SLOPE_MAX);
    return mid[2] - FOOT_R + s[0] * (pos[0] - mid[0]) + s[1] * (pos[1] - mid[1]);
}

static void feel(const int *stance)
{
    double s[2], a = K_GROUND * dt;
    for (int k = 0; k < 4; k++) {
        if (stance[k] && touch[k]) {
            memcpy(contact[k], foot[k], sizeof contact[k]);
        }
    }
    double h = plane(s);
    gz += (slope[0] * vel[0] + slope[1] * vel[1]) * dt;         /* it moves over the slope it knows */
    gz += a * (h - gz);
    slope[0] += a * (s[0] - slope[0]);
    slope[1] += a * (s[1] - slope[1]);
}

static double ground(double x, double y)
{
    return gz + slope[0] * (x - pos[0]) + slope[1] * (y - pos[1]);
}

/* The standing pose. On a slope the legs turn from the hips, so that the feet are still under
 * the body's weight and not under its belly. */
static void set_posture(void)
{
    double ahead = cy * slope[0] + sy * slope[1], left = -sy * slope[0] + cy * slope[1];
    memcpy(posture, STAND, sizeof posture);
    leaning = hypot(ahead, left) > LEVEL;
    for (int k = 0; leaning && k < 4; k++) {
        posture[3 * k] -= atan(left);
        posture[3 * k + 1] += atan(ahead);
    }
}

/* ------------------------------------------------------------------ what to do */

static void to_stand(void)
{
    mode = M_STAND;
    t0 = now;
    memcpy(q0, q, sizeof q0);
    blend_t = -1.0;
}

static void restart(void)
{
    to_stand();
    gz = slope[0] = slope[1] = 0.0;
    leaning = 0;
    fresh = 1;
    memcpy(posture, STAND, sizeof posture);
    want = MJRT_ACT_NONE;
    told_fallen = 0;
}

static void start_walk(void)
{
    mode = M_WALK;
    blend_t = -1.0;
    phase = 0.0;
    still = 0;
    memset(v_ref, 0, sizeof v_ref);
    yaw_ref = yaw;
    iv[0] = iv[1] = iz = 0.0;
    memset(swing, 0, sizeof swing);
    lean = LEAN_SECONDS;
    memcpy(contact, foot, sizeof contact);
    gz = plane(slope);
}

static void start_jump(void)
{
    want = MJRT_ACT_NONE;
    mode = M_JUMP;
    part = J_CROUCH;
    part_t = now;
    z0 = top = pos[2] - gz;
    lean = 0.0;
    memset(v_ref, 0, sizeof v_ref);
    iv[0] = iv[1] = iz = 0.0;
}

static void start_pose(void)
{
    if (want != MJRT_ACT_LIE && up < SIT_UP) {      /* sitting puts the weight far back */
        ctl_note(&c, "too steep to sit here");
        want = MJRT_ACT_NONE;
        return;
    }
    mode = M_POSE;
    pose = (int)want;
    ctl_note(&c, "%s", want == MJRT_ACT_SIT ? "sitting down" : want == MJRT_ACT_LIE ? "lying down" : "waving a paw");
    want = MJRT_ACT_NONE;
    blend_t = -1.0;
    t0 = now;
    memcpy(q0, q, sizeof q0);
}

static int wants_pose(void)
{
    return want == MJRT_ACT_SIT || want == MJRT_ACT_LIE || want == MJRT_ACT_WAVE;
}

static void decide(const double *drive, uint32_t action)
{
    int moving = 0;
    for (int k = 0; k < 3; k++) {
        cmd[k] = clamp(drive[k], -VMAX[k], VMAX[k]);
        moving |= cmd[k] != 0.0;
    }
    if (action != MJRT_ACT_NONE) {
        want = action;
        want_t = now;
    } else if (want != MJRT_ACT_NONE && now - want_t > ACTION_PATIENCE) {
        want = MJRT_ACT_NONE;
    }

    if (mode != M_STAND && (up < 0.5 || (mode == M_WALK && pos[2] - gz < 0.15))) {
        to_stand();                                 /* it fell: back to the stand ramp */
        want = MJRT_ACT_NONE;
    }
    if (mode == M_STAND) {
        int fallen = up < 0.8;
        if (fallen && (moving || want != MJRT_ACT_NONE) && !told_fallen) {
            told_fallen = 1;
            ctl_note(&c, "I have fallen over: reset me first");
        }
        if (fallen) {
            want = MJRT_ACT_NONE;
            return;
        }
        told_fallen = 0;
        if (now - t0 < STANDUP_SECONDS || pos[2] - gz < 0.2) {
            return;                                 /* still getting up */
        }
        if (want == MJRT_ACT_JUMP) {
            start_walk();                           /* yaw and speed references */
            start_jump();
        } else if (wants_pose()) {
            start_pose();
        } else if (moving) {
            start_walk();
            ctl_note(&c, "walking");
        }
        if (want == MJRT_ACT_STAND) {
            want = MJRT_ACT_NONE;
        }
    } else if (mode == M_WALK) {
        if (fmod(phase, 0.5) >= DUTY - 0.5) {
            return;                                 /* a pair of feet is in the air */
        }
        if (want == MJRT_ACT_JUMP && still >= 1) {
            start_jump();
            return;
        }
        if ((!moving || wants_pose() || want == MJRT_ACT_STAND) && still >= STOP_CYCLES) {
            to_stand();
            set_posture();
            t0 = now - STANDUP_SECONDS;             /* it is standing already */
            blend_t = now;
            ctl_note(&c, "standing");
        }
    } else if (mode == M_POSE) {
        if (wants_pose()) {
            start_pose();
        } else if (moving || want == MJRT_ACT_STAND || want == MJRT_ACT_JUMP) {
            to_stand();                             /* get up first */
            want_t = now;
        }
    }
}

/* ------------------------------------------------------------------ stand and poses */

/* Feedforward: gravity and Coriolis, with the weight shared by the feet on the floor. */
static void support(double *ff)
{
    int stance[4], n = 0;
    for (int j = 0; j < NJ; j++) {
        ff[j] = d->qfrc_bias[6 + j];
    }
    for (int k = 0; k < 4; k++) {
        stance[k] = foot[k][2] < STANCE_HEIGHT || touch[k];
        n += stance[k];
    }
    for (int k = 0; n && k < 4; k++) {
        if (stance[k]) {
            double f[3] = {0.0, 0.0, mass * gravity / n};
            add_foot(ff, k, f, -1.0);
        }
    }
}

static void stand(double *tau)
{
    double ff[NJ], s = smoothstep((now - t0) / STANDUP_SECONDS);
    support(ff);
    for (int j = 0; j < NJ; j++) {
        double q_des = (1.0 - s) * q0[j] + s * posture[j];
        tau[j] = KP[j % 3] * (q_des - q[j]) - KD[j % 3] * dq[j] + s * ff[j];
    }
}

static void hold_pose(double *tau)
{
    double ff[NJ], goal[NJ], s = smoothstep((now - t0) / POSE_SECONDS);
    memcpy(goal, pose == MJRT_ACT_LIE ? LIE : SIT, sizeof goal);
    if (pose == MJRT_ACT_WAVE) {                    /* sit, then lift the front right paw and wave it */
        double after = now - t0 - POSE_SECONDS;
        double k = smoothstep(after / 0.6) * smoothstep((WAVE_SECONDS - after) / 0.6);
        for (int j = 0; j < NJ; j++) {
            double w = WAVE[j] + (j == 5 ? 0.45 * sin(2.0 * PI * 1.6 * after) : 0.0);
            goal[j] = SIT[j] + k * (w - SIT[j]);
        }
    }
    support(ff);
    for (int j = 0; j < NJ; j++) {
        double q_des = (1.0 - s) * q0[j] + s * goal[j];
        /* in the pose, the PD term carries what is left */
        tau[j] = KP[j % 3] * (q_des - q[j]) - KD[j % 3] * dq[j] + (1.0 - s) * ff[j];
    }
}

/* ------------------------------------------------------------------ walk */

/* Ease the speed reference towards the command; integrate the heading. */
static void reference(void)
{
    for (int k = 0; k < 3; k++) {
        double most = ACCEL[k] * dt * (cmd[k] == 0.0 ? BRAKE : 1.0);
        v_ref[k] += clamp(cmd[k] - v_ref[k], -most, most);
    }
    yaw_ref += v_ref[2] * dt;
    double e = yaw_ref - yaw;
    yaw_err = clamp(e - 2.0 * PI * floor((e + PI) / (2.0 * PI)), -0.3, 0.3);
    yaw_ref = yaw + yaw_err;
    vd[0] = cy * v_ref[0] - sy * v_ref[1];
    vd[1] = sy * v_ref[0] + cy * v_ref[1];
}

/* Torques with which the stance feet hold the body level and at speed. az is the vertical
 * acceleration wanted (m/s^2, without gravity), take_off the horizontal one of a jump or NULL. */
static void balance(double *tau, const int *stance, double az, const double *take_off)
{
    double ex = vd[0] - vel[0], ey = vd[1] - vel[1];
    /* the body's z axis goes to the normal of the floor n: moment ~ z x n */
    double len = sqrt(1.0 + slope[0] * slope[0] + slope[1] * slope[1]);
    double n[3] = {-slope[0] / len, -slope[1] / len, 1.0 / len};
    double tilt[2] = {rot[5] * n[2] - rot[8] * n[1], rot[8] * n[0] - rot[2] * n[2]};
    iv[0] = clamp(iv[0] + KI_V * (cy * ex + sy * ey) * dt, -2.0, 2.0);
    iv[1] = clamp(iv[1] + KI_V * (-sy * ex + cy * ey) * dt, -2.0, 2.0);
    double b[6] = {
        mass * (K_V * ex + cy * iv[0] - sy * iv[1]),
        mass * (K_V * ey + sy * iv[0] + cy * iv[1]),
        mass * (gravity + az),
        K_TILT * tilt[0] - D_TILT * omega[0],
        K_TILT * tilt[1] - D_TILT * omega[1],
        K_YAW * yaw_err - D_YAW * (omega[2] - v_ref[2]),
    };
    if (take_off) {
        /* what spins at take-off keeps spinning in the air, the legs' share included */
        mj_subtreeVel(m, d);
        const double *spin = d->subtree_angmom + 3;
        b[0] = mass * take_off[0];
        b[1] = mass * take_off[1];
        b[3] = 0.4 * K_TILT * tilt[0] - K_SPIN * spin[0];
        b[4] = 0.4 * K_TILT * tilt[1] - K_SPIN * spin[1];
    }

    /* f = B^T (B B^T + reg)^-1 b, with B the map from the feet's forces to force and moment */
    double A[36] = {0}, B[4][18], lambda[6];
    for (int i = 0; i < 6; i++) {
        A[7 * i] = REG[i];
    }
    for (int k = 0; k < 4; k++) {
        if (!stance[k]) {
            continue;
        }
        double x = foot[k][0] - d->subtree_com[3], y = foot[k][1] - d->subtree_com[4];
        double z = foot[k][2] - d->subtree_com[5];
        const double bk[18] = {1, 0, 0,  0, 1, 0,  0, 0, 1,  0, -z, y,  z, 0, -x,  -y, x, 0};
        memcpy(B[k], bk, sizeof bk);
        for (int i = 0; i < 6; i++) {
            for (int j = 0; j < 6; j++) {
                for (int l = 0; l < 3; l++) {
                    A[6 * i + j] += B[k][3 * i + l] * B[k][3 * j + l];
                }
            }
        }
    }
    mju_cholFactor(A, 6, 0.0);
    mju_cholSolve(lambda, A, b, 6);

    for (int j = 0; j < NJ; j++) {
        tau[j] = d->qfrc_bias[6 + j];
    }
    for (int k = 0; k < 4; k++) {
        if (!stance[k]) {
            continue;
        }
        double f[3] = {0.0, 0.0, 0.0};
        for (int i = 0; i < 6; i++) {
            for (int l = 0; l < 3; l++) {
                f[l] += B[k][3 * i + l] * lambda[i];
            }
        }
        f[2] = clamp(f[2], 0.0, F_MAX);
        double h = hypot(f[0], f[1]), most = MU * f[2];
        if (h > most) {
            f[0] *= most / h;
            f[1] *= most / h;
        }
        add_foot(tau, k, f, -1.0);
    }
}

static double height(double goal)
{
    double e = goal + gz - pos[2];
    iz = clamp(iz + KI_Z * e * dt, -3.0, 12.0);     /* it learns the load it carries */
    return K_Z * e - D_Z * (vel[2] - slope[0] * vel[0] - slope[1] * vel[1]) + iz;
}

/* Joint torques that pull foot k to a point in the world, moving at a given speed. */
static void pull_foot(double *tau, int k, const double *goal, const double *speed, double gain)
{
    double f[3];
    mj_jacSite(m, d, jacp, NULL, foot_site[k]);
    for (int i = 0; i < 3; i++) {
        double v = mju_dot(jacp + i * nv, d->qvel, nv);
        f[i] = gain * (K_FOOT * (goal[i] - foot[k][i]) + D_FOOT * (speed[i] - v));
    }
    add_foot(tau, k, f, 1.0);
}

/* Before the first step: on a slope it can stand with its weight beside the middle of its feet.
 * Two feet cannot carry it there, so move the body over the middle of the four first. */
static int lean_first(double *tau)
{
    static const int all[4] = {1, 1, 1, 1};
    double e[2] = {-pos[0], -pos[1]}, asked[3];
    for (int k = 0; k < 4; k++) {
        e[0] += foot[k][0] / 4.0;
        e[1] += foot[k][1] / 4.0;
    }
    lean -= dt;
    if (lean <= 0.0 || hypot(e[0], e[1]) < LEAN) {
        lean = 0.0;
        return 0;
    }
    memcpy(asked, cmd, sizeof asked);
    memset(cmd, 0, sizeof cmd);
    reference();
    memcpy(cmd, asked, sizeof cmd);
    vd[0] = clamp(K_LEAN * e[0], -0.3, 0.3);
    vd[1] = clamp(K_LEAN * e[1], -0.3, 0.3);
    feel(all);
    balance(tau, all, height(HEIGHT), NULL);
    return 1;
}

static void walk(double *tau)
{
    if (want != MJRT_ACT_NONE) {
        memset(cmd, 0, sizeof cmd);                 /* stop first */
        want_t = now;
    }
    if (lean > 0.0 && lean_first(tau)) {
        return;
    }
    reference();
    double before = phase;
    phase = fmod(phase + dt / PERIOD, 1.0);
    if (phase < before) {
        still = v_ref[0] == 0.0 && v_ref[1] == 0.0 && v_ref[2] == 0.0 ? still + 1 : 0;
    }
    double leg[4];
    int stance[4];
    for (int k = 0; k < 4; k++) {
        leg[k] = fmod(phase + PHASE[k], 1.0);
        stance[k] = leg[k] < DUTY;
    }
    feel(stance);
    balance(tau, stance, height(HEIGHT), NULL);

    const double t_st = PERIOD * DUTY, t_sw = PERIOD * (1.0 - DUTY);
    for (int k = 0; k < 4; k++) {
        if (stance[k]) {
            swing[k] = 0;
            continue;
        }
        if (!swing[k]) {
            swing[k] = 1;
            memcpy(lift_at[k], foot[k], sizeof lift_at[k]);
        }
        double u = (leg[k] - DUTY) / (1.0 - DUTY);
        /* where to step: under the hip, half a stance ahead, further if it is too fast */
        double nx = cy * HIP[k][0] - sy * HIP[k][1], ny = sy * HIP[k][0] + cy * HIP[k][1];
        double tx = pos[0] + nx + 0.5 * t_st * (vel[0] - v_ref[2] * ny) + K_STEP * (vel[0] - vd[0]);
        double ty = pos[1] + ny + 0.5 * t_st * (vel[1] + v_ref[2] * nx) + K_STEP * (vel[1] - vd[1]);
        double g = smoothstep(u), dg = 6.0 * u * (1.0 - u) / t_sw;
        double x0 = lift_at[k][0], y0 = lift_at[k][1];
        double goal[3] = {x0 + g * (tx - x0), y0 + g * (ty - y0), FOOT_R + LIFT * sin(PI * u) - 0.005 * u};
        double speed[3] = {dg * (tx - x0), dg * (ty - y0), LIFT * PI / t_sw * cos(PI * u)};
        goal[2] += ground(goal[0], goal[1]);
        speed[2] += slope[0] * speed[0] + slope[1] * speed[1];
        pull_foot(tau, k, goal, speed, 1.0);
    }
}

/* ------------------------------------------------------------------ jump */

static void jump(double *tau)
{
    static const int all[4] = {1, 1, 1, 1};
    const double vz = vel[2], v0 = sqrt(2.0 * gravity * JUMP_HEIGHT);
    double leap[3], s = now - part_t;

    memcpy(leap, cmd, sizeof leap);                 /* where to: the speed to take off with */
    if (part != J_LAND) {
        memset(cmd, 0, sizeof cmd);
    }
    reference();
    gz += (slope[0] * vel[0] + slope[1] * vel[1]) * dt;
    double z = pos[2] - gz;                         /* height is measured from the floor it knows */
    if (part == J_CROUCH) {
        if (s < CROUCH_SECONDS) {
            double goal = z0 + (CROUCH_Z - z0) * smoothstep(s / (0.8 * CROUCH_SECONDS));
            balance(tau, all, K_Z * (goal - z) - D_Z * vz, NULL);
            return;
        }
        part = J_PUSH;
        part_t = now;
        z0 = z;
    }
    if (part == J_PUSH) {
        if (z < TAKEOFF_Z && now - part_t < 0.3) {
            /* constant acceleration to the take-off speed over what is left of the stroke */
            double rise = fmax(vz, 0.0);
            double az = (v0 * v0 - rise * rise) / (2.0 * fmax(TAKEOFF_Z - z, 0.02));
            double left = fmax(2.0 * (TAKEOFF_Z - z) / (v0 + rise), 0.02);      /* time to take-off */
            double a[2] = {(cy * leap[0] - sy * leap[1] - vel[0]) / left,
                           (sy * leap[0] + cy * leap[1] - vel[1]) / left};
            balance(tau, all, clamp(az, 0.0, 40.0), a);
            return;
        }
        part = J_FLY;
        part_t = now;
        top = z;
    }
    if (part == J_FLY) {
        double low = HUGE_VAL;
        int touched = 0;
        for (int k = 0; k < 4; k++) {
            low = fmin(low, foot[k][2] - ground(foot[k][0], foot[k][1]));
            touched |= touch[k];
        }
        int down = vz < 0.0 && (low < FOOT_R + 0.008 || touched);
        top = fmax(top, z);
        if (!down && now - part_t < 1.0) {
            double length = vz > -0.4 * v0 ? TUCK : REACH;
            for (int j = 0; j < NJ; j++) {
                tau[j] = d->qfrc_bias[6 + j];
            }
            for (int k = 0; k < 4; k++) {
                double goal[3] = {
                    pos[0] + cy * HIP[k][0] - sy * HIP[k][1] + 0.5 * PERIOD * DUTY * vel[0],
                    pos[1] + sy * HIP[k][0] + cy * HIP[k][1] + 0.5 * PERIOD * DUTY * vel[1],
                    pos[2] - length,
                };
                pull_foot(tau, k, goal, vel, 0.6);
            }
            return;
        }
        if (down && low > FOOT_R + 0.008) {         /* on something higher than where it took off */
            gz += low - FOOT_R;
            z = pos[2] - gz;
        }
        part = J_LAND;
        part_t = now;
        iv[0] = iv[1] = iz = 0.0;
        v_ref[0] = clamp(cy * vel[0] + sy * vel[1], -VMAX[0], VMAX[0]);
        v_ref[1] = clamp(-sy * vel[0] + cy * vel[1], -VMAX[1], VMAX[1]);
        reference();
        ctl_note(&c, "jumped: the body rose to %.2f m", top);
    }
    if (now - part_t < LAND_SECONDS) {
        balance(tau, all, 60.0 * (HEIGHT - z) - 14.0 * vz, NULL);
        return;
    }
    mode = M_WALK;                                  /* steps settle what is left of the speed */
    phase = 0.0;
    still = 0;
    iz = 0.0;
    memset(swing, 0, sizeof swing);
    for (int k = 0; k < 4; k++) {
        contact[k][0] = foot[k][0];
        contact[k][1] = foot[k][1];
        contact[k][2] = ground(foot[k][0], foot[k][1]) + FOOT_R;
    }
    walk(tau);
}

/* ------------------------------------------------------------------ one tick */

static void control(double *tau)
{
    static const int all[4] = {1, 1, 1, 1};

    /* Internal model: the robot's equations evaluated at the measured state. */
    mju_copy(d->qpos, c.rep.qpos, (int)m->nq);
    mju_copy(d->qvel, c.rep.qvel, nv);
    mj_fwdPosition(m, d);
    mj_fwdVelocity(m, d);
    for (int k = 0; k < 4; k++) {
        mju_copy3(foot[k], d->site_xpos + 3 * foot_site[k]);
    }
    rot = d->xmat + 9;
    mju_mulMatVec3(omega, rot, vel + 3);            /* MuJoCo gives it in the body's frame */
    yaw = atan2(rot[3], rot[0]);
    cy = cos(yaw);
    sy = sin(yaw);
    up = rot[8];
    int down = 0;
    for (int k = 0; k < 4; k++) {
        touch[k] = c.rep.sensordata[touch_adr + k] > TOUCH;
        down += touch[k];
    }
    if (down == 4 && (fresh || (mode == M_STAND && leaning))) {
        /* after a restart, and for as long as it stands on a slope: where is the floor? */
        double s[2], a = fresh ? 1.0 : K_GROUND * dt;
        memcpy(contact, foot, sizeof contact);
        gz = plane(s);
        slope[0] += a * (s[0] - slope[0]);
        slope[1] += a * (s[1] - slope[1]);
        set_posture();
    }
    fresh = 0;
    if (mode == M_STAND || mode == M_POSE) {
        level();
    }

    decide(c.rep.drive, c.rep.action);
    switch (mode) {
    case M_WALK: walk(tau); break;
    case M_JUMP: jump(tau); break;
    case M_POSE: hold_pose(tau); break;
    default:
        stand(tau);
        if (blend_t >= 0.0) {
            double k = smoothstep((now - blend_t) / BLEND_SECONDS), last[NJ];
            if (k >= 1.0) {
                blend_t = -1.0;
            } else {
                reference();                        /* all four feet down, at rest */
                feel(all);
                balance(last, all, height(HEIGHT), NULL);
                for (int j = 0; j < NJ; j++) {
                    tau[j] = (1.0 - k) * last[j] + k * tau[j];
                }
            }
        }
        break;
    }
    for (int j = 0; j < NJ; j++) {
        tau[j] = clamp(tau[j], m->actuator_ctrlrange[2 * j], m->actuator_ctrlrange[2 * j + 1]);
    }
}

int main(int argc, char **argv)
{
    const char *scene = "quadruped";
    const char *model_path = "/data/mjrt/models/quadruped.xml";
    int prio = 30, cpu = -1, wait_ms = 0, opt;
    char err[1024] = "";

    while ((opt = getopt(argc, argv, "n:m:p:c:w:")) != -1) {
        switch (opt) {
        case 'n': scene = optarg; break;
        case 'm': model_path = optarg; break;
        case 'p': prio = atoi(optarg); break;
        case 'c': cpu = atoi(optarg); break;
        case 'w': wait_ms = atoi(optarg); break;
        default:
            fprintf(stderr, "usage: ctl_quadruped [-n scene] [-m model.xml] [-p prio] [-c cpu] [-w settle_ms]\n");
            return EXIT_FAILURE;
        }
    }

    /* MuJoCo warnings go to stderr (SLM's log for this component) only. By default
     * MuJoCo also appends them to MUJOCO_LOG.TXT, a new file open that the
     * security policy refuses once the controller has locked itself down. */
    mjLogConfig log_cfg = mju_getLogConfig();
    log_cfg.logto_file = 0;
    mju_setLogConfig(log_cfg);

    m = mj_loadXML(model_path, NULL, err, sizeof err);
    if (!m) {
        fprintf(stderr, "ctl_quadruped: cannot load %s: %s\n", model_path, err);
        return EXIT_FAILURE;
    }
    d = mj_makeData(m);
    nv = (int)m->nv;
    dt = m->opt.timestep;
    if (m->nu != NJ || nv != NJ + 6) {
        fprintf(stderr, "ctl_quadruped: unexpected model dimensions\n");
        return EXIT_FAILURE;
    }
    for (int k = 0; k < 4; k++) {
        foot_site[k] = mj_name2id(m, mjOBJ_SITE, FEET[k]);
        if (foot_site[k] < 0) {
            fprintf(stderr, "ctl_quadruped: site %s missing\n", FEET[k]);
            return EXIT_FAILURE;
        }
    }
    for (int b = 0; b < (int)m->nbody; b++) {
        mass += m->body_mass[b];
    }
    int sensor = mj_name2id(m, mjOBJ_SENSOR, "FL_touch");       /* and the other three after it */
    if (sensor < 0 || m->sensor_adr[sensor] + 4 > m->nsensordata) {
        fprintf(stderr, "ctl_quadruped: foot contact sensors missing\n");
        return EXIT_FAILURE;
    }
    touch_adr = m->sensor_adr[sensor];
    gravity = -m->opt.gravity[2];
    jacp = calloc(3 * (size_t)nv, sizeof(double));

    ctl_rt_setup("ctl_quadruped", prio, cpu);
    ctl_settle("ctl_quadruped", wait_ms);

    if (ctl_open(&c, scene) != 0) {
        return EXIT_FAILURE;
    }
    if (c.rep.nq != (uint32_t)m->nq || c.rep.nv != (uint32_t)nv || c.rep.nu != (uint32_t)m->nu) {
        fprintf(stderr, "ctl_quadruped: mjrt serves a different model\n");
        return EXIT_FAILURE;
    }
    c.drives = 1;
    ctl_note(&c, "ctl_quadruped up: model-based control (MuJoCo %s inside the controller)", mj_versionString());

    /* these never move: mjrt's replies always land in the same buffer */
    pos = c.rep.qpos;
    vel = c.rep.qvel;
    q = c.rep.qpos + 7;
    dq = c.rep.qvel + 6;

    uint32_t epoch = c.rep.epoch;
    double safe_from = -1.0;
    now = c.rep.time;
    restart();

    for (;;) {
        double tau[NJ];
        ctl_handle_faults(&c, "ctl_quadruped");
        ctl_compute_begin(&c);
        now = c.rep.time;

        /* Start over after a reset, and for as long as mjrt is overriding us with its
         * safe action: we resume from where it left the robot. A robot on the move is not
         * stopped by a tick or two of it, which a late answer is enough to cause. */
        if (!(c.rep.status & MJRT_ST_SAFE)) {
            safe_from = -1.0;
        } else if (safe_from < 0.0) {
            safe_from = now;
        }
        if (c.rep.epoch != epoch || (safe_from >= 0.0 && (mode == M_STAND || now - safe_from > SAFE_BLIP))) {
            epoch = c.rep.epoch;
            restart();
        }
        control(tau);

        ctl_compute_end(&c);
        if (ctl_step(&c, tau, NJ) != 0) {
            fprintf(stderr, "ctl_quadruped: step failed: %s\n", strerror(errno));
            return EXIT_FAILURE;
        }
    }
}
