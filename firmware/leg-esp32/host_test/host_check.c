/*
 * Runs the firmware's pure parts (sts.c, leg.c) on the PC for tests/test_firmware_host.py (Issue #54).
 * Reads one command per line on stdin, writes one line per command on stdout. Doubles are passed and printed as
 * the 16 hex digits of their IEEE 754 bits, so the comparison with Python is bit for bit.
 *
 *   ping ID | read ID ADDR N | goal ID POS | sync N ID POS ...   -> packet bytes in hex
 *   parse ID HEXBYTES                                           -> rc position speed load error
 *   angle ZERO SIGN POS | speed ZERO SIGN SPEED | load ZERO SIGN LOAD -> double
 *   goalangle ZERO SIGN LO HI ANGLE                             -> steps
 *   imu A0 A1 A2 S0 S1 S2 AX AY AZ GX GY GZ                     -> 6 doubles (acc, gyro)
 *   obs LEG CONTACT (ZERO SIGN POS SPEED LOAD) x3 ACC3 GYRO3 PHASE CMD3 -> OBS_SIZE doubles
 *   targets A0..A7 PHASE FORWARD                                -> 3 doubles
 *   clock PHASE F | base PHASE STRIDE | phasevals PHASE          -> 1, 3 or 2 doubles
 *   sincos X | atan2 Y X | acos C                               -> 2, 1 or 1 doubles
 *   kneelimit Q                                                 -> limit (double), then the register value
 *   kneewrite LAST VALUE                                        -> 0 or 1
 *   syncu16 ADDR N ID VALUE ...                                 -> packet bytes in hex
 *   syncu8 ADDR N ID VALUE ...                                  -> packet bytes in hex (Issue #238)
 *   bcreset LEG                                                 -> (nothing) a new base controller for the leg
 *   bcadjust A0..A5                                             -> 6 doubles (the Adjust's fields)
 *   bcstep HAS_ADJ A0..A5 OBS...                                -> targets (3), frequency, message (4)
 *   bcsstep HAS_ADJ STAND A0..A5 OBS...  (standing mode, #267)   -> targets (3), frequency, message (4), hold
 *   bcyaw GAIN LEAK              (after bcreset: the yaw integral, #269)
 *   bcystep HAS_ADJ STAND VALID A0..A5 OBS...  (#269)             -> targets (3), frequency, message (4), hold,
 *                                                                  yaw integral
 *   bcstand VX VY WZ                                            -> 1 if the command asks to stand, else 0
 *   ergm_enc, ergm_dec, slip_enc, slip_dec: the message codec (ergm_host.c, Issue #229)
 *   bcpstep INTERP K RAW0..RAW5 OBS...  (RAW read at K == 0: a new policy output) -> the period's action (6),
 *                                                                  targets (3), frequency, message (4)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../main/base_ctrl.h"
#include "../main/ergm.h"
#include "../main/leg.h"
#include "../main/sts.h"
#include "../main/xmath.h"

int ergm_host_command(const char *cmd); /* ergm_host.c */

static double rd(void)
{
    char s[32];
    if (scanf("%31s", s) != 1) exit(2);
    unsigned long long u = strtoull(s, NULL, 16);
    double d;
    memcpy(&d, &u, 8);
    return d;
}

static long ri(void)
{
    long v;
    if (scanf("%ld", &v) != 1) exit(2);
    return v;
}

static void pd(double d)
{
    unsigned long long u;
    memcpy(&u, &d, 8);
    printf(" %016llx", u);
}

static void pbytes(const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) printf("%02x", b[i]);
}

static leg_joint_cal_t cal(long zero, long sign)
{
    leg_joint_cal_t c = {(uint16_t)zero, (int8_t)sign, -10.0, 10.0};
    return c;
}

int main(void)
{
    char cmd[32];
    uint8_t buf[256];
    bc_leg_t bc;
    bc_init(&bc, 0);
    bc_policy_t pol;
    bc_policy_init(&pol);
    while (scanf("%31s", cmd) == 1) {
        if (!strcmp(cmd, "ping")) {
            pbytes(buf, sts_ping(buf, sizeof buf, (uint8_t)ri()));
        } else if (!strcmp(cmd, "read")) {
            long id = ri(), addr = ri(), n = ri();
            pbytes(buf, sts_read(buf, sizeof buf, (uint8_t)id, (uint8_t)addr, (uint8_t)n));
        } else if (!strcmp(cmd, "goal")) {
            long id = ri(), pos = ri();
            pbytes(buf, sts_write_goal(buf, sizeof buf, (uint8_t)id, (uint16_t)pos));
        } else if (!strcmp(cmd, "sync")) {
            long n = ri();
            uint8_t ids[16];
            uint16_t pos[16];
            for (long i = 0; i < n; i++) {
                ids[i] = (uint8_t)ri();
                pos[i] = (uint16_t)ri();
            }
            pbytes(buf, sts_sync_write_goal(buf, sizeof buf, ids, pos, (size_t)n));
        } else if (!strcmp(cmd, "parse")) {
            long id = ri();
            char hex[512];
            if (scanf("%511s", hex) != 1) return 2;
            size_t n = strlen(hex) / 2;
            for (size_t i = 0; i < n; i++) {
                unsigned v;
                sscanf(hex + 2 * i, "%2x", &v);
                buf[i] = (uint8_t)v;
            }
            sts_state_t s = {0};
            int rc = sts_parse_state(buf, n, (uint8_t)id, &s);
            printf("%d %u %d %d %u", rc, s.position, s.speed, s.load, s.error);
        } else if (!strcmp(cmd, "parse8")) { /* Issue #242: with voltage and temperature */
            long id = ri();
            char hex[512];
            if (scanf("%511s", hex) != 1) return 2;
            size_t n = strlen(hex) / 2;
            for (size_t i = 0; i < n; i++) {
                unsigned v;
                sscanf(hex + 2 * i, "%2x", &v);
                buf[i] = (uint8_t)v;
            }
            sts_state_t s = {0};
            int rc = sts_parse_state8(buf, n, (uint8_t)id, &s);
            printf("%d %u %d %d %u %u %u", rc, s.position, s.speed, s.load, s.error, s.voltage, s.temperature);
        } else if (!strcmp(cmd, "angle") || !strcmp(cmd, "speed") || !strcmp(cmd, "load")) {
            long zero = ri(), sign = ri(), v = ri();
            leg_joint_cal_t c = cal(zero, sign);
            double d = !strcmp(cmd, "angle") ? leg_joint_angle(&c, (uint16_t)v)
                       : !strcmp(cmd, "speed") ? leg_joint_speed(&c, (int16_t)v)
                                               : leg_joint_load(&c, (int16_t)v);
            pd(d);
        } else if (!strcmp(cmd, "goalangle")) {
            long zero = ri(), sign = ri();
            leg_joint_cal_t c = cal(zero, sign);
            c.lo = rd();
            c.hi = rd();
            printf("%u", leg_goal(&c, rd()));
        } else if (!strcmp(cmd, "imu")) {
            leg_imu_mount_t m;
            for (int i = 0; i < 3; i++) m.axis[i] = (uint8_t)ri();
            for (int i = 0; i < 3; i++) m.sign[i] = (int8_t)ri();
            int16_t a[3], g[3];
            for (int i = 0; i < 3; i++) a[i] = (int16_t)ri();
            for (int i = 0; i < 3; i++) g[i] = (int16_t)ri();
            double acc[3], gyro[3];
            leg_imu(&m, a, g, acc, gyro);
            for (int i = 0; i < 3; i++) pd(acc[i]);
            for (int i = 0; i < 3; i++) pd(gyro[i]);
        } else if (!strcmp(cmd, "obs")) {
            int leg = (int)ri();
            int contact = (int)ri();
            leg_joint_cal_t c[ACT_JOINTS];
            sts_state_t s[ACT_JOINTS];
            for (int j = 0; j < ACT_JOINTS; j++) {
                long zero = ri(), sign = ri();
                c[j] = cal(zero, sign);
                s[j].position = (uint16_t)ri();
                s[j].speed = (int16_t)ri();
                s[j].load = (int16_t)ri();
                s[j].error = 0;
            }
            double acc[3], gyro[3], command[3], obs[OBS_SIZE];
            for (int i = 0; i < 3; i++) acc[i] = rd();
            for (int i = 0; i < 3; i++) gyro[i] = rd();
            double phase = rd();
            for (int i = 0; i < 3; i++) command[i] = rd();
            leg_observation(obs, c, s, acc, gyro, contact != 0, phase, command, leg);
            for (int i = 0; i < OBS_SIZE; i++) pd(obs[i]);
        } else if (!strcmp(cmd, "targets")) {
            double a[ACT_SIZE_ALL], t[ACT_JOINTS];
            for (int j = 0; j < ACT_SIZE_ALL; j++) a[j] = rd();
            double phase = rd(), forward = rd();
            leg_targets(a, phase, forward, t);
            for (int j = 0; j < ACT_JOINTS; j++) pd(t[j]);
        } else if (!strcmp(cmd, "clock")) {
            double p = rd(), f = rd();
            pd(leg_clock(p, f));
        } else if (!strcmp(cmd, "base")) {
            double p = rd(), stride = rd(), out[ACT_JOINTS];
            leg_base(p, stride, out);
            for (int j = 0; j < ACT_JOINTS; j++) pd(out[j]);
        } else if (!strcmp(cmd, "phasevals")) {
            double c, sn;
            leg_phase_values(rd(), &c, &sn);
            pd(c);
            pd(sn);
        } else if (!strcmp(cmd, "sincos")) {
            double sn, c;
            xm_sincos(rd(), &sn, &c);
            pd(sn);
            pd(c);
        } else if (!strcmp(cmd, "atan2")) {
            double y = rd(), x = rd();
            pd(xm_atan2(y, x));
        } else if (!strcmp(cmd, "ramp")) {
            double from = rd(), to = rd();
            long k = ri(), n = ri();
            pd(leg_ramp(from, to, (int)k, (int)n));
        } else if (!strcmp(cmd, "kneelimit")) {
            double q = rd();
            pd(leg_knee_torque_limit(q));
            printf(" %d", leg_knee_limit_register(q));
        } else if (!strcmp(cmd, "kneewrite")) {
            long last = ri(), v = ri();
            printf("%d", leg_knee_limit_should_write((int)last, (int)v) ? 1 : 0);
        } else if (!strcmp(cmd, "syncu16")) {
            long addr = ri(), n = ri();
            uint8_t ids[16];
            uint16_t vals[16];
            for (long i = 0; i < n; i++) {
                ids[i] = (uint8_t)ri();
                vals[i] = (uint16_t)ri();
            }
            pbytes(buf, sts_sync_write_u16(buf, sizeof buf, (uint8_t)addr, ids, vals, (size_t)n));
        } else if (!strcmp(cmd, "syncu8")) {
            long addr = ri(), n = ri();
            uint8_t ids[16], vals[16];
            for (long i = 0; i < n; i++) {
                ids[i] = (uint8_t)ri();
                vals[i] = (uint8_t)ri();
            }
            pbytes(buf, sts_sync_write_u8(buf, sizeof buf, (uint8_t)addr, ids, vals, (size_t)n));
        } else if (!strcmp(cmd, "bcreset")) {
            bc_init(&bc, (int)ri());
            bc_policy_init(&pol);
        } else if (!strcmp(cmd, "bcpstep")) {
            int interp = (int)ri(), k = (int)ri();
            double raw[N_ADJUST], obs[OBS_SIZE], act[N_ADJUST];
            for (int i = 0; i < N_ADJUST; i++) raw[i] = rd();
            for (int i = 0; i < OBS_SIZE; i++) obs[i] = rd();
            if (k == 0) bc_policy_new(&pol, raw);
            bc_policy_period(&pol, k, interp != 0, act);
            bc_adjust_t adj;
            bc_adjust_from_action(act, &adj);
            bc_output_t o;
            bc_step(&bc, obs, &adj, &o);
            for (int i = 0; i < N_ADJUST; i++) pd(act[i]);
            for (int j = 0; j < ACT_JOINTS; j++) pd(o.targets[j]);
            pd(o.freq);
            for (int i = 0; i < ACT_LEARNED; i++) pd(o.message[i]);
        } else if (!strcmp(cmd, "bcadjust")) {
            double a[N_ADJUST];
            for (int i = 0; i < N_ADJUST; i++) a[i] = rd();
            bc_adjust_t adj;
            bc_adjust_from_action(a, &adj);
            pd(adj.freq);
            pd(adj.foot_dx);
            pd(adj.foot_dy);
            pd(adj.step_height);
            pd(adj.place_gain);
            pd(adj.att_gain);
        } else if (!strcmp(cmd, "bcstep")) {
            int has_adj = (int)ri();
            double a[N_ADJUST], obs[OBS_SIZE];
            for (int i = 0; i < N_ADJUST; i++) a[i] = rd();
            for (int i = 0; i < OBS_SIZE; i++) obs[i] = rd();
            bc_adjust_t adj;
            bc_adjust_from_action(a, &adj);
            bc_output_t o;
            bc_step(&bc, obs, has_adj ? &adj : NULL, &o);
            for (int j = 0; j < ACT_JOINTS; j++) pd(o.targets[j]);
            pd(o.freq);
            for (int i = 0; i < ACT_LEARNED; i++) pd(o.message[i]);
        } else if (!strcmp(cmd, "bcsstep")) {
            int has_adj = (int)ri(), stand = (int)ri();
            double a[N_ADJUST], obs[OBS_SIZE];
            for (int i = 0; i < N_ADJUST; i++) a[i] = rd();
            for (int i = 0; i < OBS_SIZE; i++) obs[i] = rd();
            bc_adjust_t adj;
            bc_adjust_from_action(a, &adj);
            bc_output_t o;
            bc_step_stand(&bc, obs, has_adj ? &adj : NULL, stand != 0, true, &o);
            for (int j = 0; j < ACT_JOINTS; j++) pd(o.targets[j]);
            pd(o.freq);
            for (int i = 0; i < ACT_LEARNED; i++) pd(o.message[i]);
            printf(" %d", o.hold ? 1 : 0);
        } else if (!strcmp(cmd, "bcyaw")) {
            bc.yaw_integral = rd();
            bc.yaw_leak = rd();
        } else if (!strcmp(cmd, "bcystep")) {
            int has_adj = (int)ri(), stand = (int)ri(), valid = (int)ri();
            double a[N_ADJUST], obs[OBS_SIZE];
            for (int i = 0; i < N_ADJUST; i++) a[i] = rd();
            for (int i = 0; i < OBS_SIZE; i++) obs[i] = rd();
            bc_adjust_t adj;
            bc_adjust_from_action(a, &adj);
            bc_output_t o;
            bc_step_stand(&bc, obs, has_adj ? &adj : NULL, stand != 0, valid != 0, &o);
            for (int j = 0; j < ACT_JOINTS; j++) pd(o.targets[j]);
            pd(o.freq);
            for (int i = 0; i < ACT_LEARNED; i++) pd(o.message[i]);
            printf(" %d", o.hold ? 1 : 0);
            pd(bc.yaw_int);
        } else if (!strcmp(cmd, "bcstand")) {
            double v[3];
            for (int i = 0; i < 3; i++) v[i] = rd();
            printf(" %d", bc_stand_requested(v) ? 1 : 0);
        } else if (!strcmp(cmd, "acos")) {
            pd(xm_acos(rd()));
        } else if (!ergm_host_command(cmd)) {
            return 3;
        }
        printf("\n");
        fflush(stdout);
    }
    return 0;
}
